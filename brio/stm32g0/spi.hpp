/*
 * spi.hpp
 *
 * The STM32G0's SPI / I2S block (RM0444 ch. 35): what a program uses to
 * talk to a device on an SPI bus - a display, a flash chip, a converter,
 * several of them sharing the four wires - or to answer on such a bus as
 * a client; the same registers become an I2S audio interface when
 * I2SMOD is set. Three types, in the layers every brio bus driver has
 * (docs/design/spi-bus.md):
 *
 *   Spi<n>        the resource: one instance by number - where its
 *                 registers are, its APB clock and reset, its NVIC line,
 *                 its DMAMUX request pair - with one function per
 *                 register fact of the chapter, in both personalities
 *                 (SPI Motorola, SPI TI, and the I2S the same registers
 *                 become when I2SMOD is set), under the two disciplines
 *                 the chapter states: configuration only with SPE
 *                 clear, and the disable procedure of 35.5.9;
 *   SpiHost<...>  the task, the driver class a util service drives:
 *                 here util/spi_bus.hpp's bus arbiter runs its
 *                 transactions on it. It is the transfer engine, with
 *                 the Request shape and the public surface every
 *                 target's SpiHost carries, so a device client compiles
 *                 here untouched, and the placement of its hot path, the
 *                 polled transaction (util/placement.hpp);
 *   SpiClient<..> the other end of the wire: the hardware NSS input, the
 *                 preload and the one-ahead pump, polled runs and an ISR
 *                 body. A client is a protocol and the protocol is the
 *                 application's, so this half decides nothing.
 *
 * The smallest use is a device behind the arbiter, the chip select an
 * ordinary GPIO the engine drives around the transaction
 * (docs/stm32g0/spi.md opens with it in full):
 *
 *     using Bus = brio::SpiHost<1, bus_pins,   // SCK, MISO, MOSI, each with its AF number
 *                               brio::DmaTxEngine<1, 1, uint16_t>, brio::DmaRxEngine<1, 2, uint16_t>>;
 *     using Arb = brio::SpiBus<Bus, P, 4>;     // the arbiter, an active object
 *     (void)Bus::init(clock, 8'000'000);       // after the clock task; an 8 MHz ceiling
 *     brio::post<Arb>(Bus::Request{.cs = Cs::ref(), .cmd = ..., .rx = ..., .reply = ..., .len = 8});
 *     extern "C" void DMA1_Channel1_IRQHandler() {
 *         if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *     extern "C" void DMA1_Channel2_3_IRQHandler() {
 *         if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *     extern "C" void SPI1_IRQHandler() {
 *         if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *
 * Who calls what. An active object is an object the kernel serves one
 * event at a time, and a dispatch is the kernel's call of its handler
 * for one event (kernel/active_object.hpp). SpiHost::init() is called
 * from main(), after the clock task's init() and before interrupts are
 * enabled globally; when the host names DMA engines, init() arms them
 * itself, and their arm() opens the controller's clock (the controller
 * has no init() of its own). start() is called by the bus arbiter inside
 * its dispatch, and a request runs on the engine it names, whatever its
 * length: SpiEngine::dma on the DMA engines, the vectors' glue posting
 * TransferDone to the arbiter when dma_isr() returns true; SpiEngine::polled
 * inside start() itself, which then blocks that dispatch for the whole
 * transfer with global interrupts enabled and needs no vector and no
 * engine. What the engines cannot carry - on a host with none, everything -
 * is refused inside start(), spi_rejected, nothing on the wire. Which way
 * costs the core fewer cycles at a given length and rate is a figure
 * docs/stm32g0/spi.md gives as guidance; nothing here reads it. When a
 * request ends the wire has ended, on both engines: the select rises, and
 * start() or dma_isr() answers, after the last SCK edge (SpiHost's comment). A request that
 * ends spi_stalled or spi_dma_fault leaves the next one a clean block and
 * the program nothing to call: the host resets the block itself (SpiHost's
 * comment). dma_isr() is the
 * interrupt body the program binds to the channels' vectors, and a host
 * with engines has error_isr() bound to the instance's own vector: a
 * frame its receive channel lost ends the block there (SpiHost's
 * comment). The verbs
 * that reshape the bus (prime(), bit_order(), the pad classes,
 * commit(), recover(), release()) want an idle bus and belong to setup
 * or to the arbiter's dispatch. Spi<n>'s own verbs are plain register
 * accesses with no guard of their own, so two contexts configuring one
 * instance race on CR1 and CR2; the interrupt enables are the one place
 * this file masks interrupts (a critical section around the
 * read-modify-write of CR2, which the handler shares). Every wait in
 * the file is bounded - a bus whose clock never runs must not hang the
 * kernel - and reports false rather than spinning, though the host drops
 * that answer from the disable a rate, mode or width change runs before a
 * transaction, whose own budget then meets what it left. A request's buffers
 * are lent: the client hands them over under Lease::reply
 * (kernel/borrowed.hpp) and owns them again when its SpiDone arrives;
 * the Request itself is read through the reference when it completes
 * inside start() and copied once when it goes to the engines. A client's
 * polled runs block
 * their caller for the run, bounded by the spins they are given, and
 * use the caller's spans for the call alone.
 *
 * Scope: the chapter whole, bar what docs/stm32g0/spi.md declines with a
 * reason: both roles, all four modes, both bit orders, the eight baud
 * prescalers, data sizes 4..16 with the FRXTH threshold and the
 * byte-versus-half-word access rule, every NSS arrangement (software,
 * hardware input, hardware output, NSS pulse mode), TI frame format,
 * the hardware CRC in both lengths, half-duplex (BIDIMODE) and
 * receive-only simplex, the FIFO levels, the error flags with their
 * clear sequences, the DMA enables with the packing bits, and the I2S
 * mode with its four standards, its three data lengths, its prescaler
 * and its master clock output.
 *
 * The facts of the silicon that shape the code, each with its reason:
 *
 *  - 35.5.7 is a with-SPE-clear procedure: "Configuration of SPI" writes
 *    CR1 and CR2 with the peripheral disabled, and four fields say so in
 *    their own register description as well (CRCEN, CRCL, FRF, NSSP,
 *    plus LDMA_TX/LDMA_RX "has to be written when the SPI is disabled").
 *    Another four are gated by the softer "should not be changed when
 *    communication is ongoing" (BR, MSTR, LSBFIRST, CPOL/CPHA - and
 *    35.5.6's own Note hardens the last pair into "the SPI must be
 *    disabled by resetting the SPE bit"). This driver refuses all of
 *    them while SPE is set - one rule instead of two, so that no caller
 *    has to remember which sentence a field got. Which of those the
 *    silicon really enforces is a different question and the bench asks
 *    it directly (the bench writes each field with SPE set and reports
 *    what stuck). The verbs that stay open under a running SPI are the
 *    ones that must be: SSI (the software select, whose whole use is to
 *    be moved under a live master), CRCNEXT (35.9.1: "written as soon
 *    as the last data is written in SPIx_DR"), the three interrupt
 *    enables, and the data register.
 *
 *  - There is no raw SPE clear in this file. disable() is 35.5.9's
 *    procedure - wait FTLVL = 00, wait BSY = 0, clear SPE, drain the
 *    RXFIFO until FRLVL = 00 - and it is the only verb that turns the
 *    peripheral off. That makes ES0548 2.12.1's workaround structural:
 *    the erratum's three cases are a master transmitter disabled with
 *    the data register full, a receive-only master, and a slave whose
 *    NSS was removed mid-transfer, and the first is exactly what
 *    "FTLVL = 00 then BSY = 0" excludes. The receive-only case has its
 *    own procedure and its own verb (disable_receive_only()), whose
 *    contract is the erratum's own advice: ignore BSY there.
 *
 *  - ES0548 2.12.2 says BSY may sporadically stay high at the end of a
 *    slave transfer. So nothing on the client side of this file waits on
 *    BSY: a received frame is RXNE, and the end of a transaction is the
 *    NSS pad going high.
 *
 *  - RXNE paces the host's receive loop and the FIFO is its
 *    write-ahead. TXE means "the transmit FIFO has room", which is true
 *    well before a frame is on the wire and true again immediately
 *    after; RXNE means "a frame has been shifted in", which on a
 *    full-duplex bus is exactly "one frame moved, both ways" - and
 *    reading DR is both the capture and the acknowledgement. The loop
 *    keeps the TXFIFO's worth of frames in flight (35.5.9: three byte
 *    frames, two half-words), reads one back on RXNE and writes the
 *    next, so the clock runs continuously while the loop keeps up and
 *    the transaction ends when the last frame has come back rather than
 *    when the last one was handed to the shifter - the edge the DMA
 *    engines end a block on too, the receive channel's last beat. In the
 *    CPHA = 0 modes that last RXNE comes half a bit before the frame's
 *    last edge (measured), so the receive loop's tail waits for the SCK
 *    pad's idle level after it (SpiHost's comment).
 *
 *  - The FIFO access width is part of the frame size (35.5.9, figure
 *    363): with DS <= 8 a frame is right-aligned in a byte and DR must
 *    be accessed a byte at a time, or the silicon packs two frames into
 *    one 16-bit access; with DS > 8 a frame is right-aligned in a
 *    half-word and DR is accessed 16 bits at a time. FRXTH must agree
 *    with the read width (1 = RXNE at a quarter of the FIFO, i.e. one
 *    byte; 0 = RXNE at a half, i.e. one half-word). Every read and write
 *    verb here therefore comes in a byte flavour and a half-word one,
 *    and data(size, v) picks by the size the caller states.
 *
 *  - The chip select a transaction is framed by is a GPIO, and the
 *    reason is 35.5.5: hardware NSS output falls
 *    "as soon as the SPI is enabled in master mode (SPE = 1)" and rises
 *    when it is disabled - it frames the peripheral's lifetime and not a
 *    transaction - while NSS pulse mode (35.5.12) frames a data frame,
 *    raising NSS between consecutive frames. Neither is what a device
 *    wants around a command plus its data. Both are resource facts the
 *    bench measures; the task's Request carries a PinRef.
 *
 *  - The vector is shared where the part has a SPI3: SPI2 and SPI3 sit
 *    on SPI2_3_IRQn (the reserve - stm32g0/device_tables.hpp, the table
 *    of what each part has, read off the device header - derives it
 *    from SPI3_BASE), so an app binds BRIO_STM32G0_SPI2_HANDLER and
 *    calls both instances' bodies.
 *
 *  - There is no kernel-clock multiplexer for SPI. The baud prescaler
 *    divides PCLK and nothing else (35.9.1's BR field says fPCLK), which
 *    is why init() takes the app's Clock tag and commit() is a pure
 *    re-resolution of the ceiling. The I2S half does have one - I2S1SEL
 *    / I2S2SEL, in CCIPR on the small parts and CCIPR2 on the G0Bx/G0Cx
 *    - and it is a resource verb of its own (i2s_kernel_clock()).
 */

#pragma once

#include <stdint.h>

#include <bit>
#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "stm32g0xx.h"

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "kernel/borrowed.hpp"
#include "util/vector_need.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/placement.hpp"
#include "util/spi_bus.hpp"

namespace brio {

// =============================================================================
// The vocabulary (35.9.1, 35.9.2)
// =============================================================================

/// Which end of the bus this instance is (CR1.MSTR). THERE IS A RUNTIME
/// DEMOTION on this peripheral: a master whose NSS input goes low raises
/// MODF and the silicon clears MSTR and SPE for it (35.5.11).
/// `Spi<n>::mode_fault()` reports it and clear_mode_fault() is the
/// chapter's own sequence.
enum class SpiRole : uint8_t { host = 1, client = 0 };

/// The four clock phase/polarity combinations, spelled the way every
/// target's SpiMode is - bit 1 is CPOL, bit 0 is CPHA - so a device
/// driver names one vocabulary wherever it runs. Here the two bits
/// happen to sit at the BOTTOM of CR1.
enum class SpiMode : uint8_t {
    mode0 = 0,   ///< SCK idle low,  first edge captures
    mode1 = 1,   ///< SCK idle low,  second edge captures
    mode2 = 2,   ///< SCK idle high, first edge captures
    mode3 = 3,   ///< SCK idle high, second edge captures
};

constexpr bool spi_cpol(SpiMode m) { return (static_cast<uint8_t>(m) & 0x02u) != 0; }
constexpr bool spi_cpha(SpiMode m) { return (static_cast<uint8_t>(m) & 0x01u) != 0; }

/// CR1.BR[2:0], all eight codes. The name is the DIVISION, which is what
/// a device's datasheet limit is spoken in. This prescaler reaches
/// div256.
enum class SpiClock : uint8_t {
    div2 = 0, div4 = 1, div8 = 2, div16 = 3,
    div32 = 4, div64 = 5, div128 = 6, div256 = 7,
};

constexpr uint16_t spi_division(SpiClock c) {
    return static_cast<uint16_t>(2u << static_cast<uint8_t>(c));
}

/// What SCK a code really produces at this PCLK.
constexpr uint32_t spi_sck_hz(uint32_t pclk_hz, SpiClock c) {
    return pclk_hz / spi_division(c);
}

constexpr uint32_t spi_max_sck_hz(uint32_t pclk_hz) { return pclk_hz / 2u; }
constexpr uint32_t spi_min_sck_hz(uint32_t pclk_hz) { return pclk_hz / 256u; }

/**
 * The FASTEST code at or below `max_sck_hz` - the chooser a device's
 * datasheet limit is spoken to. Nullopt when even PCLK/256 is too fast:
 * a ceiling this generator cannot honour is REFUSED and never rounded
 * up, because a bus run faster than a device's limit is a fault the
 * caller must see.
 */
constexpr std::optional<SpiClock> spi_rate_for(uint32_t pclk_hz, uint32_t max_sck_hz) {
    if (pclk_hz == 0u || max_sck_hz == 0u) {
        return {};
    }
    for (uint8_t i = 0; i <= static_cast<uint8_t>(SpiClock::div256); ++i) {
        const SpiClock c = static_cast<SpiClock>(i);
        if (spi_sck_hz(pclk_hz, c) <= max_sck_hz) {
            return c;
        }
    }
    return {};
}

/**
 * CR2.DS[3:0], the frame size in bits. The codes below 0011 are "Not
 * used" and 35.9.2 says the silicon FORCES them to 0111 (8-bit) rather
 * than ignoring the write - which is why this enum names only the twelve
 * real ones and spi_data_bits_valid() refuses the rest instead of
 * trusting a register that will lie about what it holds.
 */
enum class SpiDataSize : uint8_t {
    bits4 = 3, bits5 = 4, bits6 = 5, bits7 = 6, bits8 = 7,
    bits9 = 8, bits10 = 9, bits11 = 10, bits12 = 11,
    bits13 = 12, bits14 = 13, bits15 = 14, bits16 = 15,
};

constexpr uint8_t spi_data_bits(SpiDataSize d) {
    return static_cast<uint8_t>(static_cast<uint8_t>(d) + 1u);
}
constexpr bool spi_data_size_valid(SpiDataSize d) {
    return static_cast<uint8_t>(d) >= 3u && static_cast<uint8_t>(d) <= 15u;
}
/// SpiDataSize from a bit count, 4..16. Nullopt outside that range - the
/// chapter's own "the minimum data length is 4 bits".
constexpr std::optional<SpiDataSize> spi_data_size_of(uint8_t bits) {
    if (bits < 4u || bits > 16u) {
        return {};
    }
    return static_cast<SpiDataSize>(bits - 1u);
}
/// Whether a frame of this size occupies a HALF-WORD of the FIFO
/// (35.5.9's figure 363): 4..8 bits ride in a byte, 9..16 in a
/// half-word, and the access width must follow (the opening comment's
/// fact on the FIFO access width).
constexpr bool spi_frame_is_halfword(SpiDataSize d) { return spi_data_bits(d) > 8u; }
/// The mask of the bits a frame of this size really carries, so a
/// caller (and this file's own loops) can right-align a datum without
/// re-deriving the arithmetic.
constexpr uint16_t spi_frame_mask(SpiDataSize d) {
    return static_cast<uint16_t>((1u << spi_data_bits(d)) - 1u);
}

/// CR2.FRXTH, the RXFIFO threshold RXNE is raised at. It is not a free
/// choice: 35.5.7 step 3e makes it the read ACCESS SIZE, so it follows
/// the data size unless a caller is deliberately doing packed 8-bit
/// traffic through 16-bit accesses.
enum class SpiRxThreshold : uint8_t {
    half = 0,     ///< RXNE at 1/2 the FIFO: a 16-bit read
    quarter = 1,  ///< RXNE at 1/4 the FIFO: an 8-bit read
};

/// CR2.FRF: which protocol the frame is shaped by. TI mode forces the
/// clock polarity and phase and takes NSS away from SSM/SSI/SSOE
/// altogether (35.5.13).
enum class SpiFrameFormat : uint8_t { motorola = 0, ti = 1 };

/// How the two sides of CR1's NSS logic are set up (35.5.5, figure 361).
/// Not a register field: a reading of three bits (SSM, SSI, SSOE) that
/// makes the four legal arrangements nameable.
enum class SpiNss : uint8_t {
    /// SSM = 1: the pad is free, the internal select is SSI. A master
    /// drives SSI high (or MODF fires); a client drives it low to select
    /// itself. This is the arrangement the transfer engine uses.
    software = 0,
    /// SSM = 0, SSOE = 0: the pad is an INPUT. On a client it is the
    /// chip select; on a master it is the multi-master monitor whose low
    /// level raises MODF.
    hardware_input = 1,
    /// SSM = 0, SSOE = 1: master only, the pad is an OUTPUT that falls
    /// at SPE and rises when the peripheral is disabled.
    hardware_output = 2,
    /// hardware_output plus CR2.NSSP: a pulse between consecutive
    /// frames (35.5.12; master, Motorola, CPHA = 0 only).
    hardware_pulse = 3,
};

constexpr bool spi_nss_is_output(SpiNss n) {
    return n == SpiNss::hardware_output || n == SpiNss::hardware_pulse;
}
constexpr bool spi_nss_uses_pad(SpiNss n) { return n != SpiNss::software; }

/// CR1.BIDIMODE / BIDIOE / RXONLY as one reading: which wires a
/// transfer really uses (35.9.1). `full_duplex` is the reset state.
enum class SpiDirection : uint8_t {
    full_duplex = 0,        ///< BIDIMODE 0, RXONLY 0 - two data lines
    receive_only = 1,       ///< BIDIMODE 0, RXONLY 1 - simplex in
    bidi_receive = 2,       ///< BIDIMODE 1, BIDIOE 0 - one line, in
    bidi_transmit = 3,      ///< BIDIMODE 1, BIDIOE 1 - one line, out
};

constexpr bool spi_direction_is_bidi(SpiDirection d) {
    return d == SpiDirection::bidi_receive || d == SpiDirection::bidi_transmit;
}

/// CR1.CRCL: the length of the hardware checksum, independent of the
/// frame size (35.5.14 gives CRC8 or CRC16 for 8-bit and 16-bit frames
/// and NO CRC at all for every other frame size).
enum class SpiCrcLength : uint8_t { crc8 = 0, crc16 = 1 };

/// SPIx_SR, by name. Read-only but for CRCERR, which is rc_w0.
struct SpiFlag {
    static constexpr uint32_t rxne = SPI_SR_RXNE;
    static constexpr uint32_t txe = SPI_SR_TXE;
    static constexpr uint32_t chside = SPI_SR_CHSIDE;
    static constexpr uint32_t underrun = SPI_SR_UDR;
    static constexpr uint32_t crc_error = SPI_SR_CRCERR;
    static constexpr uint32_t mode_fault = SPI_SR_MODF;
    static constexpr uint32_t overrun = SPI_SR_OVR;
    static constexpr uint32_t busy = SPI_SR_BSY;
    static constexpr uint32_t frame_error = SPI_SR_FRE;
    /// Every error 35.6's table 206 puts behind ERRIE.
    static constexpr uint32_t errors = crc_error | mode_fault | overrun | frame_error | underrun;
};

/// CR2's three interrupt enables (table 206). ERRIE covers CRCERR,
/// MODF, OVR and FRE in SPI mode and UDR, OVR and FRE in I2S mode -
/// one enable, six conditions, which is why isr() hands the caller the
/// masked status rather than a decision.
struct SpiInterrupt {
    static constexpr uint32_t txe = SPI_CR2_TXEIE;
    static constexpr uint32_t rxne = SPI_CR2_RXNEIE;
    static constexpr uint32_t error = SPI_CR2_ERRIE;
    static constexpr uint32_t all = txe | rxne | error;
};

// =============================================================================
// Pads
// =============================================================================

/**
 * Where the four SPI signals sit, with the AF the DATASHEET gives each
 * signal on each pad (DS13560 tables 13..19). The same shape as
 * usart.hpp's UartPins, and the same standing caveat: NO HEADER SYMBOL
 * CAN CHECK AN ALTERNATE FUNCTION NUMBER. What this file checks is that
 * every pad named is a real one on this device (PinSel::valid() reads
 * the reserve's port table) and that no two of them are the same pad;
 * that the AF really carries SPIn's signal on that pad is the
 * datasheet's claim and the bench's proof.
 *
 * `nss` may be left default-constructed: a null NSS pad is the software
 * arrangement (SSM = 1), which is what the transfer engine uses and what
 * every host that frames its transactions with an ordinary GPIO wants.
 * The three data pads are all optional in the same weak sense - a
 * transmit-only host needs no MISO, a receive-only one no MOSI - and
 * each task below asserts the ones ITS role cannot do without.
 */
struct SpiPins {
    PinSel sck;
    PinSel miso;
    PinSel mosi;
    PinSel nss;

    constexpr bool has_nss() const { return nss.valid(); }
};

/// Two pads are the same pad.
constexpr bool spi_pins_collide(const PinSel& a, const PinSel& b) {
    return a.valid() && b.valid() && a.port == b.port && a.pin == b.pin;
}

/// SCK must exist (there is no SPI without a clock line) and no two
/// named pads may be the same one.
constexpr bool spi_pins_valid(const SpiPins& p) {
    if (!p.sck.valid()) {
        return false;
    }
    const PinSel all[4] = {p.sck, p.miso, p.mosi, p.nss};
    for (uint8_t i = 0; i < 4u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 4u; ++j) {
            if (spi_pins_collide(all[i], all[j])) {
                return false;
            }
        }
    }
    return true;
}

// =============================================================================
// The configuration
// =============================================================================

/**
 * Everything CR1 and CR2 hold, as one constexpr struct - the thing
 * configure() writes wholesale with SPE clear, and the thing the tasks
 * below cache so that a per-request change costs a disable/enable pair
 * only when something really moved.
 */
struct SpiConfig {
    SpiRole role = SpiRole::host;
    SpiMode mode = SpiMode::mode0;
    SpiClock clock = SpiClock::div16;      ///< host only: BR is ignored by a client
    SpiDataSize bits = SpiDataSize::bits8;
    bool lsb_first = false;
    SpiNss nss = SpiNss::software;
    SpiDirection direction = SpiDirection::full_duplex;
    SpiFrameFormat format = SpiFrameFormat::motorola;

    /// FRXTH. `automatic` is not a code: leave it as the default and
    /// configure() derives it from `bits` (35.5.7 step 3e), which is
    /// what every unpacked transfer wants. State it only for packed
    /// 8-bit traffic through 16-bit accesses.
    std::optional<SpiRxThreshold> rx_threshold{};

    /// 35.5.14. `polynomial` must be ODD (the chapter says so twice and
    /// the silicon does not check); 0x0007 is the reset value.
    bool crc = false;
    SpiCrcLength crc_length = SpiCrcLength::crc8;
    uint16_t crc_polynomial = 0x0007u;

    /// CR2's DMA request enables and the packing bits that go with them
    /// (35.9.2: LDMA_* matter only with the corresponding DMAEN set and
    /// a 16-bit access to an 8-bit frame).
    bool dma_transmit = false;
    bool dma_receive = false;
    bool last_dma_transmit_odd = false;
    bool last_dma_receive_odd = false;

    /// The internal select a software-NSS instance presents to itself.
    /// A MASTER must keep this HIGH or MODF fires the moment SPE rises;
    /// a client selects itself with it low. configure() therefore
    /// defaults it FROM THE ROLE when it is not stated.
    std::optional<bool> software_select{};
};

/// The SSI a configuration really applies: the caller's when stated,
/// otherwise "a master selects nothing, a client selects itself".
constexpr bool spi_software_select(const SpiConfig& c) {
    return c.software_select.value_or(c.role == SpiRole::host);
}

/// The FRXTH a configuration really applies: the caller's when stated,
/// otherwise the one the frame size implies.
constexpr SpiRxThreshold spi_rx_threshold(const SpiConfig& c) {
    if (c.rx_threshold) {
        return *c.rx_threshold;
    }
    return spi_frame_is_halfword(c.bits) ? SpiRxThreshold::half : SpiRxThreshold::quarter;
}

/**
 * The rules the chapter states and the registers do not enforce. Each
 * clause is one sentence of RM0444 ch. 35, named in the comment, so a
 * refusal can be traced to the silicon's own claim rather than to this
 * driver's taste.
 */
constexpr bool spi_config_valid(const SpiConfig& c) {
    if (!spi_data_size_valid(c.bits)) {
        return false;   // 35.9.2: a "Not used" code is FORCED to 8-bit
    }
    if (c.crc) {
        // 35.5.14: "The SPI offers CRC8 or CRC16 calculation
        // independently of the frame data length, which can be fixed to
        // 8-bit or 16-bit. For all the other data frame lengths, no CRC
        // is available."
        if (c.bits != SpiDataSize::bits8 && c.bits != SpiDataSize::bits16) {
            return false;
        }
        if ((c.crc_polynomial & 1u) == 0u) {
            return false;   // 35.9.5: "The polynomial value should be odd only"
        }
    }
    if (c.format == SpiFrameFormat::ti) {
        // 35.5.13: TI mode "makes the configuration of NSS management
        // through the SPIx_CR1 and SPIx_CR2 registers (SSM, SSI, SSOE)
        // impossible", and 35.9.2's NSSP note says NSSP "has no meaning
        // if CPHA = 1, or FRF = 1".
        if (c.nss == SpiNss::hardware_pulse) {
            return false;
        }
    }
    if (c.nss == SpiNss::hardware_pulse) {
        // 35.5.12: NSS pulse mode "takes effect only if the SPI
        // interface is configured as Motorola SPI master (FRF = 0) with
        // capture on the first edge (CPHA = 0)".
        if (c.role != SpiRole::host || spi_cpha(c.mode)) {
            return false;
        }
    }
    if (c.nss == SpiNss::hardware_output && c.role != SpiRole::host) {
        return false;   // 35.5.5: "this configuration is only used when the MCU is master"
    }
    if (c.last_dma_transmit_odd && !c.dma_transmit) {
        return false;   // 35.9.2: LDMA_TX "has significance only if TXDMAEN is set"
    }
    if (c.last_dma_receive_odd && !c.dma_receive) {
        return false;
    }
    if ((c.last_dma_transmit_odd || c.last_dma_receive_odd) && spi_frame_is_halfword(c.bits)) {
        return false;   // ...and only "if packing mode is used (data length <= 8-bit)"
    }
    return true;
}

/// CR1 for a configuration, SPE clear. The enable is a separate store,
/// deliberately: 35.5.8 wants the client up and its first datum loaded
/// before the master's clock arrives, so the two acts are two verbs.
constexpr uint32_t spi_cr1(const SpiConfig& c) {
    uint32_t v = 0;
    if (spi_direction_is_bidi(c.direction)) {
        v |= SPI_CR1_BIDIMODE;
        if (c.direction == SpiDirection::bidi_transmit) {
            v |= SPI_CR1_BIDIOE;
        }
    } else if (c.direction == SpiDirection::receive_only) {
        v |= SPI_CR1_RXONLY;
    }
    if (c.crc) {
        v |= SPI_CR1_CRCEN;
        if (c.crc_length == SpiCrcLength::crc16) {
            v |= SPI_CR1_CRCL;
        }
    }
    if (c.nss == SpiNss::software) {
        v |= SPI_CR1_SSM;
    }
    if (spi_software_select(c)) {
        v |= SPI_CR1_SSI;
    }
    if (c.lsb_first) {
        v |= SPI_CR1_LSBFIRST;
    }
    v |= static_cast<uint32_t>(c.clock) << SPI_CR1_BR_Pos;
    if (c.role == SpiRole::host) {
        v |= SPI_CR1_MSTR;
    }
    if (spi_cpol(c.mode)) {
        v |= SPI_CR1_CPOL;
    }
    if (spi_cpha(c.mode)) {
        v |= SPI_CR1_CPHA;
    }
    return v;
}

/// CR2 for a configuration, interrupt enables OFF (they are the task's
/// to arm and the ISR's to drop).
constexpr uint32_t spi_cr2(const SpiConfig& c) {
    uint32_t v = static_cast<uint32_t>(c.bits) << SPI_CR2_DS_Pos;
    if (spi_rx_threshold(c) == SpiRxThreshold::quarter) {
        v |= SPI_CR2_FRXTH;
    }
    if (c.last_dma_transmit_odd) {
        v |= SPI_CR2_LDMATX;
    }
    if (c.last_dma_receive_odd) {
        v |= SPI_CR2_LDMARX;
    }
    if (c.format == SpiFrameFormat::ti) {
        v |= SPI_CR2_FRF;
    }
    if (c.nss == SpiNss::hardware_pulse) {
        v |= SPI_CR2_NSSP;
    }
    if (spi_nss_is_output(c.nss)) {
        v |= SPI_CR2_SSOE;
    }
    if (c.dma_transmit) {
        v |= SPI_CR2_TXDMAEN;
    }
    if (c.dma_receive) {
        v |= SPI_CR2_RXDMAEN;
    }
    return v;
}

// =============================================================================
// The I2S half of the block (35.7, 35.9.8, 35.9.9)
// =============================================================================

/// I2SCFGR.I2SSTD - the four audio protocols of 35.7.2.
enum class I2sStandard : uint8_t {
    philips = 0,        ///< WS falls one bit before the MSB
    msb_justified = 1,  ///< left justified
    lsb_justified = 2,  ///< right justified
    pcm = 3,            ///< PCMSYNC then chooses short or long frame sync
};

/// I2SCFGR.DATLEN. Code 11 is "Not allowed" and is not spelled.
enum class I2sDataLength : uint8_t { bits16 = 0, bits24 = 1, bits32 = 2 };

/// I2SCFGR.CHLEN, the channel frame. It is only a choice with
/// DATLEN = 16-bit; for 24 and 32 the silicon fixes it at 32 whatever is
/// written (35.9.8's own note), which is why i2s_channel_bits() below
/// answers with the EFFECTIVE width and not with the bit.
enum class I2sChannelLength : uint8_t { bits16 = 0, bits32 = 1 };

/// I2SCFGR.I2SCFG - which side of the wire, and which direction. An I2S
/// is half duplex by construction (35.3), so the direction is part of
/// the mode and not a separate flag.
enum class I2sMode : uint8_t {
    slave_transmit = 0,
    slave_receive = 1,
    master_transmit = 2,
    master_receive = 3,
};

constexpr bool i2s_is_master(I2sMode m) {
    return m == I2sMode::master_transmit || m == I2sMode::master_receive;
}
constexpr bool i2s_is_transmit(I2sMode m) {
    return m == I2sMode::slave_transmit || m == I2sMode::master_transmit;
}

/// The channel frame really in force: 32 bits for any data length above
/// 16 (35.9.8's CHLEN note), the caller's choice otherwise.
constexpr uint8_t i2s_channel_bits(I2sDataLength d, I2sChannelLength c) {
    if (d != I2sDataLength::bits16) {
        return 32u;
    }
    return c == I2sChannelLength::bits32 ? 32u : 16u;
}

constexpr uint8_t i2s_data_bits(I2sDataLength d) {
    switch (d) {
        case I2sDataLength::bits16: return 16u;
        case I2sDataLength::bits24: return 24u;
        default: return 32u;
    }
}

struct I2sConfig {
    I2sMode mode = I2sMode::master_transmit;
    I2sStandard standard = I2sStandard::philips;
    I2sDataLength data_length = I2sDataLength::bits16;
    I2sChannelLength channel_length = I2sChannelLength::bits16;
    /// PCMSYNC - long frame synchronization. Meaningful only with
    /// `standard == pcm` (35.9.8).
    bool pcm_long_frame = false;
    /// CKPOL: the steady level of CK. NOT a sampling-edge choice - the
    /// chapter's own note says CKPOL "does not affect the CK edge
    /// sensitivity used to receive or transmit the SD and WS signals".
    bool clock_idle_high = false;
    /// ASTRTEN (35.9.8): a slave that starts on the WS LEVEL rather
    /// than on its transition, so a receiver joining a stream already
    /// running does not wait for the next frame boundary.
    bool asynchronous_start = false;
    /// I2SPR, master only: the linear prescaler, its odd bit and the
    /// master-clock output. I2SDIV must be strictly above 1.
    uint8_t divider = 2;
    bool divider_odd = false;
    bool master_clock_out = false;
};

/// 35.9.9: I2SDIV = 0 and 1 are forbidden values, and the master clock
/// and prescaler mean nothing on a slave (they are simply not written).
constexpr bool i2s_config_valid(const I2sConfig& c) {
    if (!i2s_is_master(c.mode)) {
        return true;
    }
    return c.divider >= 2u;
}

/**
 * The sampling frequency a prescaler produces, 35.7.4's own four
 * formulas as one function: the denominator is 256 (I2S with MCK), 128
 * (PCM with MCK), or 32 / 16 times (CHLEN + 1) without it, all over
 * (2 x I2SDIV + ODD). Returns 0 for a configuration that has no answer
 * (a slave, or a forbidden divider) rather than dividing by zero.
 */
constexpr uint32_t i2s_sampling_hz(uint32_t ker_hz, const I2sConfig& c) {
    if (!i2s_is_master(c.mode) || c.divider < 2u) {
        return 0;
    }
    const uint32_t div = 2u * static_cast<uint32_t>(c.divider) + (c.divider_odd ? 1u : 0u);
    const bool pcm = c.standard == I2sStandard::pcm;
    uint32_t factor;
    if (c.master_clock_out) {
        factor = pcm ? 128u : 256u;
    } else {
        const uint32_t chlen = i2s_channel_bits(c.data_length, c.channel_length) == 32u ? 2u : 1u;
        factor = (pcm ? 16u : 32u) * chlen;
    }
    return ker_hz / (factor * div);
}

/**
 * The prescaler pair that comes CLOSEST to `fs` at this kernel clock -
 * the inverse of i2s_sampling_hz(), searched rather than solved because
 * the ODD bit makes the divisor a half-integer ladder. Nullopt when the
 * answer would need a divider below 2 or above 255.
 *
 * `base` is only used for its standard, its lengths and its MCK flag;
 * the returned copy carries the divider and the odd bit filled in.
 */
constexpr std::optional<I2sConfig> i2s_prescaler_for(uint32_t ker_hz, uint32_t fs,
                                                     I2sConfig base) {
    if (ker_hz == 0u || fs == 0u || !i2s_is_master(base.mode)) {
        return {};
    }
    const bool pcm = base.standard == I2sStandard::pcm;
    uint32_t factor;
    if (base.master_clock_out) {
        factor = pcm ? 128u : 256u;
    } else {
        const uint32_t chlen = i2s_channel_bits(base.data_length, base.channel_length) == 32u ? 2u : 1u;
        factor = (pcm ? 16u : 32u) * chlen;
    }
    // The exact real divisor, rounded to nearest half-integer: div2 is
    // (2 x I2SDIV + ODD), so search that integer directly.
    const uint32_t want = (ker_hz + (factor * fs) / 2u) / (factor * fs);
    if (want < 4u || want > 511u) {
        return {};
    }
    base.divider = static_cast<uint8_t>(want / 2u);
    base.divider_odd = (want & 1u) != 0u;
    if (base.divider < 2u) {
        return {};
    }
    return base;
}

constexpr uint32_t i2s_cfgr(const I2sConfig& c) {
    uint32_t v = SPI_I2SCFGR_I2SMOD;
    if (c.asynchronous_start) {
        v |= SPI_I2SCFGR_ASTRTEN;
    }
    v |= static_cast<uint32_t>(c.mode) << SPI_I2SCFGR_I2SCFG_Pos;
    if (c.standard == I2sStandard::pcm && c.pcm_long_frame) {
        v |= SPI_I2SCFGR_PCMSYNC;
    }
    v |= static_cast<uint32_t>(c.standard) << SPI_I2SCFGR_I2SSTD_Pos;
    if (c.clock_idle_high) {
        v |= SPI_I2SCFGR_CKPOL;
    }
    v |= static_cast<uint32_t>(c.data_length) << SPI_I2SCFGR_DATLEN_Pos;
    if (c.channel_length == I2sChannelLength::bits32) {
        v |= SPI_I2SCFGR_CHLEN;
    }
    return v;
}

constexpr uint32_t i2s_pr(const I2sConfig& c) {
    uint32_t v = c.divider;
    if (c.divider_odd) {
        v |= SPI_I2SPR_ODD;
    }
    if (c.master_clock_out) {
        v |= SPI_I2SPR_MCKOE;
    }
    return v;
}

/// RCC_CCIPR(2)'s I2SnSEL codes, the same four in both registers
/// (5.4.21, 5.4.22).
enum class I2sClock : uint8_t { sysclk = 0, pllpclk = 1, hsi16 = 2, ckin = 3 };

// =============================================================================
// The resource
// =============================================================================

template <uint8_t n>
struct Spi {
    static_assert(spi_present(n),
                  "brio Spi: this device has no such SPI instance (the device header "
                  "declares no SPIn_BASE for it: SPI1 and SPI2 on every STM32G0, SPI3 "
                  "only on the G0B1/G0C1 class)");

    Spi() = delete;

    static constexpr uint8_t index = n;

    /// Table 205's "I2S support" row, from the reserve (which derives it
    /// from the presence of a SPI3, the footnote's own condition).
    static constexpr bool has_i2s_mode = spi_has_i2s(n);
    /// Every instance of this family has the enhanced NSSP and TI modes,
    /// hardware CRC, 4..16-bit frames and 32-bit FIFOs - table 205's
    /// other rows are the same in all three columns. Stated as constants
    /// so the bench can compare a table with a register.
    static constexpr bool has_nss_pulse = true;
    static constexpr bool has_ti_mode = true;
    static constexpr bool has_crc = true;
    static constexpr uint8_t fifo_bits = 32;
    /// Table 205's last row: "Wake-up capability from Low-power Sleep".
    static constexpr bool wakes_from_low_power_sleep = true;

    static SPI_TypeDef& regs() { return *reinterpret_cast<SPI_TypeDef*>(spi_base(n)); }
    static constexpr IRQn_Type irq() { return spi_irq(n); }

    /// The DMAMUX request ids of this instance (table 56), published
    /// BY THE PERIPHERAL - stm32g0/dma.hpp takes a plain number and
    /// knows nothing about SPIs.
    static constexpr uint8_t dma_rx_request() { return spi_dma_rx_request(n); }
    static constexpr uint8_t dma_tx_request() { return spi_dma_tx_request(n); }
    /// The address an engine pours into or drains from. It is ONE
    /// register for both directions and both widths; which width an
    /// access uses is the engine's element type.
    static volatile void* data_address() { return &regs().DR; }

    /**
     * THE HEADER'S OWN ANSWER to the I2S question, at run time.
     * IS_I2S_ALL_INSTANCE(x) is a pointer comparison - a fine expression
     * and a useless constant one - so it cannot key the reserve, but
     * folded against a constant &regs() it costs nothing and is the
     * SECOND opinion the bench compares the reserve's table and the
     * silicon against, the way usart_is_full() is checked.
     */
    static bool has_i2s() { return IS_I2S_ALL_INSTANCE(&regs()) != 0; }

    // ---- clocks and reset ---------------------------------------------------

    /// The APB clock of the block. Dead registers without it.
    static void bus_clock(bool on) {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else {
            Rcc::apb1_clock(bc.mask, on);
        }
    }
    static bool bus_clock() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.mask);
        } else {
            return Rcc::apb1_clock(bc.mask);
        }
    }

    /// Software reset through RCC: every register back to its reset
    /// value, which is the one way out of a state the chapter has no
    /// sequence for (35.5.9 names it itself: "by initializing all the
    /// SPI registers with a software reset via ... the SPIiRST bits").
    static void reset() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.mask);
        } else {
            Rcc::apb1_reset(bc.mask);
        }
    }

    /// I2SnSEL, where the instance has an I2S. False - with NOTHING
    /// written - on an instance that has not, and on a part whose
    /// selector register this device does not carry.
    static bool i2s_kernel_clock(I2sClock c) {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            (void)c;
            return false;
        } else if constexpr (sel.ccipr2) {
            return Rcc::kernel_clock2(sel.pos, static_cast<uint8_t>(c));
        } else {
            Rcc::kernel_clock(sel.pos, static_cast<uint8_t>(c));
            return true;
        }
    }
    static I2sClock i2s_kernel_clock() {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            return I2sClock::sysclk;
        } else if constexpr (sel.ccipr2) {
            return static_cast<I2sClock>(Rcc::kernel_clock2(sel.pos) & 0x3u);
        } else {
            return static_cast<I2sClock>(Rcc::kernel_clock(sel.pos));
        }
    }

    // ---- the enable, and the disable PROCEDURE ------------------------------

    static bool enabled() { return (regs().CR1 & SPI_CR1_SPE) != 0u; }

    /// Turn the peripheral on. 35.5.8: a CLIENT should be enabled - and
    /// hold its first datum - before the master's clock arrives, which
    /// is why this is a verb of its own and not the tail of configure().
    static void enable() { regs().CR1 = regs().CR1 | SPI_CR1_SPE; }

    /**
     * THE BUDGETS OF THE BOUNDED WAITS BELOW, each derived from what it
     * waits for, in turns of a polling loop (wait_sr()).
     *
     * A turn is never under 7 core cycles: at least a load of SR, a test
     * of the flag, a test of the budget with its decrement and a taken
     * branch back, 2 + 1 + 1 + 1 + 2 cycles on the Cortex-M0+ (ARM DDI
     * 0484C 3.3, table 3-1) - the release listing's turn is 9 (two taken
     * branches and a compare) - flash wait states and the APB's only
     * adding to it.
     * The core runs at most 16 HCLK cycles to one PCLK cycle (RCC_CFGR.PPRE,
     * RM0444 5.4.3).
     *
     * The slowest SPI bit this generator makes is 256 PCLK cycles (CR1.BR,
     * 35.9.1), a frame at most 16 bits (CR2.DS, 35.9.2), and the TXFIFO
     * holds 32 bits (35.5.9): FTLVL empties once the frame in the shifter
     * and the first of the FIFO's are out - 32 bits - and BSY falls at the
     * end of the last frame, 16 more.
     */
    static constexpr uint32_t poll_turn_cycles = 7u;
    static constexpr uint32_t spi_bit_core_cycles = 256u * 16u;
    static constexpr uint32_t ftlvl_spins = (32u * spi_bit_core_cycles + poll_turn_cycles - 1u) / poll_turn_cycles;
    static constexpr uint32_t bsy_spins = (16u * spi_bit_core_cycles + poll_turn_cycles - 1u) / poll_turn_cycles;
    static_assert(ftlvl_spins == 18'725u && bsy_spins == 9'363u, "the comment above states the arithmetic");

    /// SR polled until the bits of `mask` all read `set` (or all clear),
    /// at most `spins` turns: false when the budget ran out first.
    static bool wait_sr(uint32_t mask, bool set, uint32_t spins) {
        const uint32_t want = set ? mask : 0u;
        while ((regs().SR & mask) != want) {
            if (spins == 0u) {
                return false;
            }
            --spins;
        }
        return true;
    }

    /// 35.5.9's DISABLE PROCEDURE, and the only way this driver turns the
    /// peripheral off:
    ///   1. wait FTLVL = 00 (nothing left to transmit)
    ///   2. wait BSY = 0    (the last frame is through)
    ///   3. clear SPE
    ///   4. read DR until FRLVL = 00 (nothing left unread)
    ///
    /// ES0548 2.12.1's workaround falls out of steps 1 and 2 for the
    /// master-transmit case it names. Both waits are BOUNDED by the
    /// slowest the generator can make them (ftlvl_spins, bsy_spins above),
    /// and a wait that runs out returns false with SPE cleared anyway: an
    /// engine that reports is worth more than one that hangs. A CLIENT's
    /// FIFO empties at its host's clock, which this chip cannot bound: the
    /// same budget covers a host no slower than this generator's slowest
    /// rung at this chip's PCLK, and answers that a window the host closed
    /// left answers standing in the FIFO, which never leave - false, SPE
    /// cleared and the FIFO flushed by the clear (35.5.9).
    ///
    /// Returns false when a wait ran out (the flags are left readable for
    /// whoever wants to say WHICH).
    static bool disable() {
        bool ok = wait_sr(SPI_SR_FTLVL, false, ftlvl_spins);
        ok = wait_sr(SPI_SR_BSY, false, bsy_spins) && ok;
        regs().CR1 = regs().CR1 & ~SPI_CR1_SPE;
        flush_rx();
        return ok;
    }

    /**
     * 35.5.9's OTHER disable procedure, for the receive-only modes whose
     * clock only stops when SPE does: clear SPE first, then wait BSY,
     * then drain. The caller owns the timing - the chapter's "within the
     * specific time window ... between the sampling time of its first
     * bit and before its last bit transfer starts" is a decision only a
     * program that knows the frame boundaries can make.
     *
     * ES0548 2.12.1's second case says BSY is unreliable HERE, so the
     * wait is bounded and its result is reported rather than trusted.
     */
    static bool disable_receive_only() {
        regs().CR1 = regs().CR1 & ~SPI_CR1_SPE;
        const bool ok = wait_sr(SPI_SR_BSY, false, bsy_spins);   // the frame in flight, at most
        flush_rx();
        return ok;
    }

    /// Read DR until FRLVL says the RXFIFO is empty (step 4 on its own,
    /// for the paths that need it without the whole procedure - a fresh
    /// transaction must not capture the previous one's leftovers).
    static void flush_rx() {
        uint32_t left = 8u;   // the FIFO is four frames deep at most
        while ((regs().SR & SPI_SR_FRLVL) != 0u && left-- != 0u) {
            (void)*dr_byte_view();
        }
    }

    // ---- configuration: every one of these refuses while SPE is set ---------

    /// The whole of CR1 and CR2 in one pair of stores, plus CRCPR.
    /// Refused - nothing written - while the instance is enabled or the
    /// configuration breaks one of the chapter's own rules.
    static bool configure(const SpiConfig& c) {
        if (enabled() || !spi_config_valid(c)) {
            return false;
        }
        regs().CR1 = spi_cr1(c);
        regs().CR2 = spi_cr2(c);
        regs().CRCPR = c.crc_polynomial;
        return true;
    }

    static bool role(SpiRole r) {
        if (enabled()) {
            return false;
        }
        regs().CR1 = r == SpiRole::host ? (regs().CR1 | SPI_CR1_MSTR)
                                        : (regs().CR1 & ~SPI_CR1_MSTR);
        return true;
    }
    static SpiRole role() {
        return (regs().CR1 & SPI_CR1_MSTR) != 0u ? SpiRole::host : SpiRole::client;
    }

    /// CPOL and CPHA together - 35.5.6's Note makes them one act ("prior
    /// to changing the CPOL/CPHA bits the SPI must be disabled").
    static bool mode(SpiMode m) {
        if (enabled()) {
            return false;
        }
        uint32_t v = regs().CR1 & ~(SPI_CR1_CPOL | SPI_CR1_CPHA);
        if (spi_cpol(m)) {
            v |= SPI_CR1_CPOL;
        }
        if (spi_cpha(m)) {
            v |= SPI_CR1_CPHA;
        }
        regs().CR1 = v;
        return true;
    }
    static SpiMode mode() {
        const uint32_t v = regs().CR1;
        return static_cast<SpiMode>(((v & SPI_CR1_CPOL) != 0u ? 2u : 0u) |
                                    ((v & SPI_CR1_CPHA) != 0u ? 1u : 0u));
    }

    static bool clock(SpiClock c) {
        if (enabled()) {
            return false;
        }
        regs().CR1 = (regs().CR1 & ~SPI_CR1_BR) |
                     (static_cast<uint32_t>(c) << SPI_CR1_BR_Pos);
        return true;
    }
    static SpiClock clock() {
        return static_cast<SpiClock>((regs().CR1 & SPI_CR1_BR) >> SPI_CR1_BR_Pos);
    }

    static bool bit_order(bool lsb_first) {
        if (enabled()) {
            return false;
        }
        regs().CR1 = lsb_first ? (regs().CR1 | SPI_CR1_LSBFIRST)
                               : (regs().CR1 & ~SPI_CR1_LSBFIRST);
        return true;
    }
    static bool lsb_first() { return (regs().CR1 & SPI_CR1_LSBFIRST) != 0u; }

    /// DS and FRXTH move together: the threshold IS the access size
    /// (35.5.7 step 3e), so a data size written on its own would leave
    /// the receiver reading at the wrong granularity. Pass a threshold
    /// only for packed traffic.
    static bool data_size(SpiDataSize d, std::optional<SpiRxThreshold> th = {}) {
        if (enabled() || !spi_data_size_valid(d)) {
            return false;
        }
        const SpiRxThreshold t =
            th.value_or(spi_frame_is_halfword(d) ? SpiRxThreshold::half
                                                 : SpiRxThreshold::quarter);
        uint32_t v = (regs().CR2 & ~(SPI_CR2_DS | SPI_CR2_FRXTH)) |
                     (static_cast<uint32_t>(d) << SPI_CR2_DS_Pos);
        if (t == SpiRxThreshold::quarter) {
            v |= SPI_CR2_FRXTH;
        }
        regs().CR2 = v;
        return true;
    }
    static SpiDataSize data_size() {
        return static_cast<SpiDataSize>((regs().CR2 & SPI_CR2_DS) >> SPI_CR2_DS_Pos);
    }
    /// FRXTH on its own - the ONE verb of this group that is legal under
    /// a running SPI, and deliberately so: 35.5.9's own note makes the
    /// last odd frame of a packed reception readable by MOVING the
    /// threshold when FRLVL = 01, which can only happen mid-transfer.
    static void rx_threshold(SpiRxThreshold t) {
        regs().CR2 = t == SpiRxThreshold::quarter ? (regs().CR2 | SPI_CR2_FRXTH)
                                                  : (regs().CR2 & ~SPI_CR2_FRXTH);
    }
    static SpiRxThreshold rx_threshold() {
        return (regs().CR2 & SPI_CR2_FRXTH) != 0u ? SpiRxThreshold::quarter
                                                  : SpiRxThreshold::half;
    }

    static bool direction(SpiDirection d) {
        if (enabled()) {
            return false;
        }
        uint32_t v = regs().CR1 & ~(SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE | SPI_CR1_RXONLY);
        if (spi_direction_is_bidi(d)) {
            v |= SPI_CR1_BIDIMODE;
            if (d == SpiDirection::bidi_transmit) {
                v |= SPI_CR1_BIDIOE;
            }
        } else if (d == SpiDirection::receive_only) {
            v |= SPI_CR1_RXONLY;
        }
        regs().CR1 = v;
        return true;
    }
    static SpiDirection direction() {
        const uint32_t v = regs().CR1;
        if ((v & SPI_CR1_BIDIMODE) != 0u) {
            return (v & SPI_CR1_BIDIOE) != 0u ? SpiDirection::bidi_transmit
                                              : SpiDirection::bidi_receive;
        }
        return (v & SPI_CR1_RXONLY) != 0u ? SpiDirection::receive_only
                                          : SpiDirection::full_duplex;
    }
    /// The ONE bidirectional knob that is meant to move under a running
    /// SPI: BIDIOE turns the single data line round (35.9.1 puts no
    /// enable condition on it, unlike BIDIMODE's neighbours).
    static void bidi_output(bool on) {
        regs().CR1 = on ? (regs().CR1 | SPI_CR1_BIDIOE) : (regs().CR1 & ~SPI_CR1_BIDIOE);
    }

    static bool nss(SpiNss arrangement) {
        if (enabled()) {
            return false;
        }
        uint32_t c1 = regs().CR1 & ~SPI_CR1_SSM;
        uint32_t c2 = regs().CR2 & ~(SPI_CR2_SSOE | SPI_CR2_NSSP);
        if (arrangement == SpiNss::software) {
            c1 |= SPI_CR1_SSM;
        }
        if (spi_nss_is_output(arrangement)) {
            c2 |= SPI_CR2_SSOE;
        }
        if (arrangement == SpiNss::hardware_pulse) {
            c2 |= SPI_CR2_NSSP;
        }
        regs().CR1 = c1;
        regs().CR2 = c2;
        return true;
    }
    static SpiNss nss() {
        if ((regs().CR1 & SPI_CR1_SSM) != 0u) {
            return SpiNss::software;
        }
        if ((regs().CR2 & SPI_CR2_NSSP) != 0u) {
            return SpiNss::hardware_pulse;
        }
        return (regs().CR2 & SPI_CR2_SSOE) != 0u ? SpiNss::hardware_output
                                                 : SpiNss::hardware_input;
    }

    /// CR1.SSI - the internal select a software-NSS instance presents to
    /// itself. LEGAL UNDER A RUNNING SPI on purpose: pulling it low
    /// under a live master is how a program stages a mode fault, and
    /// holding it low is how a software-NSS client selects itself.
    static void software_select(bool selected) {
        regs().CR1 = selected ? (regs().CR1 & ~SPI_CR1_SSI)
                              : (regs().CR1 | SPI_CR1_SSI);
    }
    /// True while the internal select says "selected" (SSI LOW).
    static bool software_selected() { return (regs().CR1 & SPI_CR1_SSI) == 0u; }

    static bool frame_format(SpiFrameFormat f) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = f == SpiFrameFormat::ti ? (regs().CR2 | SPI_CR2_FRF)
                                             : (regs().CR2 & ~SPI_CR2_FRF);
        return true;
    }
    static SpiFrameFormat frame_format() {
        return (regs().CR2 & SPI_CR2_FRF) != 0u ? SpiFrameFormat::ti
                                                : SpiFrameFormat::motorola;
    }

    // ---- CRC (35.5.14) ------------------------------------------------------

    static bool crc(bool on, SpiCrcLength len = SpiCrcLength::crc8) {
        if (enabled()) {
            return false;
        }
        uint32_t v = regs().CR1 & ~(SPI_CR1_CRCEN | SPI_CR1_CRCL);
        if (on) {
            v |= SPI_CR1_CRCEN;
            if (len == SpiCrcLength::crc16) {
                v |= SPI_CR1_CRCL;
            }
        }
        regs().CR1 = v;
        return true;
    }
    static bool crc() { return (regs().CR1 & SPI_CR1_CRCEN) != 0u; }
    static SpiCrcLength crc_length() {
        return (regs().CR1 & SPI_CR1_CRCL) != 0u ? SpiCrcLength::crc16 : SpiCrcLength::crc8;
    }

    /// 35.9.5: the polynomial must be ODD, and the silicon does not
    /// check - so this verb does, and refuses an even one before a
    /// register is touched.
    static bool crc_polynomial(uint16_t poly) {
        if (enabled() || (poly & 1u) == 0u) {
            return false;
        }
        regs().CRCPR = poly;
        return true;
    }
    static uint16_t crc_polynomial() { return static_cast<uint16_t>(regs().CRCPR); }

    /**
     * CR1.CRCNEXT: the next frame out is the transmit checksum. LEGAL
     * UNDER A RUNNING SPI by necessity - 35.9.1 says it "has to be
     * written as soon as the last data is written in the SPIx_DR
     * register", which is the middle of a transfer by definition.
     */
    static void crc_next() { regs().CR1 = regs().CR1 | SPI_CR1_CRCNEXT; }
    static bool crc_next_pending() { return (regs().CR1 & SPI_CR1_CRCNEXT) != 0u; }

    static uint16_t rx_crc() { return static_cast<uint16_t>(regs().RXCRCR); }
    static uint16_t tx_crc() { return static_cast<uint16_t>(regs().TXCRCR); }

    /// 35.5.14's "if the SPI is disabled during a communication" reset of
    /// the two checksum accumulators: disable, clear CRCEN, set it again,
    /// enable. The caller gets the peripheral back exactly as it handed
    /// it over - which is why this is one verb and not four.
    /// Returns the disable procedure's own answer.
    static bool restart_crc() {
        const bool was_enabled = enabled();
        const bool ok = was_enabled ? disable() : true;
        regs().CR1 = regs().CR1 & ~SPI_CR1_CRCEN;
        regs().CR1 = regs().CR1 | SPI_CR1_CRCEN;
        if (was_enabled) {
            enable();
        }
        return ok;
    }

    // ---- DMA (35.5.9) -------------------------------------------------------

    static bool dma_transmit(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | SPI_CR2_TXDMAEN) : (regs().CR2 & ~SPI_CR2_TXDMAEN);
        return true;
    }
    static bool dma_receive(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | SPI_CR2_RXDMAEN) : (regs().CR2 & ~SPI_CR2_RXDMAEN);
        return true;
    }
    static bool dma_transmit() { return (regs().CR2 & SPI_CR2_TXDMAEN) != 0u; }
    static bool dma_receive() { return (regs().CR2 & SPI_CR2_RXDMAEN) != 0u; }

    /// LDMA_TX / LDMA_RX (35.9.2): "the total number of data to transmit
    /// by DMA is odd", which the silicon needs to know because a packed
    /// 16-bit access carries TWO frames and the last one would otherwise
    /// drag a dummy along. Enable-protected by the register's own words.
    static bool last_dma_transmit_odd(bool odd) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = odd ? (regs().CR2 | SPI_CR2_LDMATX) : (regs().CR2 & ~SPI_CR2_LDMATX);
        return true;
    }
    static bool last_dma_receive_odd(bool odd) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = odd ? (regs().CR2 | SPI_CR2_LDMARX) : (regs().CR2 & ~SPI_CR2_LDMARX);
        return true;
    }

    // ---- the data register, in both widths ----------------------------------

    /**
     * THE TWO ACCESS WIDTHS ARE TWO DIFFERENT REGISTERS as far as this
     * FIFO is concerned, and the device header declares only the wide
     * one (`__IO uint32_t DR`). So the narrow views are made from the
     * SAME address, through an integer: a pointer-to-pointer cast is
     * what -Wstrict-aliasing objects to, and going by way of uintptr_t
     * says what is meant - "the byte at this address" - without asking
     * the compiler to believe two incompatible pointers alias.
     */
    static volatile uint8_t* dr_byte_view() {
        return reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(&regs().DR));
    }
    static volatile uint16_t* dr_halfword_view() {
        return reinterpret_cast<volatile uint16_t*>(reinterpret_cast<uintptr_t>(&regs().DR));
    }

    /// An 8-bit access: one frame with DS <= 8, or the LOW frame of a
    /// packed pair. Writing DR as a byte is the ONLY way to put a single
    /// short frame in the FIFO (35.5.9's "Data packing").
    static void data_byte(uint8_t v) { *dr_byte_view() = v; }
    static uint8_t data_byte() { return *dr_byte_view(); }

    /// A 16-bit access: one frame with DS > 8, or a PACKED PAIR of short
    /// ones. The FIFO does not care which - the frame size does.
    static void data_halfword(uint16_t v) { *dr_halfword_view() = v; }
    static uint16_t data_halfword() { return *dr_halfword_view(); }

    /// One frame of the stated size, the access width picked for the
    /// caller (the rule of figure 363, as code).
    static void data(SpiDataSize d, uint16_t v) {
        if (spi_frame_is_halfword(d)) {
            data_halfword(v);
        } else {
            data_byte(static_cast<uint8_t>(v));
        }
    }
    static uint16_t data(SpiDataSize d) {
        return spi_frame_is_halfword(d) ? data_halfword() : data_byte();
    }

    // ---- status -------------------------------------------------------------

    static uint32_t status() { return regs().SR; }
    static bool rxne() { return (regs().SR & SPI_SR_RXNE) != 0u; }
    static bool txe() { return (regs().SR & SPI_SR_TXE) != 0u; }
    static bool busy() { return (regs().SR & SPI_SR_BSY) != 0u; }
    static bool channel_right() { return (regs().SR & SPI_SR_CHSIDE) != 0u; }

    /// FTLVL / FRLVL as frame-ish quarters, 0..3 (35.9.3). They are the
    /// only honest witness of what is still in flight, BSY being what
    /// ES0548 2.12.2 says it is.
    static uint8_t tx_level() {
        return static_cast<uint8_t>((regs().SR & SPI_SR_FTLVL) >> SPI_SR_FTLVL_Pos);
    }
    static uint8_t rx_level() {
        return static_cast<uint8_t>((regs().SR & SPI_SR_FRLVL) >> SPI_SR_FRLVL_Pos);
    }

    static bool overrun() { return (regs().SR & SPI_SR_OVR) != 0u; }
    static bool mode_fault() { return (regs().SR & SPI_SR_MODF) != 0u; }
    static bool crc_error() { return (regs().SR & SPI_SR_CRCERR) != 0u; }
    static bool frame_error() { return (regs().SR & SPI_SR_FRE) != 0u; }
    static bool underrun() { return (regs().SR & SPI_SR_UDR) != 0u; }

    /// 35.5.11's OVR sequence: "a read access to the SPI_DR register
    /// followed by a read access to the SPI_SR register". Not a W1C, not
    /// a store - two reads in that order, which is why it is a verb.
    static void clear_overrun() {
        (void)regs().DR;
        (void)regs().SR;
    }

    /**
     * 35.5.11's MODF sequence: "Make a read or write access to the
     * SPIx_SR register while the MODF bit is set. Then write to the
     * SPIx_CR1 register." The silicon has already cleared SPE and MSTR
     * for the program - it forced this instance into slave mode - so the
     * caller decides what to restore; this verb only performs the
     * sequence and hands CR1 back unchanged.
     *
     * The two steps are kept adjacent: CR1 is read BEFORE the SR access
     * and the value kept is written back, so no other access to the block
     * falls between step one and step two (`CR1 = CR1` would load CR1
     * between them). The chapter does not forbid such an access, but a
     * QingKe part of the same SPI generation leaves MODF standing after
     * one (brio/ch32vx03/spi.hpp), and the strict order costs nothing.
     * Measured on the STM32G0B1RE by test_stm32_spi's letter a (SPI1,
     * from a fresh fault each time, interrupts masked): the strict
     * sequence clears the flag, and so does the sequence with a CR1, a
     * CR2 or a second SR read between the steps - on this part the extra
     * access costs nothing either way.
     *
     * Returns whether the flag went down - a report, not a promise. The
     * chapter does not say the flag is down on the very next read (the
     * peripheral's register interface runs on PCLK), so the answer is SR
     * read up to `mode_fault_settle_reads` times, leaving at the first read
     * that finds it down: every APB read takes at least two PCLK cycles (a
     * setup and an access phase), so the bound covers 64 PCLK cycles at
     * any prescaler. On the STM32G0B1RE the first read already finds it
     * down. Main context or a handler; does not mask; on a fault that will
     * not clear it spends those reads and answers false.
     */
    static bool clear_mode_fault() {
        const uint32_t cr1 = regs().CR1;
        (void)regs().SR;
        regs().CR1 = cr1;
        for (uint8_t i = 0; i < mode_fault_settle_reads; ++i) {
            if (!mode_fault()) {
                return true;
            }
        }
        return false;
    }

    /// clear_mode_fault()'s bound on its re-reads of SR (its comment).
    static constexpr uint8_t mode_fault_settle_reads = 32;

    /// 35.9.3: CRCERR is rc_w0 - "cleared by software writing 0".
    static void clear_crc_error() { regs().SR = regs().SR & ~SPI_SR_CRCERR; }

    /// 35.5.11: "The FRE flag is cleared when SPIx_SR register is read."
    static void clear_frame_error() { (void)regs().SR; }

    /// The I2S underrun (35.7.8), cleared the way OVR is: read SR.
    static void clear_underrun() { (void)regs().SR; }

    // ---- interrupts ---------------------------------------------------------

    /// Arm (`on`) or drop the enables in `mask` (SpiInterrupt's bits).
    /// Legal under a running SPI and from any context: the
    /// read-modify-write of CR2 runs with interrupts masked for its
    /// duration, because the handler drops its own enable through the
    /// same register.
    static void interrupts(uint32_t mask, bool on) {
        InterruptGuard guard;   // CR2 is read-modify-write and shared with the handler
        regs().CR2 = on ? (regs().CR2 | mask) : (regs().CR2 & ~mask);
    }
    static uint32_t interrupts() { return regs().CR2 & SpiInterrupt::all; }
    static void rxne_interrupt(bool on) { interrupts(SpiInterrupt::rxne, on); }
    static void txe_interrupt(bool on) { interrupts(SpiInterrupt::txe, on); }
    static void error_interrupt(bool on) { interrupts(SpiInterrupt::error, on); }

    /**
     * The instance's ISR BODY: which sources are both raised AND
     * enabled, as one mask. It decides nothing and clears nothing - what
     * a received frame means is the caller's, and reading DR is the
     * caller's too, because only the caller knows where the frame goes.
     *
     * ERRIE is one enable for six flags, so the error bits come back
     * together and the caller's handler is what tells OVR from MODF.
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t sr = regs().SR;
        const uint32_t cr2 = regs().CR2;
        uint32_t served = 0;
        if ((cr2 & SPI_CR2_RXNEIE) != 0u) {
            served |= sr & SpiFlag::rxne;
        }
        if ((cr2 & SPI_CR2_TXEIE) != 0u) {
            served |= sr & SpiFlag::txe;
        }
        if ((cr2 & SPI_CR2_ERRIE) != 0u) {
            served |= sr & SpiFlag::errors;
        }
        return served;
    }

    // ---- the I2S personality ------------------------------------------------

    static bool i2s_mode() { return (regs().I2SCFGR & SPI_I2SCFGR_I2SMOD) != 0u; }
    static bool i2s_enabled() { return (regs().I2SCFGR & SPI_I2SCFGR_I2SE) != 0u; }

    /**
     * Put the block in I2S mode and configure it whole (35.7.5's steps
     * 1..3 in the chapter's own order: the prescaler first, then the
     * configuration register with I2SMOD in it). Refused - nothing
     * written - on an instance table 205 gives no I2S, while the SPI is
     * enabled, while the I2S already is, or on a configuration that
     * breaks 35.9.9's divider rule.
     */
    static bool i2s_configure(const I2sConfig& c) {
        if constexpr (!has_i2s_mode) {
            (void)c;
            return false;
        } else {
            if (enabled() || i2s_enabled() || !i2s_config_valid(c)) {
                return false;
            }
            regs().I2SPR = i2s_pr(c);
            regs().I2SCFGR = i2s_cfgr(c);
            return true;
        }
    }

    /// Back to SPI Motorola mode: I2SMOD cleared, with the I2S off.
    /// Refused while either enable stands.
    static bool spi_mode() {
        if (enabled() || i2s_enabled()) {
            return false;
        }
        regs().I2SCFGR = 0;
        return true;
    }

    /// 35.7.5 step 5. Nothing else may be written after it.
    static bool i2s_enable() {
        if constexpr (!has_i2s_mode) {
            return false;
        } else {
            if (!i2s_mode()) {
                return false;
            }
            regs().I2SCFGR = regs().I2SCFGR | SPI_I2SCFGR_I2SE;
            return true;
        }
    }

    /// The longest I2S channel slot, in core cycles: a frame (1 / fs) is at
    /// most 256 x (2 x I2SDIV + ODD) = 256 x 511 kernel clock cycles
    /// (35.7.4, the master clock out), a slot half of it, and the kernel
    /// clock is never slower than PCLK (35.7.4's warning), so at most 16
    /// core cycles a kernel cycle - in either role, the host's clock bound
    /// by the same warning on a correctly clocked bus.
    static constexpr uint32_t i2s_slot_spins = (128u * 511u * 16u + poll_turn_cycles - 1u) / poll_turn_cycles;
    static_assert(i2s_slot_spins == 149'504u, "the comment above states the arithmetic");

    /// 35.7.5's transmitter shutdown: "to switch off the I2S, by clearing
    /// I2SE, it is mandatory to wait for TXE = 1 and BSY = 0" - TXE within
    /// the slot in flight, BSY at the end of the next, each wait bounded by
    /// i2s_slot_spins. Returns false when either ran out.
    static bool i2s_stop_transmit() {
        bool ok = wait_sr(SPI_SR_TXE, true, i2s_slot_spins);
        ok = wait_sr(SPI_SR_BSY, false, i2s_slot_spins) && ok;
        regs().I2SCFGR = regs().I2SCFGR & ~SPI_I2SCFGR_I2SE;
        return ok;
    }

    /**
     * The RECEIVER's shutdown is I2SE cleared and nothing else, and the
     * WAIT BEFORE IT IS THE CALLER'S: 35.7.5 gives three different
     * sequences keyed by DATLEN, CHLEN and I2SSTD, each of them "wait
     * for the (second to) last RXNE, then wait N I2S clock cycles using
     * a software loop" - and how long an I2S clock cycle is depends on a
     * prescaler this side of a slave link does not own. A driver that
     * guessed would be stating a fact it cannot enforce.
     */
    static void i2s_disable() { regs().I2SCFGR = regs().I2SCFGR & ~SPI_I2SCFGR_I2SE; }

    static I2sMode i2s_configuration() {
        return static_cast<I2sMode>((regs().I2SCFGR & SPI_I2SCFGR_I2SCFG) >>
                                    SPI_I2SCFGR_I2SCFG_Pos);
    }
    static I2sStandard i2s_standard() {
        return static_cast<I2sStandard>((regs().I2SCFGR & SPI_I2SCFGR_I2SSTD) >>
                                        SPI_I2SCFGR_I2SSTD_Pos);
    }
    static I2sDataLength i2s_data_length() {
        return static_cast<I2sDataLength>((regs().I2SCFGR & SPI_I2SCFGR_DATLEN) >>
                                          SPI_I2SCFGR_DATLEN_Pos);
    }
    static I2sChannelLength i2s_channel_length() {
        return (regs().I2SCFGR & SPI_I2SCFGR_CHLEN) != 0u ? I2sChannelLength::bits32
                                                          : I2sChannelLength::bits16;
    }
    static uint8_t i2s_divider() { return static_cast<uint8_t>(regs().I2SPR & 0xFFu); }
    static bool i2s_divider_odd() { return (regs().I2SPR & SPI_I2SPR_ODD) != 0u; }
    static bool i2s_master_clock_out() { return (regs().I2SPR & SPI_I2SPR_MCKOE) != 0u; }
};

// =============================================================================
// The engine slot tag
// =============================================================================

/*
 * `NoDmaEngine` comes from stm32g0/dma_engine.hpp, and it lives in a
 * file of its own for the reason that file states: a driver with an
 * optional engine slot must not include stm32g0/dma.hpp, or every
 * program with a bus would carry the DMA controller. This file reaches
 * its engines only through their own published names - start(),
 * start_fixed(), start_discard(), service(), complete(), abandon(),
 * stop(), flag_complete, flag_error - and the slot file's vocabulary
 * (DmaIrq, dma_beat_aligned), and never spells a DmaChannel.
 */

/// Both engines or neither, and never the same channel twice - the
/// UartTask rule, restated for a bus whose completion is the RECEIVE
/// block's.
template <typename Tx, typename Rx>
constexpr bool spi_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

/// A DMA transfer error as a BusDone status: the first engine-defined
/// code bus_master.hpp reserves. On an engineless host status() is
/// spi_ok by construction
/// and this code is unreachable.
inline constexpr uint8_t spi_dma_fault = bus_engine_status;

// =============================================================================
// The host task
// =============================================================================

// A polled wait that ran out ends the transaction with spi_stalled
// (util/spi_bus.hpp's code): no frame came back within the budget a
// transaction is given (the request's wire time and two frames more at the
// applied rate, in polls of at least a cycle each, budget_for()), the select
// and the D/C are raised and the block reset, which is
// what clears the frames its TXFIFO holds, so the next request starts clean and
// the program calls nothing. It cannot happen
// on a host whose clock runs, and a report beats a frame of garbage returned
// in silence. No frame is lost here: the
// polled loops keep no more frames in flight than the receive FIFO
// holds, and the engines' receive channel outranks their transmit one
// (the class comment).

/**
 * SpiLine<line>: the SPI tasks' hold on one NVIC line, keyed by the line
 * itself. SPI2 and SPI3 share one where the part has a SPI3 (spi_irq(),
 * stm32g0/device_tables.hpp: SPI2_3_IRQn), so a host with engines and a
 * client on the other instance - or two host types over one instance -
 * are users of the same line: it is enabled when its first user takes it
 * and disabled when its last gives it back, never under another user. A
 * user's own flag makes a second take() or a give() without a take()
 * change nothing, so an init() repeated without a release() counts once.
 * Called by the tasks' init() and release() alone, setup verbs; the count's
 * test and change sit under one InterruptGuard, a few instructions, so
 * that two active objects of a preemptive kernel releasing two instances
 * cannot both read the same count. Where SPI1, or SPI2 on a part with no
 * SPI3, has a line of its own, the count is that instance's alone and the
 * line goes on and off with its one user, as a plain enable would.
 */
template <IRQn_Type line>
struct SpiLine {
    SpiLine() = delete;

    static void take(bool& held) {
        InterruptGuard guard;   // the decision: the count's test and change
        if (held) {
            return;
        }
        held = true;
        if (users_++ == 0u) {
            Nvic::enable(line);
        }
    }

    static void give(bool& held) {
        InterruptGuard guard;
        if (!held) {
            return;
        }
        held = false;
        if (--users_ == 0u) {
            Nvic::disable(line);
        }
    }

    /// How many users hold the line now.
    static uint8_t users() { return users_; }

private:
    static inline uint8_t users_ = 0;
};

/**
 * SpiHost<n, pins, TxEngine, RxEngine, Placement>
 *
 * The transfer ENGINE util/spi_bus.hpp drives (which owns arbitration,
 * the pending FIFO, replies and the per-bus timeout). This task owns the
 * wire: the chip select, the D/C line of display-style devices, the
 * polled loops and the two optional DMA engines.
 *
 * TRANSACTION DESCRIPTOR (Request) - two phases in ONE chip-select
 * window, the shape every target's SpiHost carries:
 *
 *   phase 1 (optional): cmd[cmd_len] transmitted with DC LOW
 *   phase 2 (optional): len frames with DC HIGH, FULL-DUPLEX -
 *                       transmit tx[] (or 0xFF dummies if tx == null),
 *                       capture into rx[] (or discard if rx == null)
 *
 * CS is ACTIVE LOW and asserted/released by the engine around the whole
 * transaction; dc may be a null PinRef. Buffer ownership travels with
 * the request (Lease::reply: the client hands the spans off until its
 * SpiDone comes back). A zero-total-length request completes on the spot
 * without touching the wire.
 *
 * THE TWO WAYS (docs/design/spi-bus.md, "Two ways to run a request"):
 *
 * A REQUEST RUNS ON THE ENGINE IT NAMES, whatever its length; no cost
 * decides anything here (docs/stm32g0/spi.md gives the figures as
 * guidance for the program that names one).
 *
 *  - POLLED (`SpiEngine::polled`): the loops below inside start(), at every
 *    length and on every host, the engines never touched, so a polled
 *    request depends on no interrupt vector.
 *  - DMA (`SpiEngine::dma`): the engines, start() returning false and
 *    dma_isr() ending the transaction. In this order: on a host with no
 *    engines it is refused - start() answers true at once with
 *    spi_rejected in status(), before it touches the block, the select or
 *    the D/C, so nothing reaches the wire; `has_dma` says so at compile
 *    time. An empty request completes on the spot. What the engines cannot
 *    carry is refused the same way, before anything moves: frames of 9 to
 *    16 bits on byte engines, or out of or into a buffer not half-word
 *    aligned (engines_carry()). A command phase followed by a data phase
 *    runs in the transmit-only loop inside start(), then the data phase on
 *    the engines - one fixed rule: a command is short by nature, and a
 *    block of its own would cost a second launch and a second interrupt;
 *    a stall there ends the request as a polled one's does. A command with
 *    no data phase is the block. ONE BUSY CHECK, first of all: a request
 *    while this host's own block is still on the engines is refused
 *    spi_rejected (in start()'s returned SpiStart alone, util/spi_bus.hpp)
 *    before the select, the D/C or the block moves, polled or
 *    not - the only check there is, no other owner holding the channels
 *    (docs/design/dma.md, "The ownership rule"). A block on the engines
 *    arms the instance's error interrupt (ERRIE) for its whole tenure, the
 *    instance's line enabled at init(): a receive channel not served while
 *    the TXFIFO's frames and the one in the shifter cross finds the RXFIFO
 *    full, OVR (35.5.11), the frame and every one after it lost, and the
 *    block's count short for ever; error_isr(), the body the program binds
 *    to the instance's vector, ends the block with spi_dma_fault. A polled
 *    request arms none of the block's interrupts.
 *    AT ITS END, OK OR FAILED, A REQUEST LEAVES THE SELECT AND THE D/C
 *    HIGH - a stall in a command phase and a transfer error included.
 *
 * WHEN A REQUEST ENDS THE WIRE HAS ENDED. The select rises, and start()
 * or dma_isr() answers true, after the last SCK edge, also for a caller
 * that frames the select itself. The receive shapes end on their last
 * RXNE, which in the CPHA = 0 modes comes half a bit before the frame's
 * last edge (measured), so their tail waits for the SCK pad's idle level,
 * on the transaction's budget (wire_ended()); the transmit-only shape's
 * tail, FTLVL and then BSY, is already after the edge (measured at /256,
 * where an early end would show). The
 * engines' completion needs no wait: half a bit is at most 128 core
 * cycles here (PCLK is HCLK, and /256 the slowest code), and the vector's
 * own body is longer (measured: the pad already idle when dma_isr()
 * answers, at every code, docs/stm32g0/spi.md).
 *
 * THE REQUEST IS LENT FOR THE CALL (util/bus_master.hpp's contract): it is
 * read through the reference and copied nowhere, but for the select and
 * the D/C of a request on the engines, the two pads its completion moves.
 * The fields are laid out with the pointers and the pins first and the
 * bytes last, so that the descriptor is forty bytes with no padding. THE
 * FIELD NAMES ARE THE CONTRACT every family's Request shares; the order is
 * this family's, and a designated initializer follows it.
 *
 * LEN IS A FRAME COUNT AND THE FRAME SIZE IS THE REQUEST'S. With the
 * default 8-bit frames a frame is a byte and `len` is a byte count,
 * which is the shared Request's own meaning and what lets a device
 * client compile unchanged. With `bits` above 8 a frame occupies TWO
 * bytes of the caller's buffer, in the CPU's own order (low byte first),
 * and `len` still counts frames: a 16-bit request of len 4 moves four
 * frames out of eight bytes. Below 8 bits the frame still occupies one
 * byte, right-aligned, with the unused top bits ignored on the way out
 * and read back as zero (figure 363).
 *
 * WHY THE CHIP SELECT IS A GPIO. 35.5.5: hardware NSS output "is driven
 * low as soon as the SPI is enabled in master mode (SPE = 1), and is
 * kept low until the SPI is disabled" - it frames the peripheral's
 * lifetime, not a transaction - and NSS pulse mode (35.5.12) raises NSS
 * between two consecutive DATA FRAMES. Every device this engine is for
 * wants a select that spans a command and its answer, so the Request
 * carries a PinRef of its own and the two hardware arrangements stay
 * resource facts the bench measures.
 *
 * THE FIFO IS THE WRITE-AHEAD (35.5.9, "RXFIFO and TXFIFO"). The
 * receiving polled loops keep AHEAD frames in flight - written to the
 * TXFIFO and not yet read back from the RXFIFO - so that the shifter
 * always finds its next frame in the FIFO and the clock never stops
 * between frames while the loop keeps up: three 8-bit frames or two
 * 16-bit ones, the number the chapter gives for the TXFIFO ("TXFIFO can
 * only store up to three when the data frame format is not greater than
 * 8 bits"; two half-words fill its 32 bits), four for the packed loop
 * whose pairs the chapter's TXE rule admits. What a late handler costs is
 * a GAP ON THE BUS, never a frame: once the TXFIFO has run dry the clock
 * waits for the refill. RXNE, with the threshold the frame size implies
 * (FRXTH at a quarter for byte frames, a half for half-word ones - 35.5.7
 * step 3e), is the one flag that means one frame moved both ways, and
 * reading DR is both the capture and the acknowledgement.
 *
 * THE POLLED LOOP comes in two shapes, decided once per phase. A phase
 * that reads nothing back - every command phase, a display's pixel run
 * - is TRANSMIT-ONLY: frames go into the TXFIFO as TXE says there is
 * room, nothing waits for an answer, the FIFO's own depth is what is
 * in flight, and the tail waits for the last bit (FTLVL, then BSY),
 * clears the overrun the unread echoes raised and drains them - the
 * chapter's own transmit-only arrangement, wire-bound at every rate. A
 * phase that READS keeps its answers paced by count: the frames in
 * flight written ahead, then one read and one write per RXNE, the
 * width and the null tx decided once (one loop body per shape, nothing
 * tested per frame but the flag), and for byte frames of
 * packed_min_frames or more PACKED - two frames per access to DR each
 * way (35.5.9's data packing), two pairs in flight, the last odd frame
 * by a byte access with the threshold moved for it - so that a byte
 * frame costs half a loop turn (measured: the frame-by-frame loop ran
 * at 41 cycles a frame against the wire's 32 at PCLK/4, the packed one
 * at 36 in all, its slope 34.75). The bounded wait is one budget for the whole transaction.
 *
 * NO FRAME IN FLIGHT IS EVER LOST TO AN OVERRUN, UNDER ANY INTERRUPT.
 * The loops run with interrupts enabled, so every handler of the image
 * is a window in which a frame can come back unread; what is in flight
 * on the receive shapes is at most the RXFIFO's own capacity (three or
 * four bytes, two half-words), so every frame written has a place to
 * wait and a late loop finds its frames, not an OVR - the bound a
 * one-deep block has to compute from its longest handler is here the
 * FIFO's size, at every rate. The transmit-only shape reads nothing
 * and clears what it did not read.
 *
 * THE D/C FLIP IS A GAP. The command frames and the data frames are two
 * sequences: the data phase is written only after the LAST command frame
 * has come back, because the D/C pin must change between the last
 * command bit and the first data bit and the FIFO would run the two
 * phases back to back. The gap is the turnaround, once per request that
 * has both phases - the loop's, whichever engine the data phase runs on.
 *
 * NOTHING IS FLUSHED BEFORE A TRANSACTION. In master mode a frame enters
 * the RXFIFO only for a frame the master clocked (35.5.9: the clock runs
 * "while any data is present in the TXFIFO"), and every path here leaves
 * it empty - the receive loops by count, the transmit-only loop by draining
 * on FRLVL at its tail, the engines by their block - so a fresh transaction
 * finds the RXFIFO empty. A polled wait that ran out, a spi_dma_fault and
 * recover() reset the block, which empties both FIFOs; init() drains the
 * RXFIFO after the enable, once.
 *
 * AFTER A STALL OR A TRANSFER ERROR THE NEXT REQUEST STARTS ON A CLEAN BLOCK,
 * whoever calls it, and the program calls nothing: the host does it, because
 * it is the one type there is both in direct use and under the arbiter, and
 * the arbiter goes on to the next waiting request before the requester has
 * run. A stall resets the block inside start(), main context, the select
 * released FIRST: this block drives SCK only while SPE is set, so the RCC's
 * pulse leaves the pad to whatever else holds the wire and the enable after it
 * drives it again, an edge a device still selected would count (measured with a
 * pull on the wire, docs/stm32g0/spi.md). The write-ahead
 * makes the reset the cure and not a courtesy: frames written to the TXFIFO
 * stand there when the block does not clock, 35.5.9's disable procedure cannot
 * empty them (it waits for FTLVL = 00 and then gives up), and they would go out
 * in front of the next request. A transfer error is met in the channels' vector,
 * which decides and does not work: the channels put away, the select released,
 * a flag saying a reset is owed; the next start() tests that flag first - two
 * loads and a branch a request, no call - and pays the reset out of line,
 * 10.4.7's "stop this peripheral in DMA mode" before the next block. The flag is
 * written in the vector only while a transaction is in flight and read and
 * cleared in main context only when none is, so it needs no critical section;
 * prime() pays it too, for a caller that frames the select itself and must have
 * the pad settled before it selects. With a null select the program's own select
 * stands through the stall's reset: the host cannot release what it does not hold.
 * reset_block() is the one sequence, called by the stall, by the owed reset and
 * by recover(), and it waits for nothing: behind a released select nobody wants
 * the last frame 35.5.9's procedure lets out. What it cannot do: the pulse does
 * not open a closed clock gate, so there the next request stalls too, on its own
 * budget, and the first one after the gate reopens finds the registers at their
 * reset values and stalls as well, unless recover() ran first
 * (docs/stm32g0/spi.md has both figures).
 *
 * THE PER-REQUEST CHIP-SELECT DELAY:
 * cs_setup_us is spent spinning in start() (main context, bounded by the
 * byte) between the CS assertion and the first clock, timed by
 * cortexm/delay.hpp's delay_us(clock, us) for the clock init() was given:
 * init() binds that wait (cortexm/delay.hpp's DelayBound) and start()
 * calls it through the one pointer, so the wait reads the clock's own
 * record when it runs - the watched form under the dynamic clock, which
 * starts again when a preempting round moves the rate under it - and
 * nothing of it is stored at a commit. A SETUP THE WAIT WOULD REFUSE IS A
 * REQUEST REFUSED: start() asks the bound judgement (delay_admits())
 * before the select moves, and a setup it would not serve - SysTick not
 * running (no Ticker and no SysTickCounter started yet), the rate not
 * settled (a switch in progress, a Stop's wake before restore()) - is
 * answered spi_rejected, nothing on the wire and neither the select nor
 * the D/C moved. THE WAIT JUDGES AGAIN WHEN IT BEGINS, and only a clock
 * round in between can change the answer. In a cooperative program none
 * lands there (a dispatch runs to its end), and under the preemptive kernel
 * a bus object answers the round after its own dispatch. An active object
 * that calls start() itself and is not among the power manager's voters has
 * neither protection: the round may move SCK under its frames, and where it
 * lands on 125 or 250 kHz (below) a setup judged servable is refused with
 * the select low - start() releases the select and the D/C and answers
 * spi_rejected, nothing clocked. Such an object is named a voter
 * (docs/design/spi-bus.md, "Chip-select setup time is a device parameter").
 * The cap below one SysTick period is judged too: a setup is refused when
 * its cycles, at the rate's cycles per microsecond rounded up, reach the
 * period (a millisecond or longer: a Ticker's tps divides 1000). At
 * 500 kHz and above no byte of microseconds reaches it; the internal
 * root's slowest rates do - with a 1 ms tick, at 125 kHz (1 cycle a
 * microsecond, a period of 125 cycles) a setup of 125 us or more is
 * refused, at 250 kHz one of 250 us or more - and the program gives the
 * bus a faster rate or asks a shorter setup (docs/stm32g0/spi.md). A zero
 * costs one test and no call.
 *
 * THE TWO OPTIONAL DMA ENGINE SLOTS (stm32g0/usart.hpp's shape, for
 * the same reason: an engineless build must stay byte-identical, so the
 * slots default to NoDmaEngine and every DMA branch folds away under
 * `if constexpr`). With engines named, a block runs on the DMA: the RX
 * channel drains DR on the RXNE request, the TX channel feeds it on TXE,
 * and the block is complete when the RECEIVE block completes - the last
 * frame is on the wire until it has been shifted back in. A null tx
 * feeds all-ones from a held source, a null rx (and a lone command block's
 * echo) drains into a held sink.
 *
 * ONE INTERRUPT A REQUEST. The transmit engine is armed for its ERRORS
 * alone (DmaIrq::error_only): its completion proves nothing the receive
 * block's does not - every frame that came back was clocked out first,
 * so the receive channel's last beat is strictly after the transmit
 * channel's - and the host completes it on that proof.
 *
 * THE BEAT IS THE FRAME. A frame of eight bits or fewer is a byte access
 * to DR and a 9- to 16-bit frame a half-word one (35.5.9, figure 363),
 * and the engines take the width per block from the span they are
 * handed: engines whose element is uint16_t serve both, engines of
 * uint8_t serve the byte frames alone. A wide request whose engines are
 * bytes or whose buffer is not half-word aligned (10.4.3's note - the
 * DMA cannot read a half-word across one) is refused, as the list above
 * says, and engines_carry() decides BEFORE the select. The
 * PACKED arrangement (8-bit frames through 16-bit DMA accesses, with
 * LDMA_TX/LDMA_RX for an odd count) is a RESOURCE fact and not this
 * task's: it needs the caller's own buffer layout, and the bench drives
 * it with raw engines.
 *
 * THE DMA CONTROLLER IS THE APP'S. The engines arm CHANNELS of a
 * controller somebody else owns (their arm() opens its clock and never
 * resets it; the controller has no init() of its own), and a driver
 * that reset the shared block would stop every other channel in the
 * program.
 *
 * NOTHING KICKS A STALLED FIRST BEAT HERE, and the absence is
 * stm32g0/dma.hpp's own measured fact: 10.4.3's handshake is
 * level-driven, so a channel enabled while TXE already stands moves its
 * first beat by itself.
 *
 * A DMA TRANSFER ERROR is the one failure this otherwise ACK-less bus
 * can detect: the request completes with spi_dma_fault in status()
 * instead of pretending, and CS is raised either way so the bus is
 * released; the block's reset is the next start()'s (above).
 *
 * WHAT A CLOCK SWITCH DOES TO A TRANSFER IN FLIGHT: it breaks it. BR is
 * a DIVISION of PCLK, so a rate change moves SCK under the frame being
 * shifted and the client's sampling point with it; commit() therefore
 * only re-resolves the ceiling, and A DYNAMIC
 * CLOCK MUST NOT BE SWITCHED WITH A TRANSACTION IN FLIGHT. The bus AO
 * is the natural place to enforce that (it knows when the queue is
 * empty) and util/bus_master.hpp's PrepareSleep voter is the pattern; no
 * engine can enforce it from below, so it is stated and not pretended.
 *
 * WHERE THE HOT PATH RUNS FROM: the host's placement, its last template
 * parameter (util/placement.hpp), taken by ONE function - the polled
 * transaction: the command phase, the D/C flip and the data phase in
 * whichever of the loops below the request picks, both widths - which
 * start() calls once a request. Under InFlash, the default, it is a
 * function of its own in the flash (polled_transaction() says why);
 * under InRam one instance in SRAM (`.fast_text.brio`), called through
 * the linker's long-branch veneer from the flash. At 64 MHz the flash
 * answers at two wait states behind the prefetch and the cache (RM0444
 * 3.3.4, 3.3.5), which hide most of what that costs this body, and the
 * SRAM at none (2.3): the receive loop at PCLK/2 is a tenth faster from
 * SRAM and a short request 1 to 25 cycles (docs/stm32g0/spi.md has every
 * figure, both placements). The engines'
 * path takes no placement: their completion (dma_isr()) is one entry a
 * block, inline in its vector, which a program may place in
 * `.fast_text`, and start() programs a block once a transaction. The
 * receive tail's wait for the wire's end is the polled transaction's own,
 * in its placement.
 *
 * ISR wiring (app glue): the engines' vectors and, a host with engines,
 * the instance's own (the reserve derives the shared SPI2/SPI3 line's
 * spelling, BRIO_STM32G0_SPI2_HANDLER):
 *   extern "C" void DMA1_Channel1_IRQHandler() {
 *       if (SpiHw::dma_isr()) { brio::post<SpiBus>(brio::TransferDone{SpiHw::status()}); }
 *   }
 *   extern "C" void DMA1_Channel2_3_IRQHandler() {
 *       if (SpiHw::dma_isr()) { brio::post<SpiBus>(brio::TransferDone{SpiHw::status()}); }
 *   }
 *   extern "C" void SPI1_IRQHandler() {
 *       if (SpiHw::error_isr()) { brio::post<SpiBus>(brio::TransferDone{SpiHw::status()}); }
 *   }
 */
template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
class SpiHost {
    using S = Spi<n>;

    static_assert(HotPlacement<Placement, Stm32g0Platform<>>,
                  "brio SpiHost: the placement is util/placement.hpp's InFlash (the default) or InRam");

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from stm32g0/dma.hpp, or NoDmaEngine (the default)");
    // BOTH OR NEITHER: a block's completion is the RECEIVE channel's, so a
    // TX engine alone has no edge to complete on and an RX engine alone
    // would have nothing to clock its frames.
    static_assert(TxEngine::present == RxEngine::present,
                  "brio SpiHost: name both DMA engines or neither - the data phase is "
                  "full-duplex and its completion is the RECEIVE block's");
    static_assert(spi_engines_distinct<TxEngine, RxEngine>(),
                  "brio SpiHost: the two engines must ride two different DMA channels");
    // Each engine's channel is this instance's request's, for the whole
    // image (docs/design/dma.md, "The ownership rule"): another owner on
    // either channel, or this request on another channel, does not compile.
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::rx>>());

    static_assert(spi_pins_valid(pins),
                  "brio SpiHost: these SPI pads are not a link - SCK must be a real pad "
                  "of this device and no two signals may name the same pin");
    static_assert(pins.sck.valid() && pins.mosi.valid(),
                  "brio SpiHost: a host needs SCK and MOSI; MISO is optional only for a "
                  "write-only bus, and every path of this engine reads the receive side "
                  "back (see the class comment on RXNE)");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<pins.miso.valid() ? pins.miso.port : pins.sck.port,
                        pins.miso.valid() ? pins.miso.pin : pins.sck.pin>;
    using NssPin = Pin<pins.nss.valid() ? pins.nss.port : pins.sck.port,
                       pins.nss.valid() ? pins.nss.pin : pins.sck.pin>;

public:
    SpiHost() = delete;

    using Resource = S;
    static constexpr SpiPins pin_pads = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// Can this host run a request on the engines? The contract's name for
    /// has_engines (docs/design/spi-bus.md): false refuses every request
    /// naming SpiEngine::dma, so a program that posts one asserts it -
    /// `static_assert(Bus::has_dma)`.
    static constexpr bool has_dma = has_engines;

    /// The frames kept in flight by the receiving loops - the TXFIFO's
    /// capacity under the chapter's own discipline (the class comment):
    /// three byte frames, two half-word ones.
    static constexpr uint8_t ahead_bytes = 3;
    static constexpr uint8_t ahead_halfwords = 2;
    /// The byte phase from which the polled loop PACKS two frames an
    /// access (35.5.9): a packed phase pays two accesses to CR2 for the
    /// threshold it moves and back, about what two pairs save in
    /// accesses to DR and loop turns, so a shorter phase - a DCS
    /// command and its parameters - runs frame by frame (measured: a
    /// two-byte phase packed cost 35 cycles more than unpacked).
    static constexpr uint8_t packed_min_frames = 6;

    /// Whether the polled transaction runs from SRAM (the class comment).
    static constexpr bool placed_in_ram = std::same_as<Placement, InRam>;

    struct Request {
        PinRef cs;   ///< asserted low around the transaction
        PinRef dc;   ///< display D/C line; null = no such pin
        /// Phase 1, sent with DC low; LENT until the reply lands.
        Borrowed<const uint8_t, Lease::reply> cmd;
        /// Phase 2 out, null = 0xFF dummies; LENT until the reply lands.
        Borrowed<const uint8_t, Lease::reply> tx;
        /// Phase 2 in, null = discard; LENT until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        ReplyTo<SpiDone> reply;
        uint16_t len = 0;      ///< phase 2 length, in FRAMES
        uint8_t cmd_len = 0;   ///< phase 1 length, in FRAMES (see the class comment)
        /// Microseconds between the CS assertion and the first clock -
        /// what a device's datasheet calls CS setup. Spent spinning in
        /// start(), main context; 0 = none.
        uint8_t cs_setup_us = 0;

        /// Per-transaction bus configuration. On a SHARED bus every
        /// device names its own speed, mode and frame size in the
        /// request and the engine reprograms the peripheral at each
        /// start() - which costs a disable/enable pair only when
        /// something CHANGED, and nothing per frame.
        SpiClock clock = SpiClock::div16;
        SpiMode mode = SpiMode::mode0;
        /// 4..16 bits. Eight is the default, so an 8-bit request looks
        /// like the shared Request it is.
        SpiDataSize bits = SpiDataSize::bits8;

        /// The engine to run it on, the client's call (SpiEngine,
        /// util/spi_bus.hpp), at any length: polled, inside start(), this
        /// dispatch blocked for the whole transfer (bounded) with global
        /// interrupts enabled; dma, the DMA engines, refused (spi_rejected)
        /// on a host with none (has_dma) and where they cannot carry it (the
        /// class comment).
        SpiEngine engine = SpiEngine::polled;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 40u, "the Request is forty bytes with no padding");

    // ---- lifecycle ----------------------------------------------------------

    /// What the bus is, beyond the clock it runs from: the SCK ceiling and
    /// the slew classes of the two pads this end drives - MISO and the
    /// select are inputs here, and an input has no output speed. A class
    /// is the pad's output stage, OSPEEDR (RM0444 7.5.3: very low, low,
    /// high and very high, brio's `low`, `medium`, `high` and `very_high`),
    /// a property of the WIRE, written once by init() and never per
    /// transaction. `medium` is the default on both: OSPEEDR = 01, which
    /// the data sheets rate at 2.7..3.6 V to 10 MHz at 50 pF and 15 MHz at
    /// 10 pF, its edges within 30 ns at 50 pF (DS13560 table 58, DS12232
    /// table 53), and on an FT_c pad, which obeys OSPEEDR's low bit alone,
    /// that pad's fast class (RM0444 7.5.3's note, DS13560 table 59's
    /// note 1). The SPI's timing table is characterized at OSPEEDR = 11
    /// and 30 pF (DS13560 table 76, DS12232 table 72), so a program that
    /// needs that table's figures - a rate above the medium class's reach
    /// - names `very_high` for a bus that can carry it. The default is the lower class because
    /// a development bus is wires, and on wires a fast edge is seen twice
    /// at a far client or couples into the clock beside it: on 11 cm of
    /// breadboard wire the far client is double-clocked in modes 1 and 2
    /// at `very_high` and `high`, and not at `medium` (docs/stm32g0/spi.md,
    /// "The pads"). Nothing checks a rate against the class: the program
    /// names the class its wire can carry. No erratum of ES0548 names a
    /// pad.
    struct Config {
        uint32_t max_sck_hz = 0;   ///< the ceiling; 0 = none
        PinSpeed sck_speed = PinSpeed::medium;
        PinSpeed mosi_speed = PinSpeed::medium;
    };

    /// Bring the instance up as a host: bus clock, reset, configuration,
    /// the engines' binding, pads. A host with engines takes the instance's
    /// NVIC line for error_isr() (SpiLine: SPI2 and SPI3 share one line where
    /// the part has a SPI3, and the line is on while any task holds it) and
    /// raises the block's error interrupt for each block on the engines; an
    /// engineless host touches neither the line nor the block's interrupts.
    ///
    /// Call AFTER the main clock is set up and before interrupts are
    /// enabled globally; `clock` is the app's brio::Clock tag, so the
    /// baud arithmetic comes from its pclk_hz and never from a second
    /// statement of the rate.
    ///
    /// `cfg.max_sck_hz` is an optional CEILING for the whole bus: with it
    /// set the engine slows any request that would exceed it and
    /// re-resolves the limit after a clock change, which is what makes
    /// commit() meaningful. 0 = no ceiling. SCK and MOSI go out at the
    /// classes `cfg` names, whatever a verb set before.
    ///
    /// Returns false when the ceiling cannot be produced at this clock,
    /// or when the boot configuration is refused.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(clock_follows<Clock, SpiHost>(),
                      "this SpiHost is initialized with a DynamicClock that does not "
                      "list it among its Users: its SCK ceiling would go stale on a clock change");
        wait_ = &delay_bound<Clock>;   // the select's setup, on this clock's own record

        const uint32_t max_sck_hz = cfg.max_sck_hz;
        ceiling_hz_ = max_sck_hz;
        sck_speed_ = cfg.sck_speed;
        mosi_speed_ = cfg.mosi_speed;
        // PCLK is what BR divides (35.9.1), and in this stratum PPRE is
        // pinned at 1 by every Clock task, so PCLK == HCLK == SYSCLK and
        // clock_hz() - which folds for a static clock and asks a dynamic
        // one - is the whole answer. stm32g0/clock.hpp states the
        // pinning; a family that ever unpinned it would have to hand the
        // bus prescaler in here.
        commit(clock_hz(clock));
        if (max_sck_hz != 0 && !ceiling_) {
            return false;   // not even PCLK/256 honours it
        }

        S::bus_clock(true);
        S::reset();

        applied_ = boot_config();
        applied_key_ = setting_key(applied_.mode, applied_.clock, applied_.bits);
        frame_polls_ = frame_cycles(applied_.clock, applied_.bits);
        if (!S::configure(applied_)) {
            return false;
        }
        status_ = spi_ok;
        dma_active_ = false;
        if constexpr (has_engines) {
            reset_owed_ = false;   // the reset above covers it
            arm_engines();
            // The line error_isr() is bound on: nothing of the block's is
            // enabled under it until a block's ERRIE (launch_dma()). The
            // program binds the instance's vector beside the channels'.
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
                vector_need{};   // util/vector_need.hpp
            SpiLine<S::irq()>::take(line_held_);   // shared with SPI3 or SPI2 where the part has both
        }

        // The pads go to the peripheral only now, with the registers
        // already holding the idle polarity: handing GPIO the pins first
        // would park an undriven pad on the bus, and a client watching
        // SCK cannot tell a glitch from a clock edge. SPE is raised LAST
        // for the same reason - with hardware NSS output it is the edge
        // that asserts NSS (35.5.5).
        apply_sck_pad();
        apply_mosi_pad();
        if constexpr (pins.miso.valid()) {
            MisoPin::function(pins.miso.function);
        }
        // THE NSS PAD IS NOT CLAIMED. The boot configuration is
        // SpiNss::software, and 35.5.5 says of it in as many words that
        // "the external NSS pin is free for other application uses" -
        // which is exactly what this engine's chip select is: an
        // ordinary GPIO the device client owns and the Request carries.
        // The pad still travels in SpiPins so that a program which DOES
        // want the hardware arrangements (SSOE, NSSP - resource verbs)
        // states it in one place, and so that a bench can measure them.
        S::enable();
        S::flush_rx();
        return true;
    }
    /// The shared SpiHost surface: a ceiling alone, both pads at the
    /// Config's default class, `medium`.
    template <typename Clock>
    static bool init(Clock clock, uint32_t max_sck_hz = 0) {
        return init(clock, Config{.max_sck_hz = max_sck_hz});
    }

    /// PCLK changed (a DynamicClock's commit).
    ///
    /// A Request's `clock` is a DIVISION of PCLK and scales with it by
    /// itself, so what is recomputed here is the CEILING (the select's
    /// setup reads the clock when it runs: init() bound it). The bus must
    /// be idle: a rate change under a
    /// frame in flight breaks it (the class comment's paragraph on what
    /// a clock switch does to a transfer in flight).
    /// The ClockUser trio (util/clock.hpp): serves() is true for every
    /// rate (a speed the new rate cannot make is refused per request
    /// afterwards); prepare() answers busy while a transfer is in flight
    /// on an engine and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; commit() is the body
    /// below, after the switch, and fail_over() the forced commit after a
    /// crystal's failure, which ends a transfer it finds.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return dma_active_ ? ClockReady::busy : ClockReady::ready; }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed
    /// its requester the answer clock_lost_status, told once by
    /// clock_lost(); then commit(), which now finds the bus idle. Main
    /// context; recover()'s own bounded waits.
    static bool fail_over(uint32_t hz) {
        bool cut = false;
        {
            // The decision under the mask, the work after it: a completion
            // that lands once the engine's state reads idle is no completion
            // (the vector tests that state before it ends a transfer), so
            // the transfer gets one answer, clock_lost_status, never two.
            InterruptGuard guard;
            cut = dma_active_;
            if (cut) {
                dma_active_ = false;
            }
        }
        if (cut) {
            (void)recover();
            clock_lost_ = true;
        }
        commit(hz);
        return true;
    }
    /// True once after fail_over() ended a transfer: the program then posts
    /// TransferDone{clock_lost_status} to the bus object that waits for it.
    static bool clock_lost() {
        const bool lost = clock_lost_;
        clock_lost_ = false;
        return lost;
    }
    static inline bool clock_lost_ = false;
    static void commit(uint32_t hz) {
        pclk_hz_ = hz;
        ceiling_ = ceiling_hz_ ? spi_rate_for(hz, ceiling_hz_) : std::optional<SpiClock>{};
    }

    /// The BR code that produces at most `hz` of SCK at the PCLK last
    /// seen - the chooser a device's datasheet limit is spoken to.
    /// Nullopt when even PCLK/256 is faster than that.
    static std::optional<SpiClock> clock_for(uint32_t hz) {
        return spi_rate_for(pclk_hz_, hz);
    }
    /// What a request at this code really runs at, ceiling included.
    static uint32_t sck_hz(SpiClock c) { return spi_sck_hz(pclk_hz_, clamp(c)); }
    static uint32_t max_sck_hz() { return ceiling_hz_; }
    static std::optional<SpiClock> ceiling_clock() { return ceiling_; }
    static uint32_t reference_hz() { return pclk_hz_; }

    /// Put the peripheral at this mode, rate and frame size NOW,
    /// moving no data.
    ///
    /// FOR CALLERS THAT FRAME THE SELECT WINDOW THEMSELVES (Request.cs
    /// null). start() applies a request's mode before it asserts the
    /// request's own cs, so an engine-owned select window always opens
    /// with SCK settled at the new idle level - but a caller driving CS
    /// by hand inverts that order, and a mode change is a CPOL FLIP ON
    /// THE WIRE: flipped inside an open select window it is one extra
    /// edge, and a selected client counts it into the frame (measured as
    /// an exact one-bit slip, both directions).
    /// Prime FIRST, then assert the select. A reset a transfer error left
    /// owed is paid here too, for the same reason.
    static void prime(SpiMode m, SpiClock c, SpiDataSize bits = SpiDataSize::bits8) {
        pay_owed_reset();
        apply(m, clamp(c), bits);
    }

    /// The bus's bit order (CR1.LSBFIRST).
    ///
    /// NOT a per-request field, and the asymmetry is deliberate: mode,
    /// rate and frame size differ from DEVICE to device on a shared bus,
    /// while the bit order is a property of the WIRE - a bus with an
    /// MSB-first device and an LSB-first one on it is a bus whose two
    /// clients disagree about what a byte is, and no engine can arbitrate
    /// that. So it is a bus-level verb, applied once, and the Request
    /// stays the shape docs/design/spi-bus.md gives it.
    ///
    /// Returns false when the configuration was refused (it never is,
    /// with a valid cached state) - the bus must be IDLE.
    static bool bit_order(bool lsb_first) {
        if (applied_.lsb_first == lsb_first) {
            return true;
        }
        applied_.lsb_first = lsb_first;
        (void)S::disable();
        const bool ok = S::configure(applied_);
        S::enable();
        return ok;
    }
    static bool lsb_first() { return applied_.lsb_first; }

    /// The SCK pad's slew class, Config::sck_speed from init(); the verb
    /// moves it between transactions for a program that weighs the
    /// wire's effect (the bus must be idle), and moves a select handed to
    /// the peripheral by claim_nss_pad() with it - the class is the clock
    /// wire's, and the select runs on that wire. The next init() writes
    /// the Config's class again.
    static void sck_speed(PinSpeed sp) {
        sck_speed_ = sp;
        apply_sck_pad();
        if constexpr (pins.nss.valid()) {
            if (nss_claimed_) {
                NssPin::function(pins.nss.function, {.speed = sck_speed_});
            }
        }
    }
    static PinSpeed sck_speed() { return sck_speed_; }
    /// The MOSI pad's slew class, Config::mosi_speed from init(), moved
    /// the same way.
    static void mosi_speed(PinSpeed sp) {
        mosi_speed_ = sp;
        apply_mosi_pad();
    }
    static PinSpeed mosi_speed() { return mosi_speed_; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a transaction (called by SpiBus from main context). The request
    /// runs on the engine it names and on no other. True when it ended inside
    /// the call: a polled request, the empty one, a refused one (spi_rejected,
    /// nothing on the wire and neither the select nor the D/C moved: this
    /// host's own block still on the engines, a host with no engines, what
    /// the engines cannot carry, the class comment's list, or a select setup
    /// the bound wait would not serve - and, the select then released, one
    /// whose setup wait was refused after the select fell) and one whose
    /// command loop stalled.
    /// False when the engines have it and dma_isr() will end it, a TransferDone
    /// following. Exactly util/bus_master.hpp's engine contract. True is
    /// "ended", not "succeeded": status() is the answer, and on spi_stalled the
    /// select is released and the block already reset. A reset a transfer error
    /// left owed is paid here, first.
    ///
    /// A request that completes here is READ THROUGH THE REFERENCE; one that
    /// goes to the engines leaves its two pads behind (the class comment).
    static SpiStart start(const Request& r) {
        // THE ONE BUSY CHECK (docs/design/spi-bus.md, "One busy check, before
        // anything moves"): this host's own transfer still on the engines refuses
        // the request, whichever engine it names, before the block, the select or
        // the D/C moves - one load and a branch, on a host with engines. The
        // refusal is the returned value alone: status() is the word the running
        // transfer's interrupt writes, and a refusal stored there could be
        // overwritten before the caller read it (util/spi_bus.hpp's SpiStart).
        if constexpr (has_engines) {
            if (dma_active_) [[unlikely]] {
                return SpiStart{true, spi_rejected};
            }
        }
        // An ended request left nothing on the engines, so no interrupt writes
        // the status word read here; one that went to the engines carries a
        // status SpiStart says is not meaningful (util/spi_bus.hpp), read
        // without a branch.
        const bool ended = start_body(r);
        return SpiStart{ended, status()};
    }

    /// start()'s body after the busy check: everything a request that no
    /// transfer of this host's own is in flight meets. Called by start() alone.
    [[gnu::always_inline]] static bool start_body(const Request& r) {
        // THE ONE BUSY CHECK is start()'s, ahead of this body (it stores nothing:
        // util/spi_bus.hpp's SpiStart).
        pay_owed_reset();
        if constexpr (!has_dma) {
            if (r.engine == SpiEngine::dma) {
                // This host has no engines: refused before the block, the
                // select or the D/C is touched, so nothing reaches the wire.
                status_ = spi_rejected;
                return true;
            }
        }
        status_ = spi_ok;
        if (r.cmd_len == 0u && r.len == 0u) {
            return true;   // nothing to move: complete on the spot
        }
        // A setup the bound wait would refuse refuses the request, before the
        // select moves (the class comment's paragraph on the chip-select delay).
        if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, false)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        if constexpr (has_dma) {
            if (r.engine == SpiEngine::dma) {
                return start_engines(r);   // false: dma_isr() is the completion edge
            }
        }

        // Polled. The block's own interrupts are never armed, so nothing is
        // silenced here; what blocks is this dispatch, and global interrupts
        // stay enabled under it.
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        const bool ok = polled_transaction(r);
        r.cs.set();   // release: transaction done, and before any reset, which can move SCK
        if (!ok) {
            stalled();
        }
        return true;
    }

    /// The DMA channels' interrupt body - call from whichever
    /// vector each channel reports on (three vectors serve twelve
    /// channels here, so the same call is safe on a shared line: each
    /// engine's service() answers for its own channel and returns 0
    /// otherwise), and from nowhere else. The receive channel's completion
    /// ends the transaction: D/C and the select raised. Compiles away on an
    /// engineless host.
    ///
    /// A TRANSFER ERROR ON EITHER CHANNEL ENDS THE TRANSACTION with
    /// spi_dma_fault: a stopped transmit block starves the receive side
    /// for ever, and an error on the receive side means the count can no
    /// longer be trusted. Both channels are put away, CS is raised, the
    /// block's reset is left to the next start() (the class comment), and
    /// the fault is REPORTED rather than retried - retry policy is the
    /// bus AO's, not the engine's.
    ///
    /// Returns true when the transaction just completed: the edge the
    /// program's glue posts TransferDone{status()} on.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            if ((tx & TxEngine::flag_error) != 0u && dma_active_) {
                (void)TxEngine::abandon();
                finish_dma(spi_dma_fault);
                return true;
            }
            if ((tx & TxEngine::flag_complete) != 0u) {
                (void)TxEngine::complete();
                // The transmit side never completes a block.
            }
            const uint8_t rx = RxEngine::service();
            if (rx != 0u && dma_active_) {
                if ((rx & RxEngine::flag_error) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((rx & RxEngine::flag_complete) != 0u) {
                    finish_dma(spi_ok);
                    return true;
                }
            }
        }
        return false;
    }

    /// THE INSTANCE'S OWN VECTOR'S BODY, a host with engines - call it from
    /// that vector (SPI1_IRQHandler, or the reserve's
    /// BRIO_STM32G0_SPI2_HANDLER for SPI2 and SPI3), the program's binding,
    /// and from nowhere else. A receive channel not served while the
    /// TXFIFO's four frames and the one in the shifter cross - by two
    /// channels of its level on lower numbers of its controller, such as
    /// copies armed above the rule's low, or by the arbitration's latency -
    /// finds the 32-bit RXFIFO full: OVR (35.5.11), the frame discarded and
    /// every frame after it lost, and the block's count can then never
    /// reach zero, so its completion never comes. So a block on the engines
    /// raises ERRIE for its whole tenure, init() takes the instance's line
    /// (SpiLine), and this body ends such a block with spi_dma_fault: ERRIE down, the
    /// channels put away, the select released and the reset owed to the next
    /// start(), as a transfer error leaves it. A mode fault ends the block the
    /// same way: MODF takes SPE and MSTR away and no frame comes for the
    /// receive count. A CRCERR a program left standing from its own use of the
    /// resource is cleared (the host's blocks run with CRCEN off) and ERRIE
    /// kept; an entry with no block on the engines drops ERRIE, there being
    /// nothing to guard. Masks nothing; one load of SR and at most one store.
    /// True when the transaction just ended: the edge the glue posts
    /// TransferDone{status()} on. Compiles away on an engineless host.
    [[gnu::always_inline]] static bool error_isr() {
        if constexpr (has_engines) {
            const uint32_t sr = S::regs().SR;
            if (dma_active_) {
                if ((sr & (SPI_SR_OVR | SPI_SR_MODF)) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((sr & SPI_SR_CRCERR) != 0u) {
                    S::clear_crc_error();
                }
            } else {
                block_errors(false);   // no block on the engines: nothing to guard
            }
        }
        return false;
    }

    /// ERRIE raised or dropped around a block on the engines, with no mask:
    /// launch_dma() raises it from the program's side after marking the block
    /// in flight, and the vector drops it - finishing the block, or finding
    /// none in flight. The two never write CR2 at once: the vector writes it
    /// only with no block in flight or to end one, and launch_dma() only once
    /// dma_active_ (volatile, stored first) says a block is, so the vector's
    /// no-block drop cannot land inside launch_dma()'s read-modify-write. One
    /// load and one store each, no masked cycle (Spi<n>::error_interrupt()'s
    /// guarded form is for a program sharing CR2 with its own handler).
    static void block_errors(bool on) {
        auto& r = S::regs();
        r.CR2 = on ? (r.CR2 | SPI_CR2_ERRIE) : (r.CR2 & ~SPI_CR2_ERRIE);
    }

    /// The engine's status, for the TransferDone payload: read in the
    /// vector right after dma_isr() or error_isr() answered true, or after a
    /// start() that answered true.
    static uint8_t status() { return status_; }

    /// Put the ENGINE back where start() is legal: engines put
    /// away and re-claimed, the peripheral reset, reconfigured to the applied
    /// state and re-enabled, the select window closed. Clocks, pads and the
    /// ceiling arithmetic are untouched. Waits for nothing.
    ///
    /// The verb a timed SpiBus calls on a transaction that never answered
    /// (util/bus_master.hpp) - here that means a DMA completion that never
    /// came: a lost interrupt, a channel that stopped. The in-flight
    /// request's CS is deasserted FIRST: its device sees the transaction
    /// end, however garbled, rather than a select held for ever. A program
    /// may call it with the bus idle, and owes it after nothing: a stall and
    /// a transfer error need no call (the class comment).
    ///
    /// Returns false when the block did not come back, its enable reading
    /// clear after the reset: a closed clock gate, which the pulse cannot open.
    static bool recover() {
        // The request on the engines dropped before its channels stop: a
        // completion that raced the stop then finds none and ends nothing.
        dma_active_ = false;
        tenure_cs_.set();
        tenure_dc_.set();   // the end of a request, however it ended: both high
        if constexpr (has_engines) {
            (void)TxEngine::abandon();   // a block in flight is counted
            arm_engines();
            reset_owed_ = false;   // paid below
        }
        return reset_block();
    }

    /// Give the instance back: the engines stopped, the peripheral
    /// disabled by its procedure, its bus clock off, SCK, MOSI and MISO
    /// returned to analog - no reset pulse. For an idle bus, from setup or
    /// the arbiter's dispatch; the next use is a fresh init(), which starts
    /// from the reset line (docs/design/dma.md, the release contract): a
    /// request this block raised and left standing - TXE behind TXDMAEN,
    /// which a DMA enable still set raises again the moment the clock
    /// returns - is withdrawn there, before a channel is armed. The disable
    /// procedure's bounded wait is spent and its answer dropped: that reset
    /// puts the block right either way. A request still on the engines is
    /// dropped before the channels stop - no completion is reported for it,
    /// and its select and D/C go high.
    static void release() {
        if constexpr (has_engines) {
            if (dma_active_) {
                // Dropped first: a completion that raced the stop finds no
                // request on the engines and ends nothing.
                dma_active_ = false;
                tenure_cs_.set();
                tenure_dc_.set();
            }
            reset_owed_ = false;   // init()'s reset covers it
            SpiLine<S::irq()>::give(line_held_);   // off only when no other task holds it
            TxEngine::stop();
            RxEngine::stop();
        }
        (void)S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        if constexpr (pins.miso.valid()) {
            MisoPin::release();
        }
        // The NSS pad was never claimed (see init()), so it is not
        // released either: it belongs to whoever configured it.
    }

    /// Hand the NSS pad to the peripheral - the ONE thing this task does
    /// with it, and only for a program that has deliberately moved the
    /// resource to one of the hardware arrangements (SSOE, NSSP, or the
    /// multi-master input whose low level raises MODF). The task's own
    /// transactions never use it. Driven, the select goes out at SCK's
    /// class (Config::sck_speed, and a later sck_speed() moves it too):
    /// its edges are timed in SCK periods (NSSP's pulse is one clock
    /// period, RM0444 35.5.12) and it runs beside SCK on the same wires,
    /// so the class that wire carries for the clock carries it. An FT_c
    /// pad (PD0, SPI2_NSS on the G0B1) obeys OSPEEDR's low bit alone
    /// (RM0444 7.5.3's note, DS13560 table 59's note 1): the default,
    /// `medium`, gives it its fast class, 10 MHz at 50 pF.
    static void claim_nss_pad(bool on) {
        if constexpr (pins.nss.valid()) {
            nss_claimed_ = on;
            if (on) {
                NssPin::function(pins.nss.function, {.speed = sck_speed_});
            } else {
                NssPin::release();
            }
        } else {
            (void)on;
        }
    }

private:
    // DR takes a byte or a half-word (35.9.4) and nothing wider: a word
    // access would move two frames. Checked at THEIR spelling rather than
    // at a beat refused three screens down.
    static_assert([] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) <= 2u &&
                   sizeof(typename RxEngine::element) <= 2u;
        } else {
            return true;
        }
    }(), "brio SpiHost: the DMA engines must carry uint8_t or uint16_t elements - "
         "the data register is a byte or a half-word wide, the frame's own width");

    // ---- the data register, one access per frame ----------------------------

    template <bool wide>
    [[gnu::always_inline]] static void put(uint16_t v) {
        if constexpr (wide) {
            S::data_halfword(v);
        } else {
            S::data_byte(static_cast<uint8_t>(v));
        }
    }
    template <bool wide>
    [[gnu::always_inline]] static uint16_t take() {
        if constexpr (wide) {
            return S::data_halfword();
        } else {
            return S::data_byte();
        }
    }
    /// A frame out of the caller's byte buffer: one byte, or two bytes
    /// low-first for a half-word frame (the class comment) - two byte
    /// loads, because the buffer owes no alignment.
    template <bool wide>
    [[gnu::always_inline]] static uint16_t load_frame(const uint8_t* p) {
        if constexpr (wide) {
            return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        } else {
            return p[0];
        }
    }
    template <bool wide>
    [[gnu::always_inline]] static void store_frame(uint8_t* p, uint16_t v) {
        if constexpr (wide) {
            p[0] = static_cast<uint8_t>(v);
            p[1] = static_cast<uint8_t>(v >> 8);
        } else {
            p[0] = static_cast<uint8_t>(v);
        }
    }
    template <bool wide>
    static constexpr uint16_t stride = wide ? 2u : 1u;
    template <bool wide>
    static constexpr uint16_t ahead = wide ? ahead_halfwords : ahead_bytes;
    template <bool wide>
    static constexpr uint16_t dummy = wide ? 0xFFFFu : 0xFFu;

    // ---- the polled loop -----------------------------------------------------

    /**
     * One phase FRAME BY FRAME, polled: `count` frames out of `tx`
     * (all-ones when the shape has no tx) and into `rx` (discarded when
     * the shape has no rx), AHEAD of them in flight. The shape is the
     * template, so the loop body tests one flag per frame and nothing
     * else; `budget` is the transaction's one bounded wait, spent only on
     * a poll that found nothing. False when it ran out. Every half-word
     * phase runs here, and a byte phase shorter than packed_min_frames.
     */
    template <bool wide, bool has_tx, bool has_rx>
    [[gnu::always_inline]] static bool loop_frames(const uint8_t* tx, uint8_t* rx, uint16_t count,
                                            uint32_t& budget) {
        uint16_t sent = 0;
        uint16_t recv = 0;
        const uint16_t first = count < ahead<wide> ? count : ahead<wide>;
        while (sent < first) {
            if constexpr (has_tx) {
                put<wide>(load_frame<wide>(tx));
                tx += stride<wide>;
            } else {
                put<wide>(dummy<wide>);
            }
            ++sent;
        }
        uint32_t left = budget;
        while (recv < count) {
            if ((S::regs().SR & SPI_SR_RXNE) != 0u) {
                const uint16_t in = take<wide>();
                if constexpr (has_rx) {
                    store_frame<wide>(rx, in);
                    rx += stride<wide>;
                } else {
                    (void)in;
                }
                ++recv;
                if (sent < count) {
                    if constexpr (has_tx) {
                        put<wide>(load_frame<wide>(tx));
                        tx += stride<wide>;
                    } else {
                        put<wide>(dummy<wide>);
                    }
                    ++sent;
                }
            } else if (--left == 0u) {
                budget = 0;
                return false;
            }
        }
        budget = left;
        return true;
    }

    /// A pair of byte frames into the TXFIFO by ONE half-word access -
    /// 35.5.9's data packing, the low byte first on the wire - or the
    /// last single one by a byte access. `sent` and `tx` advance by what
    /// went.
    template <bool has_tx>
    [[gnu::always_inline]] static void put_packed(const uint8_t*& tx, uint16_t& sent,
                                                  uint16_t count) {
        if (static_cast<uint16_t>(count - sent) >= 2u) {
            if constexpr (has_tx) {
                S::data_halfword(static_cast<uint16_t>(tx[0] | (static_cast<uint16_t>(tx[1]) << 8)));
                tx += 2u;
            } else {
                S::data_halfword(0xFFFFu);
            }
            sent = static_cast<uint16_t>(sent + 2u);
        } else {
            if constexpr (has_tx) {
                S::data_byte(tx[0]);
                tx += 1u;
            } else {
                S::data_byte(0xFFu);
            }
            ++sent;
        }
    }

    /**
     * One phase of BYTE frames (4 to 8 bits), polled and PACKED: two
     * frames per access to DR each way (35.5.9, "Data packing" - a 16-bit
     * access carries the pair, the low byte first on the wire, and the
     * receiver reads the pair back as one half-word once RXNE is raised
     * at a half of the FIFO), two pairs in flight, the last odd frame
     * alone by a byte access with the threshold moved back to a quarter
     * for it (35.5.9's own note on the odd sequence). Half the accesses
     * and half the loop turns of a frame-by-frame loop, which is what
     * puts the byte frames on the wire's time at PCLK/4. The threshold
     * is left as the configuration states it, a quarter, on the way out.
     */
    template <bool has_tx, bool has_rx>
    [[gnu::always_inline]] static bool loop_packed(const uint8_t* tx, uint8_t* rx, uint16_t count,
                                                   uint32_t& budget) {
        uint16_t sent = 0;
        uint16_t recv = 0;
        const bool pairs = count >= 2u;
        if (pairs) {
            S::rx_threshold(SpiRxThreshold::half);
        }
        // Two pairs in flight at most: four frames, the RXFIFO's whole
        // capacity, so none is ever lost to an overrun - and the TXFIFO
        // takes two half-words when it holds two bytes or fewer (35.5.9).
        put_packed<has_tx>(tx, sent, count);
        if (sent < count) {
            put_packed<has_tx>(tx, sent, count);
        }
        uint32_t left = budget;
        while (recv < count) {
            if (static_cast<uint16_t>(count - recv) >= 2u) {
                if ((S::regs().SR & SPI_SR_RXNE) != 0u) {
                    const uint16_t in = S::data_halfword();
                    if constexpr (has_rx) {
                        rx[0] = static_cast<uint8_t>(in);
                        rx[1] = static_cast<uint8_t>(in >> 8);
                        rx += 2u;
                    } else {
                        (void)in;
                    }
                    recv = static_cast<uint16_t>(recv + 2u);
                    if (sent < count) {
                        put_packed<has_tx>(tx, sent, count);
                    }
                } else if (--left == 0u) {
                    break;
                }
            } else {
                // The last odd frame, alone: everything is written, at
                // most this one frame is in flight, RXNE at a quarter.
                S::rx_threshold(SpiRxThreshold::quarter);
                while ((S::regs().SR & SPI_SR_RXNE) == 0u) {
                    if (--left == 0u) {
                        break;
                    }
                }
                if (left == 0u) {
                    break;
                }
                const uint8_t in = S::data_byte();
                if constexpr (has_rx) {
                    rx[0] = in;
                }
                ++recv;
            }
        }
        if (pairs && (count & 1u) == 0u) {
            S::rx_threshold(SpiRxThreshold::quarter);
        }
        budget = left;
        return left != 0u;
    }

    /**
     * A TRANSMIT-ONLY phase (rx null: a display's pixel run, and every
     * command phase), paced on TXE and reading no answer: a frame - a
     * PAIR of byte frames by one half-word access, the last odd one by
     * a byte access - goes into the TXFIFO whenever TXE says it holds a
     * half or less (35.5.10: a 16-bit write then lands within the FIFO),
     * so the clock never waits for the loop at any rate, and the depth
     * in flight is the FIFO's own. The echoes pile up in the RXFIFO
     * unread and the fifth raises OVR, which is the chapter's own
     * transmit-only arrangement (35.5.11: the newer frame is discarded,
     * nothing else happens); the TAIL is 35.5.9's end-of-transmission
     * check - FTLVL = 00, then BSY = 0, the moment the last bit is on
     * the wire and the D/C or the select may move - followed by OVR's
     * clear sequence and the RXFIFO drained (a read of DR, then SR, and
     * on until FRLVL = 00), so the next phase reads nothing stale.
     */
    template <bool wide, bool has_tx>
    [[gnu::always_inline]] static bool loop_tx(const uint8_t* tx, uint16_t count,
                                               uint32_t& budget) {
        uint16_t sent = 0;
        uint32_t left = budget;
        while (sent < count) {
            if ((S::regs().SR & SPI_SR_TXE) != 0u) {
                if constexpr (wide) {
                    if constexpr (has_tx) {
                        put<true>(load_frame<true>(tx));
                        tx += 2u;
                    } else {
                        put<true>(0xFFFFu);
                    }
                    ++sent;
                } else {
                    put_packed<has_tx>(tx, sent, count);
                }
            } else if (--left == 0u) {
                break;
            }
        }
        while (left != 0u && (S::regs().SR & SPI_SR_FTLVL) != 0u) {
            --left;
        }
        while (left != 0u && (S::regs().SR & SPI_SR_BSY) != 0u) {
            --left;
        }
        // The echoes: at most the RXFIFO's four bytes stand, whatever
        // the count; the first read followed by the SR read is OVR's
        // clear sequence, the rest empties the FIFO.
        uint8_t spill = 4;
        do {
            (void)take<wide>();
        } while ((S::regs().SR & SPI_SR_FRLVL) != 0u && --spill != 0u);
        budget = left;
        return left != 0u;
    }

    /// One byte phase in whichever shape it has: packed from
    /// packed_min_frames, frame by frame below it.
    template <bool has_tx, bool has_rx>
    [[gnu::always_inline]] static bool loop_bytes(const uint8_t* tx, uint8_t* rx, uint16_t count,
                                                  uint32_t& budget) {
        if (count >= packed_min_frames) {
            return loop_packed<has_tx, has_rx>(tx, rx, count, budget);
        }
        return loop_frames<false, has_tx, has_rx>(tx, rx, count, budget);
    }
    /// The polled transaction's two phases, the width decided once: the
    /// command (transmit-only), the D/C flip, the data in whichever of
    /// its shapes the request has - transmit-only when nothing is read
    /// back, else the receive shape with its answers paced by count.
    template <bool wide>
    [[gnu::always_inline]] static bool run_polled(const Request& r) {
        // The budget: the request's wire time and two frames more, in polls
        // (budget_for(): derived from the rate and the frame applied, never a
        // count chosen by hand). A poll takes at least a cycle - an empty one
        // measures 24 to 34 by where the image puts the flattened body, the
        // command phase's own function 11 (docs/stm32g0/spi.md, the stall's
        // wall) - so the wait never gives up before the wire could have ended.
        uint32_t budget = budget_for(static_cast<uint32_t>(r.cmd_len) + r.len);
        bool ok = true;
        if (r.cmd_len != 0u) {
            ok = loop_tx<wide, true>(r.cmd.get(), r.cmd_len, budget);
            r.dc.set();   // data phase (a no-op when len == 0)
        }
        if (ok && r.len != 0u) {
            const uint8_t* tx = r.tx.get();
            uint8_t* rx = r.rx.get();
            if (rx == nullptr) {
                ok = tx != nullptr ? loop_tx<wide, true>(tx, r.len, budget)
                                   : loop_tx<wide, false>(nullptr, r.len, budget);
            } else {
                if constexpr (wide) {
                    ok = tx != nullptr ? loop_frames<true, true, true>(tx, rx, r.len, budget)
                                       : loop_frames<true, false, true>(nullptr, rx, r.len, budget);
                } else {
                    ok = tx != nullptr ? loop_bytes<true, true>(tx, rx, r.len, budget)
                                       : loop_bytes<false, true>(nullptr, rx, r.len, budget);
                }
                ok = ok && wire_ended(budget);
            }
        }
        return ok;
    }

    /// THE LAST FRAME'S RXNE IS NOT THE WIRE'S END. A receive shape ends on its
    /// last RXNE, which in the CPHA = 0 modes comes half a bit before the frame's
    /// last edge (measured, docs/stm32g0/spi.md), and nothing of the block marks
    /// that edge for a full-duplex master; the SCK pad's own input does - in its
    /// alternate function the pad is sampled into IDR every AHB clock (RM0444
    /// 7.3.12) - so the tail waits for the pad to come back to the mode's idle
    /// level, on the transaction's budget, once a request. The transmit-only
    /// shape's tail needs nothing more: FTLVL and then BSY already put it after
    /// the edge (measured too, at /256, where an early end would show).
    [[gnu::always_inline]] static bool wire_ended(uint32_t& budget) {
        const uint32_t idle = spi_cpol(applied_.mode) ? SckPin::mask : 0u;
        const volatile uint32_t& idr = SckPin::port().IDR;
        uint32_t left = budget;
        while ((idr & SckPin::mask) != idle) {
            if (--left == 0u) {
                budget = 0;
                return false;
            }
        }
        budget = left;
        return true;
    }

    /// The polled transaction, ONE function of the host's placement (the
    /// class comment) called once a request, both widths and every shape
    /// in it: under InRam the instance in SRAM, under InFlash a function
    /// of its own in the flash, flattened the same way. OUT OF LINE UNDER
    /// BOTH: inline in start() the flattened loops share start()'s
    /// registers and spill them - measured in a scratch build, the receive
    /// loop took 9576 cycles at PCLK/2 there against the 6470 of a function
    /// of its own (256 frames, the wire 4096), the call costing a request
    /// nothing that matters beside it.
    [[gnu::always_inline]] static bool polled_transaction(const Request& r) {
        if constexpr (placed_in_ram) {
            return Hot<InRam>::run([&r] { return polled_body(r); });
        } else {
            return polled_in_flash(r);
        }
    }
    [[gnu::noinline]] static bool polled_in_flash(const Request& r) {
        return Hot<InFlash>::run([&r] { return polled_body(r); });
    }
    [[gnu::always_inline]] static bool polled_body(const Request& r) {
        return spi_frame_is_halfword(r.bits) ? run_polled<true>(r) : run_polled<false>(r);
    }

    // ---- the way back --------------------------------------------------------

    /// THE ONE RESET SEQUENCE (the class comment), cold and out of line: the
    /// RCC's pulse (SPIxRST, RM0444 5.4.14 and 5.4.15), what stood in the FIFOs
    /// and the shifter going with the registers' values, the applied
    /// configuration written back and the block enabled. The caller has
    /// released the select. In the flash under either placement: it runs after
    /// a failure, and the placement's SRAM instance is the polled transaction's
    /// alone. True when the block came back.
    [[gnu::noinline, gnu::cold]] static bool reset_block() {
        S::reset();
        const bool cfg = S::configure(applied_);
        S::enable();
        return cfg && S::enabled();
    }

    /// A polled wait ran out: the select is already released, so the block
    /// that does not clock is reset, and the transaction ends with spi_stalled.
    [[gnu::noinline, gnu::cold]] static void stalled() {
        status_ = spi_stalled;
        (void)reset_block();
    }

    /// The reset a transfer error left owed: two loads and a branch on a host
    /// with engines, nothing on a host without them.
    [[gnu::always_inline]] static void pay_owed_reset() {
        if constexpr (has_engines) {
            if (reset_owed_) [[unlikely]] {
                reset_owed_ = false;
                (void)reset_block();
            }
        }
    }

    // ---- the engines ---------------------------------------------------------

    /// The two engines bound to THIS instance's DR and its two DMAMUX
    /// lines - the transmit one for its errors alone (the class comment
    /// says why one interrupt proves both blocks).
    ///
    /// THE RECEIVE SIDE AT VERY_HIGH, THE TRANSMIT AT HIGH (DmaPriority's
    /// rule). The host clocks a frame out whenever the transmit channel
    /// fills the TXFIFO, and the RXFIFO holds 32 bits: a receive channel
    /// the transmit one outran would find it full - OVR, the frame
    /// discarded and every frame after it lost (35.5.11). A transmit
    /// channel that waits only stops the clock between two frames, which
    /// the host owns.
    static void arm_engines() {
        TxEngine::arm(S::data_address(), S::dma_tx_request(), DmaPriority::high,
                      DmaIrq::error_only);
        RxEngine::arm(S::data_address(), S::dma_rx_request(), DmaPriority::very_high);
    }

    /// Whether the engines can carry a block of frames of this size out of
    /// `out` and into `in` - the refusals a request's own fields decide, tested
    /// before anything moves: a byte frame always, a wide one when both engines
    /// take a half-word beat and both buffers are aligned for it (10.4.3's note;
    /// a null buffer is a held cell, aligned by declaration).
    [[gnu::always_inline]] static bool engines_carry(SpiDataSize bits, const uint8_t* out, const uint8_t* in) {
        if (!spi_frame_is_halfword(bits)) {
            return true;
        }
        if constexpr (sizeof(typename TxEngine::element) < 2u ||
                      sizeof(typename RxEngine::element) < 2u) {
            (void)out;
            (void)in;
            return false;
        } else {
            return dma_beat_aligned(out, 2u) && dma_beat_aligned(in, 2u);
        }
    }

    /// A request naming the engines - once a transaction, kept out of the
    /// polled path. Refused first, if they cannot carry it, nothing moved. The
    /// window opened; a command alone is the block; a command before data runs
    /// in the transmit-only loop, one fixed rule (the class comment), and the
    /// data phase is the block. False: dma_isr() ends it. True when the command
    /// loop stalled, the select and the D/C released and the block reset.
    /// The channels cannot refuse the block: start()'s busy check leaves none
    /// of this host's in flight, the refusals above cover the run and its
    /// alignment, and no other owner holds them (docs/design/dma.md, "The
    /// ownership rule").
    [[gnu::noinline]] static bool start_engines(const Request& r) {
        const bool alone = r.len == 0u;
        if (!engines_carry(r.bits, alone ? r.cmd.get() : r.tx.get(), alone ? nullptr : r.rx.get())) {
            status_ = spi_rejected;
            return true;
        }
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        tenure_cs_ = r.cs;
        tenure_dc_ = r.dc;
        const bool wide = spi_frame_is_halfword(r.bits);
        if (alone) {
            // The echoes discarded; the completion raises D/C.
            launch_dma(r.cmd.get(), nullptr, r.cmd_len, wide);
            return false;
        }
        if (r.cmd_len != 0u) {
            if (!command_polled(r)) {
                r.cs.set();   // before the reset, which can move SCK (the class comment)
                r.dc.set();   // the end of a request, however it ended: both high
                stalled();
                return true;
            }
            r.dc.set();
        }
        launch_dma(r.tx.get(), r.rx.get(), r.len, wide);
        return false;
    }

    /// One frame's wire time in core cycles at a rate and a frame size: the
    /// division times the frame's bits, PCLK being HCLK under the clock task
    /// (stm32g0/clock.hpp pins the prescalers).
    static constexpr uint32_t frame_cycles(SpiClock c, SpiDataSize bits) {
        return static_cast<uint32_t>(spi_division(c)) * spi_data_bits(bits);
    }

    /// THE BOUNDED WAIT, a count of polls derived from the clocks and not one
    /// chosen by hand (docs/design/spi-bus.md, "Every bound is a time"): `frames`
    /// and two more at the applied rate, in polls of at least a cycle each, so a
    /// wait ends no sooner than the wire could have; how much later is the
    /// poll's own length, measured at 11 to 34 cycles. Two loads, a
    /// multiply and an add once a request; at 65535 frames of 16 bits at
    /// PCLK/256 the product stays under 2^32.
    [[gnu::always_inline]] static uint32_t budget_for(uint32_t frames) {
        return (frames + 2u) * frame_polls_;
    }

    /// The command phase of a request naming the engines, in the transmit-only
    /// shape before the data block goes to them. In the flash under either
    /// placement: the path runs once a request, and the placement's SRAM
    /// instance is the polled transaction's alone.
    [[gnu::noinline]] static bool command_polled(const Request& r) {
        uint32_t budget = budget_for(r.cmd_len);
        return spi_frame_is_halfword(r.bits) ? loop_tx<true, true>(r.cmd.get(), r.cmd_len, budget)
                                             : loop_tx<false, true>(r.cmd.get(), r.cmd_len, budget);
    }

    /// A block onto the two channels: DmaRxEngine::start() and
    /// DmaTxEngine::start() with the frame's own beat - five stores each.
    /// The buffers of a wide request hold each frame low byte first, the
    /// CPU's own order, so a half-word beat reads and writes them as the
    /// loops' load_frame()/store_frame() do. The starts' answers are not
    /// read: start_engines() says why neither can refuse.
    static void launch_dma(const uint8_t* tx, uint8_t* rx, uint16_t count, bool wide) {
        dma_active_ = true;
        // The overrun's way to error_isr(), up for the block's tenure;
        // finish_dma() drops it. The DMA enables are the applied
        // configuration's (arm_engines()), raised once.
        block_errors(true);
        // The RECEIVE channel goes first: its request rises only when a
        // frame has come back, and the transmit side is what starts the
        // clock.
        if (wide) {
            if constexpr (sizeof(typename TxEngine::element) >= 2u &&
                          sizeof(typename RxEngine::element) >= 2u) {
                (void)(rx != nullptr ? RxEngine::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(rx), count))
                                     : RxEngine::start_discard(&rx_sink_, count));
                (void)(tx != nullptr ? TxEngine::start(std::span<const uint16_t>(
                                           reinterpret_cast<const uint16_t*>(tx), count))
                                     : TxEngine::start_fixed(&tx_dummy_, count));
            }
        } else {
            (void)(rx != nullptr ? RxEngine::start(std::span<uint8_t>(rx, count))
                                 : RxEngine::start_discard(reinterpret_cast<uint8_t*>(&rx_sink_), count));
            (void)(tx != nullptr ? TxEngine::start(std::span<const uint8_t>(tx, count))
                                 : TxEngine::start_fixed(reinterpret_cast<const uint8_t*>(&tx_dummy_), count));
        }
    }

    /// One exit for a block that ends a transaction: the channels settled, D/C
    /// and the select released, on a fault as on a completion (the end of a
    /// request, docs/design/spi-bus.md); the vector's caller posts completion.
    /// On a transfer error this decides and does not work: no disable, no
    /// reset, no configuration - frames may still stand in the TXFIFO, be on
    /// the wire and stand in the RXFIFO, and the flag makes the next start()
    /// reset them away. The status is written here on every end, spi_ok
    /// too: a request the busy check refused while this block was in flight
    /// has left its own answer there since.
    static void finish_dma(uint8_t st) {
        status_ = st;
        block_errors(false);
        if (st != spi_ok) {
            (void)TxEngine::abandon();
            RxEngine::stop();
            reset_owed_ = true;
        } else {
            // THE RECEIVE BLOCK COMPLETING IS PROOF THE TRANSMIT ONE DID:
            // every frame that came back was clocked out first. The
            // transmit engine takes no completion interrupt (arm_engines())
            // and is completed here, on that proof.
            (void)TxEngine::complete();
        }
        tenure_dc_.set();
        dma_active_ = false;
        tenure_cs_.set();
    }

    // ---- the configuration ---------------------------------------------------

    /// A slower rate is a LARGER BR code, so the ceiling clamps from
    /// below.
    [[gnu::always_inline]] static SpiClock clamp(SpiClock c) {
        if (!ceiling_) {
            return c;
        }
        return static_cast<uint8_t>(c) < static_cast<uint8_t>(*ceiling_) ? *ceiling_ : c;
    }

    static SpiConfig boot_config() {
        SpiConfig c{};
        c.role = SpiRole::host;
        c.mode = SpiMode::mode0;
        c.bits = SpiDataSize::bits8;
        c.clock = ceiling_ ? *ceiling_ : SpiClock::div16;
        c.nss = SpiNss::software;   // the select is a GPIO: see the class comment
        if constexpr (has_engines) {
            c.dma_transmit = true;
            c.dma_receive = true;
        }
        return c;
    }

    /// The three per-request settings as ONE WORD, the thing apply()
    /// compares: CR1's rate and mode and CR2's frame size do not fit one
    /// register, so the key is the request's own three bytes packed.
    [[gnu::always_inline]] static uint32_t setting_key(SpiMode m, SpiClock c, SpiDataSize bits) {
        return static_cast<uint32_t>(c) | (static_cast<uint32_t>(m) << 8) |
               (static_cast<uint32_t>(bits) << 16);
    }

    /**
     * Put the peripheral where this request wants it. CR1's mode and
     * rate and CR2's frame size are all enable-protected, so any change
     * costs the disable procedure and an enable - which is why the
     * applied key is kept and the pair is paid only when the word
     * differs. A run of requests to one device costs one compare.
     */
    [[gnu::always_inline]] static void apply(SpiMode m, SpiClock c, SpiDataSize bits) {
        const uint32_t key = setting_key(m, c, bits);
        if (key != applied_key_) [[unlikely]] {
            reapply(key, m, c, bits);
        }
    }
    [[gnu::noinline]] static void reapply(uint32_t key, SpiMode m, SpiClock c, SpiDataSize bits) {
        frame_polls_ = frame_cycles(c, bits);
        applied_key_ = key;
        applied_.mode = m;
        applied_.clock = c;
        applied_.bits = bits;
        (void)S::disable();
        (void)S::configure(applied_);
        S::enable();
    }

    /// The request's configuration in force, D/C at the first phase's level,
    /// the select asserted and its setup time spent: what either way runs
    /// first, and what a refused request never reaches. False when the bound
    /// wait refused the setup after the select fell - a path no correct
    /// program reaches today (the class comment), its answer read because a
    /// wait's answer is read wherever a wait is made - with nothing clocked:
    /// setup_refused() is the caller's next step.
    [[gnu::always_inline]] static bool open_window(const Request& r) {
        apply(r.mode, clamp(r.clock), r.bits);
        if (r.cmd_len != 0u) {
            r.dc.clear();
        } else {
            r.dc.set();
        }
        r.cs.clear();   // assert, active low
        return r.cs_setup_us == 0u || wait_(r.cs_setup_us, true);
    }

    /// A setup the bound wait refused once the select had fallen: the select
    /// and the D/C released, nothing clocked and nothing on the engines, and
    /// the request answered as one refused before it moved (spi_rejected).
    [[gnu::noinline, gnu::cold]] static bool setup_refused(const Request& r) {
        r.cs.set();
        r.dc.set();
        status_ = spi_rejected;
        return true;
    }

    // ---- the state -----------------------------------------------------------

    /// What a tenure on the engines keeps of its request: the two pads the
    /// completion moves.
    static inline PinRef tenure_cs_{};
    static inline PinRef tenure_dc_{};
    /// The last completion's status. Plain: written before the
    /// completion edge and read after it.
    static inline uint8_t status_ = spi_ok;
    /// ISR-written, thread-read: volatile, the ticker doctrine.
    static inline volatile bool dma_active_ = false;
    /// A transfer error's reset, for the next start(): written in the vector
    /// while a transaction is in flight, read and cleared in main context when
    /// none is (the class comment).
    static inline volatile bool reset_owed_ = false;
    /// This host type's hold on the instance's line (SpiLine), from init()
    /// to release(), a host with engines alone.
    static inline bool line_held_ = false;
    /// The held cells of a null rx and a null tx, half-words so they serve
    /// either beat: a byte beat reads and writes their low byte (the CPU's
    /// order), so the dummy is 0xFF on a byte frame and 0xFFFF on a wide
    /// one, as the loops'.
    static inline uint16_t rx_sink_ = 0;
    static constexpr uint16_t tx_dummy_ = 0xFFFFu;
    /// The configuration really in the registers - what recover() puts
    /// back - and its three per-request settings as the word apply()
    /// compares.
    static inline SpiConfig applied_{};
    static inline uint32_t applied_key_ = 0;
    /// One frame's wire time at the rate and the frame size applied, in core
    /// cycles (frame_cycles()): the polled budget's unit, set wherever the
    /// applied word changes, read once a request.
    static inline uint32_t frame_polls_ = 0;
    static inline uint32_t pclk_hz_ = 0;
    static inline uint32_t ceiling_hz_ = 0;
    static inline std::optional<SpiClock> ceiling_{};
    /// The select's setup wait, bound by init() to its clock (cortexm/delay.hpp's
    /// DelayBound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
    /// The two driven pads' classes (Config, the verbs).
    static inline PinSpeed sck_speed_ = PinSpeed::medium;
    static inline PinSpeed mosi_speed_ = PinSpeed::medium;
    /// Whether claim_nss_pad() holds the select for the peripheral.
    static inline bool nss_claimed_ = false;

    static void apply_sck_pad() { SckPin::function(pins.sck.function, {.speed = sck_speed_}); }
    static void apply_mosi_pad() { MosiPin::function(pins.mosi.function, {.speed = mosi_speed_}); }
};


// =============================================================================
// The client task
// =============================================================================

/**
 * SpiClient<n, pins>
 *
 * The other end of the wire: SCK, MOSI and NSS are inputs, the host sets
 * the pace, and the only thing this side controls is WHAT it has ready
 * to shift out when the next clock arrives.
 *
 * THE PUMP MUST RUN ONE AHEAD, and the reason is the FIFO rather than a
 * documented latency. A client answering on RXNE writes its next frame
 * in the gap AFTER a frame has been fully shifted in - by which time the
 * shifter has already taken whatever the TXFIFO held for the frame now
 * starting. So the working shape is: load the first answer while NSS is
 * still high (35.5.8 says so in as many words - "the data register of
 * the slave must already contain data to be sent before starting
 * communication with the master"), park the second at once, and on every
 * received frame write the next-PLUS-ONE. Each value is then in the FIFO
 * a whole frame early. `preload(a, b)` is that opening pair.
 *
 * A CLIENT THAT FALLS BEHIND DOES NOT STALL THE BUS: 35.5.9 is explicit
 * that "there is no underflow error signal for master or slave in SPI
 * mode, and data from the slave is always transacted and processed by
 * the master even if the slave could not prepare it correctly in time".
 * What the master then reads is whatever the shifter held - so a late
 * client is a wrong ANSWER and never a missing one, which is the
 * signature to recognise on the host's side.
 *
 * THE NSS PAD IS THE TRANSACTION. ES0548 2.12.2 makes BSY useless for
 * finding the end of a slave transfer and names the two honest
 * witnesses: the NSS signal, and RXNE. This class reads the pad
 * directly (selected()) and keeps its input buffer on for that reason -
 * the peripheral publishes no select status bit of its own.
 *
 * `drive_output` MAKES THIS CLIENT A DARK LISTENER: the MISO pad
 * is handed to the peripheral only for the window this client means to
 * answer in, so a shared harness where something else drives MISO stays
 * uncontested. On a point-to-point link it is simply left on.
 *
 * The surface is polled plus an ISR body, deliberately thin: a client is
 * a protocol and which protocol is the application's.
 *   extern "C" void BRIO_STM32G0_SPI2_HANDLER() { Peer::service(); }
 */
template <uint8_t n, SpiPins pins>
class SpiClient {
    using S = Spi<n>;

    static_assert(spi_pins_valid(pins),
                  "brio SpiClient: these SPI pads are not a link - SCK must be a real "
                  "pad of this device and no two signals may name the same pin");
    static_assert(pins.mosi.valid(),
                  "brio SpiClient: a client must be able to RECEIVE - MOSI is the line "
                  "the host talks on, and a client that cannot hear it has nothing to "
                  "answer");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<pins.miso.valid() ? pins.miso.port : pins.sck.port,
                        pins.miso.valid() ? pins.miso.pin : pins.sck.pin>;
    using NssPin = Pin<pins.nss.valid() ? pins.nss.port : pins.sck.port,
                       pins.nss.valid() ? pins.nss.pin : pins.sck.pin>;

public:
    SpiClient() = delete;

    using Resource = S;
    static constexpr SpiPins pin_pads = pins;
    static constexpr bool has_nss_pad = pins.nss.valid();

    /// What this end is configured as. Everything a client can be told
    /// that a host cannot; the pads and the role are the task's.
    struct Config {
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        bool lsb_first = false;
        /// software: the pad is free and select() drives SSI.
        /// hardware_input: the NSS pad IS the chip select (the default,
        /// and what a real client on a real bus wants).
        SpiNss nss = SpiNss::hardware_input;
        SpiDirection direction = SpiDirection::full_duplex;
        SpiFrameFormat format = SpiFrameFormat::motorola;
        bool crc = false;
        SpiCrcLength crc_length = SpiCrcLength::crc8;
        uint16_t crc_polynomial = 0x0007u;
        /// The baud prescaler means nothing to a Motorola client (the
        /// host's SCK is the clock) - EXCEPT in TI mode, where 35.5.13
        /// makes it control when MISO goes high-impedance at the end of
        /// a transaction. Stated here for that one use.
        SpiClock clock = SpiClock::div16;
        /// Whether the MISO pad is handed to the peripheral at all.
        bool drive_output = true;
        /// The answer line's slew class (OSPEEDR, RM0444 7.5.3), written
        /// wherever drive_output() hands the pad over - the one pad a
        /// client drives (SCK, MOSI and NSS are its inputs, and an input
        /// has no output speed). `medium` by default, the host's Config's
        /// reasons: OSPEEDR = 01 reaches 10 MHz at 50 pF (DS13560 table
        /// 58, DS12232 table 53); tv(SO) is characterized at OSPEEDR = 11
        /// and 30 pF (DS13560 table 76, DS12232 table 72), so a client
        /// that needs that figure names `very_high` for a bus that can
        /// carry it; on a bus of wires the answer edge is an aggressor on
        /// the clock beside it, which the lower class does not disturb
        /// (docs/stm32g0/spi.md, "The pads").
        PinSpeed miso_speed = PinSpeed::medium;
    };

    /// Bring the instance up as a client: bus clock, reset, configuration,
    /// pads, the NVIC line. Called from main(), after the clock task's
    /// init() and before interrupts are enabled globally; `clock` is
    /// taken for the shape every task's init() shares and is not read -
    /// a client's clock is the host's SCK.
    ///
    /// The APB clock is required even though the shift register runs on
    /// the host's SCK: every synchronization in the peripheral crosses
    /// into it, and its registers are dead without it.
    ///
    /// Returns false when the configuration is refused (nothing is
    /// written to the pads then); SPE is left clear, enable() raises it.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        (void)clock;
        // The vector kept out while the block is rebuilt - unless another
        // task holds the shared line (SpiLine), whose vector body reads only
        // its own instance.
        SpiLine<S::irq()>::give(line_held_);
        S::bus_clock(true);
        S::reset();
        if (!S::configure(config_of(cfg))) {
            return false;
        }
        // Inputs first, output last: a pad handed over before the
        // peripheral is up would drive whatever the shifter happens to
        // hold onto a bus the host may already be using.
        SckPin::function(pins.sck.function);
        MosiPin::function(pins.mosi.function);
        if constexpr (has_nss_pad) {
            NssPin::function(pins.nss.function);
        }
        miso_speed_ = cfg.miso_speed;
        drive_output(cfg.drive_output);
        S::flush_rx();
        SpiLine<S::irq()>::take(line_held_);
        return true;
    }

    /// Hand the answer line to the peripheral at the Config's class, or
    /// take it back. A DARK listener keeps it false and opens it for
    /// exactly the window it answers in; taking it back leaves the pad in
    /// analog, the reset state, driving nothing.
    static void drive_output(bool on) {
        if constexpr (pins.miso.valid()) {
            if (on) {
                MisoPin::function(pins.miso.function, {.speed = miso_speed_});
            } else {
                MisoPin::release();
            }
        } else {
            (void)on;
        }
    }

    /// SPE up, and the FIRST TWO ANSWERS in the FIFO before the host's
    /// clock can arrive (35.5.8, and the one-ahead rule in the class
    /// comment). Call it with NSS still high.
    static void enable(uint16_t first, uint16_t second) {
        S::enable();
        write(first);
        write(second);
    }
    /// SPE up with the transmit FIFO left as it is: the opening of a run
    /// (below), which fills the FIFO itself.
    static void enable() { S::enable(); }

    /// The disable procedure, through the resource (the client's own
    /// FIFO is drained by it, which is what keeps the NEXT transaction
    /// from reading this one's leftovers).
    static bool disable() { return S::disable(); }

    /// How many answers must be queued ahead of the frame the host is
    /// about to clock for them to reach the wire in order - the one
    /// integer a client pump has to know about this block, and the one
    /// that changes from family to family. Two here: the FIFO has
    /// already handed the shifter its frame by the time a write made in
    /// the gap after RXNE lands.
    static constexpr uint8_t frames_ahead = 2;

    /// Load the next frame to shift out. Two of these before the first
    /// clock is the one-ahead opening; one per received frame keeps it.
    static void write(uint16_t v) { S::data(bits_, v); }
    static bool writable() { return S::txe(); }

    /// One received frame, or nothing. Reading DR is what clears RXNE,
    /// so this is also the acknowledgement.
    static std::optional<uint16_t> poll() {
        if (!S::rxne()) {
            return {};
        }
        return S::data(bits_);
    }

    /// Is the host holding NSS low right now? A live PAD read - the
    /// peripheral publishes no such status bit, which is why the pad
    /// keeps its input buffer on. Always false without an NSS pad.
    static bool selected() {
        if constexpr (has_nss_pad) {
            return !NssPin::read();
        } else {
            return false;
        }
    }

    /// The software select, for a client whose NSS is SSM/SSI rather
    /// than a pad.
    static void select(bool on) { S::software_select(on); }

    static bool overrun() { return S::overrun(); }
    static void clear_overrun() { S::clear_overrun(); }
    static bool crc_error() { return S::crc_error(); }
    static void clear_crc_error() { S::clear_crc_error(); }
    static bool frame_error() { return S::frame_error(); }
    static void clear_frame_error() { S::clear_frame_error(); }
    static uint32_t status() { return S::status(); }

    // ---- the polled runs ---------------------------------------------------------
    //
    // A client's unit is the RUN: the answers to a transaction, or what it
    // brings, served polled in one call - the per-frame verbs above being
    // its degenerate case. What bounds a run on this block is 35.5.9's
    // pair of 32-bit FIFOs: TXE stands while the TXFIFO is at most half
    // full, so with frames of eight bits or fewer it holds three, and four
    // when they are written two to an access - DATA PACKING, "used
    // automatically when any read or write 16-bit access is performed"
    // with a frame that fits a byte, the LOW byte leaving first. So a run
    // over 8-bit frames moves them in PAIRS: the FIFO is filled with four
    // answers while the select is still high (35.5.8: "the data register
    // of the slave must already contain data to be sent before starting
    // communication"), and from then on a half-word goes in on every TXE
    // - which rises with two frames still queued behind the one shifting,
    // so a write has three frames of window and a turn is paid once per
    // TWO frames. The receive side reads pairs too, under the half
    // threshold (FRXTH = 0, RXNE at two frames), and the odd last frame
    // under the quarter one, moved when one frame is left (35.5.9's note);
    // a run hands FRXTH back at the quarter, where poll() reads. A run of
    // 9..16-bit frames moves one frame an access, two in the FIFO.
    //
    // THE SELECT PAD IS THE WINDOW. The block has no flag for the end of a
    // slave transaction (ES0548 2.12.2 takes BSY away too), so a run reads
    // the NSS pad once for every four polls of the flag: it waits for the
    // select to FALL before it takes a high pad for the close, and a run
    // without an NSS pad ends on its count or its budget alone.
    //
    // THEY ARE ALWAYS INLINE, and the program places the function that
    // calls them (in this stratum's flash, behind its prefetch: no image
    // here places one in SRAM). Counted in the release listing and measured
    // against the wire in docs/stm32g0/spi.md.

    /// How a run ended.
    enum class RunEnd : uint8_t {
        complete,   ///< every frame of the run moved (exchange, receive; answer
                    ///< without an NSS pad, its answers all written)
        closed,     ///< the host raised the select (the NSS pad read high)
        stalled,    ///< the spin budget ran out first
    };

    /// What a run did: `count` frames - answers written into the TXFIFO
    /// for answer(), frames received for exchange() and receive() - and
    /// how it ended.
    struct Run {
        uint16_t count;
        RunEnd end;
    };

    /**
     * ANSWER a transaction with `out`, polled on TXE alone, reading
     * nothing. Call it with SPE up (`enable()`), the TXFIFO empty and the
     * select still HIGH: the FIFO is filled before the clock can arrive,
     * and every later answer (a pair of them, with 8-bit frames) goes in
     * on TXE.
     *
     * The run ENDS WHEN THE HOST RAISES THE SELECT, however many frames it
     * clocked: fewer than the run, and `count` says how many answers were
     * WRITTEN - up to four of them may still stand in the TXFIFO, which
     * nothing but the disable procedure or a reset empties, so a program
     * re-initialises between windows; more, and the frames past the run
     * carry whatever the shifter is left with, 35.5.9's "no underflow" - a
     * caller that wants a fill pads its run.
     *
     * NOTHING IS READ while it runs: the RXFIFO fills after four frames
     * and OVR rises (35.5.10) - what the host sent is LOST, the price of a
     * one-flag turn. The tail drains the RXFIFO and clears OVR, so the
     * next run or poll starts clean.
     *
     * `spins` bounds the whole run, counted down once per four idle polls:
     * a host that never selects, or never closes, ends it `stalled`.
     */
    template <typename T>
    [[gnu::always_inline]] static Run answer(std::span<const T> out, uint32_t spins) {
        static_assert(run_frame<T>, "a run carries uint8_t for frames of 4..8 bits "
                                    "(packed in pairs) or uint16_t for 9..16 (CR2.DS)");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const Block b;
        const T* const first = out.data();
        const T* const end = first + out.size();
        const T* p = fill(b, first, end);
        uint32_t left = static_cast<uint32_t>(end - p);   // answers still to write
        RunEnd how = RunEnd::closed;
        if (!await_select(spins)) {
            how = RunEnd::stalled;
            goto tail;
        }
        if constexpr (std::is_same_v<T, uint8_t>) {
            for (const uint8_t* const pairs_end = p + (left & ~1u); p != pairs_end; p += 2) {
                const uint16_t pair = pair_at(p);
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto tail;
                }
                b.put16(pair);
            }
            if ((left & 1u) != 0u) {
                const uint8_t last = *p;
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto tail;
                }
                b.put8(last);
                ++p;
            }
        } else {
            for (; left != 0u; --left, ++p) {
                const uint16_t next = *p;
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto tail;
                }
                b.put16(next);
            }
        }
        // Every answer is written, the last few still to be clocked: the
        // host's close is the end - and without a pad to close, the run is
        // complete here.
        if constexpr (has_nss_pad) {
            while (pad_low()) {
                if (--spins == 0u) {
                    how = RunEnd::stalled;
                    break;
                }
            }
        } else {
            how = RunEnd::complete;
        }
    tail:
        drain_rx(b);
        return {static_cast<uint16_t>(p - first), how};
    }

    /**
     * EXCHANGE: answer with `out` and keep what the host sends in `in`,
     * the run's length the shorter of the two. The answers go exactly as
     * answer()'s - the FIFO filled with the select high, then a pair on
     * each TXE - and each turn then reads the pair that has come in, on
     * RXNE under the half threshold: a turn is two polls, a half-word
     * store and a half-word read for TWO frames, and the reads trail the
     * writes by the FIFO's four, inside the RXFIFO's own four.
     *
     * Ends `complete` when the last frame is in; `closed` when the host
     * raised the select first, what arrived before it read into `in`
     * (`count` says how far); `stalled` on the budget. The RXFIFO and a
     * standing OVR are cleared at the start, with the select high, so
     * `in` holds this transaction alone.
     */
    template <typename T>
    [[gnu::always_inline]] static Run exchange(std::span<const T> out, std::span<T> in,
                                               uint32_t spins) {
        static_assert(run_frame<T>, "a run carries uint8_t for frames of 4..8 bits "
                                    "(packed in pairs) or uint16_t for 9..16 (CR2.DS)");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const uint32_t len = out.size() < in.size() ? out.size() : in.size();
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        const Block b;
        drain_rx(b);
        T* const first = in.data();
        T* q = first;
        RunEnd how = RunEnd::complete;
        if constexpr (std::is_same_v<T, uint8_t>) {
            if (len >= 2u) {
                b.rx_threshold(SpiRxThreshold::half);
            }
        }
        const T* p = fill(b, out.data(), out.data() + len);
        // The answers still to write. The reads trail the writes by what
        // fill() queued, so a read in the steady state never passes the
        // run's end.
        uint32_t left = len - static_cast<uint32_t>(p - out.data());
        uint32_t want = 0;
        if (!await_select(spins)) {
            how = RunEnd::stalled;
            goto drain;
        }
        if constexpr (std::is_same_v<T, uint8_t>) {
            // The steady state: a pair in on each TXE, then the pair that
            // has come back out on RXNE.
            for (const uint8_t* const pairs_end = p + (left & ~1u); p != pairs_end;) {
                const uint16_t pair = pair_at(p);
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto drain;
                }
                b.put16(pair);
                p += 2;
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                store_pair(q, b.get16());
                q += 2;
            }
            if ((left & 1u) != 0u) {
                const uint8_t last = *p;
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto drain;
                }
                b.put8(last);
            }
            // The pairs still to come, nothing left to write.
            for (want = len - static_cast<uint32_t>(q - first); want >= 2u; want -= 2u) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                store_pair(q, b.get16());
                q += 2;
            }
            // The odd last frame: RXNE at a quarter (35.5.9's note).
            b.rx_threshold(SpiRxThreshold::quarter);
            if (want != 0u) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                *q++ = b.get8();
            }
        } else {
            for (; left != 0u; --left) {
                const uint16_t next = *p++;
                if (!await<SpiFlag::txe>(b, spins, how)) {
                    goto drain;
                }
                b.put16(next);
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                *q++ = b.get16();
            }
            for (want = len - static_cast<uint32_t>(q - first); want != 0u; --want) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                *q++ = b.get16();
            }
        }
        return {static_cast<uint16_t>(q - first), RunEnd::complete};
    drain:
        q = drain_into(b, q, first + len);
        return {static_cast<uint16_t>(q - first), how};
    }

    /**
     * RECEIVE a run into `in`, polled on RXNE alone, writing nothing - what
     * the host reads meanwhile is whatever the TXFIFO and the shifter are
     * left with, 35.5.9's "no underflow". No write is timed here, so what
     * binds a turn is the RXFIFO's four frames: pairs are read under the
     * half threshold and the odd last frame under the quarter one. Ends as
     * exchange() does; the RXFIFO is NOT flushed at the start, so what
     * stood in it when the run began is the run's first.
     */
    template <typename T>
    [[gnu::always_inline]] static Run receive(std::span<T> in, uint32_t spins) {
        static_assert(run_frame<T>, "a run carries uint8_t for frames of 4..8 bits "
                                    "(packed in pairs) or uint16_t for 9..16 (CR2.DS)");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const Block b;
        T* const first = in.data();
        T* q = first;
        uint32_t want = static_cast<uint32_t>(in.size());
        RunEnd how = RunEnd::complete;
        if ((b.sr() & SPI_SR_FRLVL) == 0u && !await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        if constexpr (std::is_same_v<T, uint8_t>) {
            if (want >= 2u) {
                b.rx_threshold(SpiRxThreshold::half);
            }
            for (; want >= 2u; want -= 2u) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                store_pair(q, b.get16());
                q += 2;
            }
            b.rx_threshold(SpiRxThreshold::quarter);
            if (want != 0u) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                *q++ = b.get8();
            }
        } else {
            for (; want != 0u; --want) {
                if (!await<SpiFlag::rxne>(b, spins, how)) {
                    goto drain;
                }
                *q++ = b.get16();
            }
        }
        return {static_cast<uint16_t>(q - first), RunEnd::complete};
    drain:
        q = drain_into(b, q, first + in.size());
        return {static_cast<uint16_t>(q - first), how};
    }

    /// The ISR body: which sources are raised AND enabled, handed back
    /// for the app's glue to act on. It consumes nothing - only the app
    /// knows where a frame goes.
    [[gnu::always_inline]] static uint32_t isr() { return S::isr(); }

    static void rxne_interrupt(bool on) { S::rxne_interrupt(on); }
    static void error_interrupt(bool on) { S::error_interrupt(on); }

    /// The frame size in force, so poll()/write() pick the right access
    /// width without the caller restating it.
    static SpiDataSize bits() { return bits_; }

    /// Give the instance back: its hold on the vector's line given up (the
    /// line off unless another task holds it, SpiLine), the peripheral
    /// disabled by its procedure, its bus clock off, every pad named in
    /// `pins` returned to analog - no reset pulse: the next use is a fresh
    /// init(), which starts from the reset line (the release contract, as
    /// SpiHost::release()). For a client no host is clocking, from setup
    /// or an active object's handler.
    static void release() {
        SpiLine<S::irq()>::give(line_held_);   // off only when no other task holds it
        (void)S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        if constexpr (pins.miso.valid()) {
            MisoPin::release();
        }
        if constexpr (has_nss_pad) {
            NssPin::release();
        }
    }

private:
    static SpiConfig config_of(const Config& c) {
        bits_ = c.bits;
        SpiConfig s{};
        s.role = SpiRole::client;
        s.mode = c.mode;
        s.clock = c.clock;
        s.bits = c.bits;
        s.lsb_first = c.lsb_first;
        s.nss = c.nss;
        s.direction = c.direction;
        s.format = c.format;
        s.crc = c.crc;
        s.crc_length = c.crc_length;
        s.crc_polynomial = c.crc_polynomial;
        return s;
    }

    /// The two frame types a run may carry: the beat is the element.
    template <typename T>
    static constexpr bool run_frame = std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>;

    /// The block's base in a register the compiler must keep: an empty
    /// asm takes the pointer as an operand, so every register a run
    /// touches - SR, the byte and the half-word views of DR, CR2 - is an
    /// offset from ONE base, where each address folded to a constant is a
    /// literal-pool load from the flash in the turn (the listing).
    struct Block {
        SPI_TypeDef* r;
        [[gnu::always_inline]] Block() : r(&S::regs()) { __asm__("" : "+l"(r)); }
        [[gnu::always_inline]] uint32_t sr() const { return r->SR; }
        /// DR's two access widths (35.5.9, figure 363), as the resource's
        /// views make them: through an integer, off this base.
        [[gnu::always_inline]] volatile uint8_t* dr8p() const {
            return reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(&r->DR));
        }
        [[gnu::always_inline]] volatile uint16_t* dr16p() const {
            return reinterpret_cast<volatile uint16_t*>(reinterpret_cast<uintptr_t>(&r->DR));
        }
        [[gnu::always_inline]] void put8(uint8_t v) const { *dr8p() = v; }
        [[gnu::always_inline]] void put16(uint16_t v) const { *dr16p() = v; }
        [[gnu::always_inline]] uint8_t get8() const { return *dr8p(); }
        [[gnu::always_inline]] uint16_t get16() const { return *dr16p(); }
        /// FRXTH under a running SPI, as Spi::rx_threshold().
        [[gnu::always_inline]] void rx_threshold(SpiRxThreshold t) const {
            r->CR2 = t == SpiRxThreshold::quarter ? (r->CR2 | SPI_CR2_FRXTH)
                                                  : (r->CR2 & ~SPI_CR2_FRXTH);
        }
    };

    /// Two answers as one packed half-word, the first in the LOW byte
    /// (35.5.9: the low half leaves first). Two byte loads: the caller's
    /// run need not be half-word aligned, and this core takes no
    /// unaligned access.
    [[gnu::always_inline]] static uint16_t pair_at(const uint8_t* p) {
        return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
    }
    [[gnu::always_inline]] static void store_pair(uint8_t* q, uint16_t v) {
        q[0] = static_cast<uint8_t>(v);
        q[1] = static_cast<uint8_t>(v >> 8);
    }

    /// The opening: write answers while TXE stands - four 8-bit frames in
    /// two packed accesses, or two wide ones - and hand back where the run
    /// goes on from.
    template <typename T>
    [[gnu::always_inline]] static const T* fill(const Block& b, const T* p, const T* end) {
        if constexpr (std::is_same_v<T, uint8_t>) {
            while (end - p >= 2 && (b.sr() & SPI_SR_TXE) != 0u) {
                b.put16(pair_at(p));
                p += 2;
            }
            if (end - p == 1 && (b.sr() & SPI_SR_TXE) != 0u) {
                b.put8(*p++);
            }
        } else {
            while (p != end && (b.sr() & SPI_SR_TXE) != 0u) {
                b.put16(*p++);
            }
        }
        return p;
    }

    /// Empty the RXFIFO and clear a standing OVR: the byte reads ARE the
    /// sequence's DR read, and the SR read after them completes it
    /// (35.5.11) - no extra DR read of an empty FIFO.
    [[gnu::always_inline]] static void drain_rx(const Block& b) {
        for (uint32_t left = 8u; (b.sr() & SPI_SR_FRLVL) != 0u && left != 0u; --left) {
            (void)b.get8();
        }
        (void)b.sr();
    }

    /// What arrived before a close or a stall belongs to the run: the
    /// RXFIFO read a frame at a time (the quarter threshold for 8-bit
    /// frames, where FRXTH is left) into what is left of `in`.
    template <typename T>
    [[gnu::always_inline]] static T* drain_into(const Block& b, T* q, T* const q_end) {
        if constexpr (std::is_same_v<T, uint8_t>) {
            b.rx_threshold(SpiRxThreshold::quarter);
            while (q != q_end && (b.sr() & SPI_SR_FRLVL) != 0u) {
                *q++ = b.get8();
            }
        } else {
            while (q != q_end && (b.sr() & SPI_SR_RXNE) != 0u) {
                *q++ = b.get16();
            }
        }
        return q;
    }

    /// The NSS pad read low, the window open. Without a pad there is no
    /// window to wait for and the answer is yes at once.
    [[gnu::always_inline]] static bool pad_low() {
        if constexpr (has_nss_pad) {
            return (NssPin::port().IDR & NssPin::mask) == 0u;
        } else {
            return true;
        }
    }

    /// Wait for the host to open the window: true when the select pad
    /// reads low, false when the budget ran out first.
    [[gnu::always_inline]] static bool await_select(uint32_t& spins) {
        while (!pad_low()) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }

    /// Poll SR until `flag` (TXE or RXNE) stands: true. False when the
    /// host raised the select (the pad read high) or the run's budget ran
    /// out, `how` saying which. FOUR POLLS A LOOK: the pad and the budget
    /// are asked once every four reads of SR, so the read that sees the
    /// flag is a load, a shift and a branch from the one before it.
    /// Each flag is tested by shifting it into the sign bit, which holds
    /// no mask in a register (this core has eight low ones).
    template <uint32_t flag>
    [[gnu::always_inline]] static bool await(const Block& b, uint32_t& spins, RunEnd& how) {
        constexpr int shift = 31 - std::countr_zero(flag);
        const auto has = [](uint32_t f) { return static_cast<int32_t>(f << shift) < 0; };
        for (;;) {
            if (has(b.sr())) {
                return true;
            }
            if (has(b.sr())) {
                return true;
            }
            if (has(b.sr())) {
                return true;
            }
            if (has(b.sr())) {
                return true;
            }
            if constexpr (has_nss_pad) {
                if (!pad_low()) {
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

    static inline SpiDataSize bits_ = SpiDataSize::bits8;
    static inline PinSpeed miso_speed_ = PinSpeed::medium;
    /// This client's hold on the instance's line (SpiLine), from init() to
    /// release().
    static inline bool line_held_ = false;
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// 35.9.1's BR table, at the 64 MHz this stratum's Clock<> produces.
static_assert(spi_sck_hz(64'000'000UL, SpiClock::div2) == 32'000'000UL);
static_assert(spi_sck_hz(64'000'000UL, SpiClock::div256) == 250'000UL);
static_assert(spi_rate_for(64'000'000UL, 32'000'000UL) == SpiClock::div2);
static_assert(spi_rate_for(64'000'000UL, 31'999'999UL) == SpiClock::div4);
static_assert(spi_rate_for(64'000'000UL, 1'000'000UL) == SpiClock::div64);
static_assert(spi_rate_for(64'000'000UL, 250'000UL) == SpiClock::div256);
// A ceiling below PCLK/256 is REFUSED, never rounded up.
static_assert(!spi_rate_for(64'000'000UL, 249'999UL).has_value());
static_assert(!spi_rate_for(0, 1'000'000UL).has_value());

// Figure 363's two halves.
static_assert(!spi_frame_is_halfword(SpiDataSize::bits8));
static_assert(spi_frame_is_halfword(SpiDataSize::bits9));
static_assert(spi_data_bits(SpiDataSize::bits4) == 4 && spi_data_bits(SpiDataSize::bits16) == 16);
static_assert(spi_frame_mask(SpiDataSize::bits5) == 0x1Fu);
static_assert(spi_data_size_of(4).value() == SpiDataSize::bits4);
static_assert(spi_data_size_of(16).value() == SpiDataSize::bits16);
static_assert(!spi_data_size_of(3).has_value() && !spi_data_size_of(17).has_value());

// 35.7.4's own examples: a 16-bit channel frame with no MCK divides the
// kernel clock by 32 x (2 x I2SDIV + ODD), and with MCK by 256 x that.
static_assert(i2s_sampling_hz(64'000'000UL,
                              I2sConfig{.mode = I2sMode::master_transmit,
                                        .data_length = I2sDataLength::bits16,
                                        .channel_length = I2sChannelLength::bits16,
                                        .divider = 62, .divider_odd = true}) == 16'000UL);
static_assert(i2s_sampling_hz(64'000'000UL,
                              I2sConfig{.mode = I2sMode::master_transmit,
                                        .data_length = I2sDataLength::bits16,
                                        .channel_length = I2sChannelLength::bits32,
                                        .divider = 15, .divider_odd = false}) ==
              33'333UL);
// The chooser is the inverse: 48 kHz on a 16/16 frame at 64 MHz wants
// (2 x div + odd) = 41.66 -> 42, i.e. I2SDIV 21 with ODD clear.
static_assert(i2s_prescaler_for(64'000'000UL, 48'000UL,
                                I2sConfig{.mode = I2sMode::master_transmit})->divider == 21);
static_assert(!i2s_prescaler_for(64'000'000UL, 48'000UL,
                                 I2sConfig{.mode = I2sMode::master_transmit})->divider_odd);
// A divider the register cannot hold is refused rather than clamped.
static_assert(!i2s_prescaler_for(64'000'000UL, 8UL,
                                 I2sConfig{.mode = I2sMode::master_transmit}).has_value());
static_assert(!i2s_config_valid(I2sConfig{.mode = I2sMode::master_transmit, .divider = 1}));
static_assert(i2s_channel_bits(I2sDataLength::bits24, I2sChannelLength::bits16) == 32u);

// The refusals spi_config_valid() owes the chapter.
static_assert(!spi_config_valid(SpiConfig{.bits = SpiDataSize::bits12, .crc = true}));
static_assert(spi_config_valid(SpiConfig{.bits = SpiDataSize::bits16, .crc = true}));
static_assert(!spi_config_valid(SpiConfig{.crc = true, .crc_polynomial = 0x1020u}));
static_assert(!spi_config_valid(SpiConfig{.mode = SpiMode::mode1, .nss = SpiNss::hardware_pulse}));
static_assert(!spi_config_valid(SpiConfig{.role = SpiRole::client, .nss = SpiNss::hardware_output}));
static_assert(!spi_config_valid(SpiConfig{.nss = SpiNss::hardware_pulse,
                                          .format = SpiFrameFormat::ti}));
static_assert(!spi_config_valid(SpiConfig{.last_dma_transmit_odd = true}));
static_assert(!spi_config_valid(SpiConfig{.bits = SpiDataSize::bits16,
                                          .dma_receive = true,
                                          .last_dma_receive_odd = true}));

} // namespace brio
