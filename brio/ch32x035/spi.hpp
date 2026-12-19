/*
 * spi.hpp
 *
 * The SPI of the CH32X035 (RM V1.8 ch. 16) as a bus for a program: a
 * display, a flash chip or a converter driven from an active object
 * through the arbiter of util/spi_bus.hpp, or this chip as a client
 * another host clocks. One instance, both roles, 8- or 16-bit frames,
 * the four clock modes, a software or hardware chip select, hardware
 * CRC, the simplex arrangements, two DMA requests - the STM32F1's SPI
 * under WCH's register names with two registers' worth of its own: HSCR
 * (16.3.8, a "high-speed read" mode) and CTLR2.ODEN (16.3.2, open-drain
 * NSS, SCK and MOSI). Three layers, the shape every bus driver of brio
 * has:
 *
 *  - `Spi<n>` is the resource: the register block, its gate and reset,
 *    the configuration under the rules the chapter states, the data and
 *    status verbs, the error clearing sequences, the CRC, the interrupt
 *    body that reads the raised-and-enabled sources. It decides nothing.
 *  - `SpiHost<n, pins, TxEngine, RxEngine, Placement>`
 *    is the engine util/spi_bus.hpp's SpiBus drives: the Request has the
 *    same fields on every stratum (a chip select, a D/C
 *    line, a command phase, a data phase with optional out and in, the
 *    per-request mode, rate and frame size, the engine that runs it: polled
 *    or dma), so an application that assigns them by name runs here
 *    unchanged; their order is this host's own, and a designated
 *    initializer follows it.
 *  - `SpiClient<n, pins>` is the other end of the wire: the polled runs a
 *    client's transaction is served by (answer, exchange, receive) and
 *    the per-frame verbs that are their degenerate case.
 *
 * The smallest use, a command and a block of pixels to a display, is
 * written out at SpiHost below: `using Bus = brio::SpiHost<1, pins,
 * DmaTxEngine<3, uint8_t>, DmaRxEngine<2, uint8_t>>` on the column the
 * QFN20 bonds with the instance's two DMA channels, `SpiBus<Bus, P, 4,
 * BusPassThrough, ticks_from_ms<P>(20)>` as the arbiter in the program's
 * Tenuto, the per-bus timeout what answers a channel that never completes,
 * `Bus::init(clock, 8'000'000)`
 * after the clock task with a ceiling for the bus, the two channels'
 * vectors bound to dma_isr() with BRIO_CH32_VECTOR, then a Request
 * posted with its chip select and its buffers lent until the reply.
 *
 * Who calls what, and from where. init(), release(), bit_order() and
 * claim_nss_pad() are setup verbs, main context; init() waits for
 * nothing. start() is called by the arbiter from its dispatch, main
 * context, and a request names the engine that runs it
 * (docs/design/spi-bus.md, "Two ways to run a request"); the host does what it
 * says. `SpiEngine::polled` completes inside start() at any length, the
 * caller spinning for the whole transaction, the chip-select setup time
 * included - bounded by a count of polls derived from the clocks when a
 * rate is applied (take_budget()), so a dead bus ends spi_stalled and not a hang - and it needs neither an engine
 * nor a vector.
 * `SpiEngine::dma` rides the DMA engines at any length: start() arms them and
 * returns, and dma_isr() ends it; it needs the engines bound, the two
 * channels' vectors bound, and SPI1's own, on which a frame the engines lost
 * ends it (error_isr()). The rules around it, in the order the host applies them: a
 * request over a transfer of this host's own still on the engines is refused,
 * spi_rejected, before anything moves (the one busy check, made the same way
 * for a polled request); a host with no engines bound refuses it, spi_rejected
 * at once, nothing on the wire; an empty request completes on the spot,
 * spi_ok; a request the engines cannot carry - 16-bit frames on engines of
 * uint8_t or from an odd address - is refused, spi_rejected, before the
 * block, the select or the D/C is touched; a command phase with a data phase
 * after it runs in the transmit-only loop inside start(), the data phase on
 * the engines; a command alone rides the engines as the whole request. No cost
 * decides anything: a wrong choice costs time, never correctness, and
 * docs/ch32x035/spi.md says from which length the engines cost the core less.
 * When a request ends, the wire has ended: the select rises after the last SCK
 * edge, and start()'s true or dma_isr()'s true comes after it, with no wait of
 * the host's own, because this block's RXNE does not lead that edge (measured,
 * test_x035_spi letter g, docs/ch32x035/spi.md). dma_isr() is
 * the two channels' vectors' body: the program's handlers call it and
 * nothing else does; it runs to completion and masks nothing. error_isr()
 * is SPI1's vector's body on a host with engines: the host raises ERRIE with
 * the two requests for a block's tenure, and an overrun - the frame a
 * starved receive channel lost, which leaves that channel's count short for
 * ever - ends the block spi_dma_fault there, and so does a mode fault
 * (init() enables the line). The program binds SPI1's vector to it beside
 * the two channels' - a vector left unbound runs the crt's default_handler,
 * a spin loop, at the first lost frame, and `brio check` judges every image
 * for the binding. A host with no engines arms no interrupt of the SPI
 * block.
 * recover() is the arbiter's, on a tenure that never answered, and
 * waits, bounded, for the block to drain. After a failure the program calls
 * nothing: a polled request that stalled has released its select and, inside
 * start(), reset the block and written the applied configuration back; a
 * transfer error ends its transaction in dma_isr(), and a lost frame in
 * error_isr(), with the requests down, the
 * channels put away and the select released, and the next request that moves
 * something resets the block before anything else, so no interrupt spends its
 * time on it. Either
 * way the next request, whoever posted it, starts on a clean block. A reset
 * does not open a closed clock gate: there the next request stalls too, on
 * its own budget. The Request's three buffers
 * are lent from the post to the SpiDone the arbiter replies with:
 * untouched and in scope until then, which nothing checks. The
 * client's runs are polled, main-context verbs that spin for a whole
 * transaction under a spin budget; its isr() is its vector's body.
 * Nothing here masks interrupts.
 *
 * THE SELECT'S SETUP. A Request's `cs_setup_us`, the time a device wants
 * between its select's fall and the first SCK edge, is a busy wait inside
 * start() whichever engine the request names: delay_us(clock, us) for the
 * clock init() was given, which init() binds (util/delay_rate.hpp's
 * DelayBound) and a request calls through the one pointer. The wait reads the
 * clock's record when it runs, so nothing of it is stored at a commit, and
 * under the dynamic clock the wait starts again when a preempting clock round
 * moves the rate under it (qingke/delay.hpp). A setup the wait would refuse
 * refuses the request: start() asks the same pointer for its judgement before
 * anything moves, and a setup it would not serve - the STK stopped (no Ticker
 * started yet), a switch in progress, or a setup of a tick period or longer -
 * is answered `spi_rejected`, neither the select nor the D/C moved. That last
 * one is reached on the slow rungs of the ladder alone: 255 us fit the
 * millisecond tick at every HCLK of 256 kHz and above, and at 187.5 kHz, where
 * a tick is 187 cycles and the factor one cycle a microsecond, a setup of 187
 * us or more is refused.
 *
 * THE WAIT JUDGES AGAIN WHEN IT BEGINS, the select low, and only a clock round
 * in between can change the answer. In a cooperative program none lands there
 * (a dispatch runs to its end), and under the preemptive kernel SpiBus answers
 * the round after its own dispatch. An active object that calls start() itself
 * under that kernel and is not among the power manager's voters has neither
 * protection: the round may move SCK under its frames, and where it lands on
 * 187.5 kHz a setup of 187 us or more, judged servable, is refused with the
 * select low - start() releases the select and the D/C and answers
 * `spi_rejected`, nothing clocked. Such an object is named a voter
 * (docs/design/spi-bus.md, "Chip-select setup time is a device parameter");
 * nothing checks it.
 *
 * What this silicon offers that bears on cost, each item used or declined
 * (docs/ch32x035/spi.md holds the inventory with the measurements):
 *
 *  - NO FIFO: one transmit buffer, one shift register, one receive buffer
 *    (figure 16-1). TXE rises "when the data has reached the shift
 *    register" (16.2.2) - a frame written then follows the one shifting
 *    with no gap, "if the TXE flag position bit needs to fill the data
 *    register with data to maintain the complete data flow" - and RXNE at
 *    "the last sample clock edge of the data word". The receive buffer is
 *    ONE frame deep: a frame that completes while the previous one stands
 *    unread sets OVR (16.2.7) and is lost. The transmit buffer's write-ahead
 *    is USED by the transmit-only loop, which writes on TXE and reads
 *    nothing, and DECLINED by the receive loop (SpiHost's comment, the
 *    figures in docs/ch32x035/spi.md).
 *  - 8 or 16 bits (DFF), and the beat of an engine is the frame: DATAR is
 *    sixteen bits. Used.
 *  - SCK = HCLK / 2^(BR+1), /2 to /256 (16.3.1), "up to half of FHCLK"
 *    (16.1), 24 MHz at 48 - the datasheet's table 3-19 ceiling for both
 *    roles. Every bus of this series runs at HCLK, so the rate's
 *    reference is HCLK. Used.
 *  - HSCR.HSRXEN, "read enable in SPI high speed mode (CLK greater than or
 *    equal to 36MHz)", "only valid when the clock is divided by 2" and
 *    "not readable" (16.3.8) - where 16.3.1's note on BR says that with
 *    the bit set "the SCK frequency is FHCLK/(BR+2)". MEASURED: 16.3.1 is
 *    right - with the bit set every code gives HCLK/(BR+2), a second
 *    ladder /2, /3 .. /9 - and a read of HSCR answers zero whatever was
 *    written. The two texts agree at BR = 000 alone, so the host sets the
 *    bit only while the code in force is /2, keeps a copy, and drops it
 *    before any other code is written: a powers-of-two code means the same
 *    rate with the mode asked or not. At /2 a client's answer has no
 *    timing margin without it: table 3-19 gives a client's data valid up
 *    to 25 ns after its shifting edge and the host 5 ns of setup, 30 ns
 *    against the 20.8 ns half period of 24 MHz. MEASURED against the
 *    CH32V006's client in mode 3: without the bit, a 32-frame window on
 *    the engines read one frame's first bit as 1 where the client sent 0
 *    in 29 of 70 windows; with it, none in 28. So
 *    `SpiHost::Config::high_speed_read` is ON by default (applied at /2
 *    alone); the second ladder is declined (docs/ch32x035/spi.md).
 *  - CTLR2.ODEN, open-drain NSS, SCK and MOSI "to support low-voltage SPI
 *    signals" (16.3.2): the one pad class this GPIO has for an SPI - the
 *    port has no speed field and no open-drain output of its own (RM
 *    8.3.1.1) - so it is `SpiHost::Config::open_drain`, written once
 *    (measured: SCK never rises on a wire with no pull-up, NSS returns
 *    through the far end's). It covers the host's three outputs and NOT a
 *    client's MISO, so a client has no pad class at all.
 *  - CRC (16.2.5): two calculators, CRCNEXT after the last frame, CRCERR.
 *    The resource's verbs; a tenure shape with a CRC is born with a
 *    device that checks one.
 *  - BIDIMODE/BIDIOE and RXONLY (16.2.4): the resource's configuration;
 *    the engine is full duplex (a receive-only host clocks for as long as
 *    SPE stands, which no Request can bound), the client's dark listener
 *    is a pad left undriven rather than RXONLY.
 *  - The hardware select (16.2.1): SSOE drives NSS low "when the SPI host
 *    sends output" - measured: low from the host's first frame (not at
 *    SPE), held low between frames, high again only when SPE clears - and
 *    a low NSS on a host without SSOE raises MODF and demotes it (MSTR and
 *    SPE cleared, measured with a second chip's pulse). An SSOE select
 *    spans every transaction from the first frame to the next disable, so
 *    it frames no transaction of the Request's: the engine's select is a
 *    GPIO the Request carries (docs/design/spi-bus.md), and
 *    `claim_nss_pad()` hands the pad over for a program that moves the
 *    resource to a hardware arrangement.
 *  - DMA requests on channels 2 (receive) and 3 (transmit) (RM 9.2.3,
 *    ch32x035/dma_engine.hpp's table): the channel IS the request, so an
 *    engine slot on any other channel is refused at compile time. Used:
 *    `SpiEngine::dma`, one interrupt a request (the receive block's)
 *    and at the wire at every code to /2, where this core's own loops are
 *    not.
 *  - The instruction fetch: the code runs from a flash with two wait
 *    states at 48 MHz behind a prefetch (RM 1.2, 20.3.1), measured at three
 *    to four cycles an instruction in these loops, a taken branch the
 *    dearest - and costing what its address modulo four makes it, so the
 *    polled loops' functions are aligned to the fetch's word - and SRAM
 *    as the faster place. Offered, the program's choice,
 *    for the paths that run once a FRAME: the host's last template
 *    parameter is a placement (util/placement.hpp), `InFlash` by default,
 *    and under `InRam` the two polled loops run from SRAM
 *    (`.fast_text.brio`, copied with .data by the crt) - the transmit-only
 *    loop at the wire at /2. The paths that run once a transaction (start(), the
 *    engines' launch) stay in the flash under either
 *    (docs/ch32x035/spi.md, "The host above the wire").
 *  - Interrupts: TXE, RXNE and the three errors under ERRIE on ONE vector
 *    (table 7-1, entry 33). Declined by the host: a per-frame interrupt
 *    costs more than the frame at /16 and faster (some 225 to 268 cycles
 *    of handler against 128 a byte at /16), so
 *    what does not run in the loop runs on the engines, and the vector is the
 *    client's (SpiClient::isr()).
 *
 * The chapter's two mode numberings disagree, and this file uses neither.
 * Table 16-1 prints CPOL 0/1/1/1 and CPHA 0/0/0/1 for modes 0..3 - a
 * table no numbering produces - and figures 16-2..16-9 number the modes
 * by CPHA first (mode 1 = CPHA 0, CPOL 1; mode 2 = CPHA 1, CPOL 0). The
 * `SpiMode` here is the Motorola numbering every other stratum speaks,
 * mode = CPOL x 2 + CPHA, written into the bits by name.
 *
 * The client's two restrictions are measured, not read. 16.2.3: "If
 * transmitting in slave mode is required, CPOL needs to be set and
 * configured as mode 2 or mode 3"; 16.3.1: LSBFIRST - "LSB is only
 * supported by SPI as host". Measured as a client under a foreign host
 * (test_x035_spi letters r and w): this die receives exact in all four
 * modes and both bit orders, answers exact in all four modes MSb first -
 * the first restriction does not hold here - and LSb first its MISO never
 * moves, in every mode - the second holds, for what a client sends. So
 * SpiClient refuses an answering client LSb first and nothing else
 * (spi_client_answers below).
 *
 * The disable procedure: clearing SPE while a frame shifts cuts it on the
 * wire. `Spi::disable()` waits TXE and then not BSY, each bounded, before
 * it drops the bit. MODF is cleared by a STATR access followed by a CTLR1
 * write with nothing between them (16.2.7, clear_mode_fault()). OVR,
 * which 16.2.7 says falls to a DATAR read followed by a STATR read,
 * falls here at a DATAR read after a STATR load that showed it,
 * the buffer full or empty; a load after the read alone, a zero written to
 * the bit (16.3.3 calls it RW0) and SPE clearing do not clear it (measured,
 * test_x035_spi letter e). The resource keeps both sequences.
 *
 * The pads are a column (afio.hpp, SPI1_RM[1:0]): four columns, of which
 * the QFN20 bonds the first alone (PA4 NSS, PA5 SCK, PA6 MISO, PA7 MOSI).
 * spi1_pins_for(code) is a whole column and init() writes the code. A pad
 * that shares its package pin with another (the datasheet's notes 4 to 7:
 * PA7 with PB0 on the CH32X033F8P6) may be an input and never an output,
 * so a host whose MOSI sits on one does not compile, and a client whose
 * MISO does not either.
 */

#pragma once

#include <stdint.h>

#include <cstddef>
#include <optional>
#include <span>
#include <type_traits>

#include "ch32x035/afio.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/placement.hpp"
#include "util/spi_bus.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// The registers (table 16-2): sixteen bits at a four-byte stride
// =============================================================================

struct SpiRegs {
    volatile uint16_t CTLR1;   ///< 0x00
    uint16_t RESERVED0;
    volatile uint16_t CTLR2;   ///< 0x04
    uint16_t RESERVED1;
    volatile uint16_t STATR;   ///< 0x08
    uint16_t RESERVED2;
    volatile uint16_t DATAR;   ///< 0x0c
    uint16_t RESERVED3;
    volatile uint16_t CRCR;    ///< 0x10 the polynomial
    uint16_t RESERVED4;
    volatile uint16_t RCRCR;   ///< 0x14 receive CRC, read-only
    uint16_t RESERVED5;
    volatile uint16_t TCRCR;   ///< 0x18 transmit CRC, read-only
    uint16_t RESERVED6;
    uint32_t RESERVED7[2];     ///< 0x1c, 0x20 (no register in table 16-2)
    volatile uint16_t HSCR;    ///< 0x24 high-speed control, WRITE-ONLY (16.3.8)
    uint16_t RESERVED8;
};

inline constexpr uint32_t spi1_base = pb2_base + 0x3000;

constexpr uint32_t spi_base_for(uint8_t instance) {
    return instance == 1 ? spi1_base : 0;
}

// CTLR1 (16.3.1)
inline constexpr uint16_t spi_cpha     = 1u << 0;
inline constexpr uint16_t spi_cpol     = 1u << 1;
inline constexpr uint16_t spi_mstr     = 1u << 2;
inline constexpr uint16_t spi_br_mask  = 7u << 3;
inline constexpr uint16_t spi_spe      = 1u << 6;
inline constexpr uint16_t spi_lsbfirst = 1u << 7;
inline constexpr uint16_t spi_ssi      = 1u << 8;
inline constexpr uint16_t spi_ssm      = 1u << 9;
inline constexpr uint16_t spi_rxonly   = 1u << 10;
inline constexpr uint16_t spi_dff      = 1u << 11;
inline constexpr uint16_t spi_crcnext  = 1u << 12;
inline constexpr uint16_t spi_crcen    = 1u << 13;
inline constexpr uint16_t spi_bidioe   = 1u << 14;
inline constexpr uint16_t spi_bidimode = 1u << 15;
// CTLR2 (16.3.2)
inline constexpr uint16_t spi_rxdmaen  = 1u << 0;
inline constexpr uint16_t spi_txdmaen  = 1u << 1;
inline constexpr uint16_t spi_ssoe     = 1u << 2;
inline constexpr uint16_t spi_errie    = 1u << 5;
inline constexpr uint16_t spi_rxneie   = 1u << 6;
inline constexpr uint16_t spi_txeie    = 1u << 7;
inline constexpr uint16_t spi_oden     = 1u << 15;
// STATR (16.3.3)
inline constexpr uint16_t spi_rxne     = 1u << 0;
inline constexpr uint16_t spi_txe      = 1u << 1;
inline constexpr uint16_t spi_crcerr   = 1u << 4;
inline constexpr uint16_t spi_modf     = 1u << 5;
inline constexpr uint16_t spi_ovr      = 1u << 6;
inline constexpr uint16_t spi_bsy      = 1u << 7;
// HSCR (16.3.8)
inline constexpr uint16_t spi_hsrxen   = 1u << 0;

// =============================================================================
// The vocabulary
// =============================================================================

/// The flags STATR raises, as the ISR body hands them back.
struct SpiFlag {
    static constexpr uint32_t rxne = spi_rxne;
    static constexpr uint32_t txe = spi_txe;
    static constexpr uint32_t crc_error = spi_crcerr;
    static constexpr uint32_t mode_fault = spi_modf;
    static constexpr uint32_t overrun = spi_ovr;
    static constexpr uint32_t busy = spi_bsy;
};

/// The four clock modes in the MOTOROLA numbering, mode = CPOL x 2 + CPHA
/// - not table 16-1's, and not figures 16-2..16-9's (the file header).
enum class SpiMode : uint8_t { mode0 = 0, mode1 = 1, mode2 = 2, mode3 = 3 };

constexpr bool spi_mode_cpol(SpiMode m) { return (static_cast<uint8_t>(m) & 2u) != 0u; }
constexpr bool spi_mode_cpha(SpiMode m) { return (static_cast<uint8_t>(m) & 1u) != 0u; }

/// BR[2:0]: HCLK over two to the code plus one (16.3.1, HSRXEN clear).
enum class SpiClock : uint8_t {
    div2 = 0, div4 = 1, div8 = 2, div16 = 3, div32 = 4, div64 = 5, div128 = 6, div256 = 7,
};

constexpr uint32_t spi_sck_hz(uint32_t hclk, SpiClock c) {
    return hclk >> (static_cast<uint8_t>(c) + 1u);
}

/// The coarsest code whose SCK does not exceed `max_hz`; nullopt when
/// even HCLK/256 does - refused, never rounded up.
constexpr std::optional<SpiClock> spi_rate_for(uint32_t hclk, uint32_t max_hz) {
    if (hclk == 0u || max_hz == 0u) {
        return {};
    }
    for (uint8_t code = 0; code < 8u; ++code) {
        if ((hclk >> (code + 1u)) <= max_hz) {
            return static_cast<SpiClock>(code);
        }
    }
    return {};
}

/// DFF: the two frame sizes.
enum class SpiDataSize : uint8_t { bits8 = 0, bits16 = 1 };

constexpr bool spi_frame_is_halfword(SpiDataSize s) { return s == SpiDataSize::bits16; }
constexpr uint8_t spi_data_bits(SpiDataSize s) { return s == SpiDataSize::bits16 ? 16u : 8u; }
constexpr uint16_t spi_frame_mask(SpiDataSize s) { return s == SpiDataSize::bits16 ? 0xFFFFu : 0x00FFu; }

enum class SpiRole : uint8_t { client = 0, host = 1 };

/// The chip select arrangements of 16.2.1: `software` is SSM/SSI (the pad
/// free); `hardware_output` is SSOE, the pad driven low while a host
/// transmits; `hardware_input` is the pad as the select - a client's chip
/// select, and on a host the multi-host input whose low level raises
/// MODF and demotes it.
enum class SpiNss : uint8_t { software, hardware_output, hardware_input };

/// 16.2.4's line arrangements.
enum class SpiDirection : uint8_t {
    full_duplex,       ///< two data lines, both ways
    receive_only,      ///< RXONLY: two lines, the output one released
    half_duplex_out,   ///< BIDIMODE + BIDIOE: one line, transmitting
    half_duplex_in,    ///< BIDIMODE, BIDIOE clear: one line, receiving
};

/// Which pads carry the four signals, and the remap code that puts the
/// peripheral on them (afio.hpp, SPI1_RM[1:0]): init() writes the code. A
/// signal the program does not wire is an invalid Pad.
struct SpiPins {
    Pad sck{};
    Pad mosi{};
    Pad miso{};
    Pad nss{};
    uint8_t remap = 0;
};

/// The pins of remap column `code`, every signal named.
constexpr SpiPins spi1_pins_for(uint8_t code) {
    const SpiPadSet p = afio_spi1_pads(code);
    return SpiPins{.sck = p.sck, .mosi = p.mosi, .miso = p.miso, .nss = p.nss, .remap = code};
}

/// SPI1's default column: SCK PA5, MOSI PA7, MISO PA6, NSS PA4 - the one
/// column the QFN20 bonds.
inline constexpr SpiPins spi1_default_pins = spi1_pins_for(0);

/// Is `p` the column's own pad for that signal, or no pad at all?
constexpr bool spi_pad_of_column(Pad p, Pad column) { return !p.valid() || p == column; }

/// A link: a remap code the field has, SCK named and bonded, every named
/// pad bonded by this package and the column's own (the remap moves a
/// whole column: a pad from another one would carry nothing), no two
/// signals on one pad.
constexpr bool spi_pins_valid(const SpiPins& p) {
    if (p.remap >= afio_spi1_codes || !p.sck.valid()) {
        return false;
    }
    const SpiPadSet col = afio_spi1_pads(p.remap);
    if (!spi_pad_of_column(p.sck, col.sck) || !spi_pad_of_column(p.mosi, col.mosi) ||
        !spi_pad_of_column(p.miso, col.miso) || !spi_pad_of_column(p.nss, col.nss)) {
        return false;
    }
    const Pad pads[] = {p.sck, p.mosi, p.miso, p.nss};
    for (uint8_t i = 0; i < 4u; ++i) {
        if (pads[i].valid() && !pad_bonded(pads[i])) {
            return false;
        }
    }
    return true;
}

/// A whole configuration of the block.
struct SpiConfig {
    SpiRole role = SpiRole::host;
    SpiMode mode = SpiMode::mode0;
    SpiClock clock = SpiClock::div16;
    SpiDataSize bits = SpiDataSize::bits8;
    bool lsb_first = false;
    SpiNss nss = SpiNss::software;
    SpiDirection direction = SpiDirection::full_duplex;
    bool crc = false;
    uint16_t crc_polynomial = 0x0007u;
    bool dma_transmit = false;
    bool dma_receive = false;
    /// CTLR2.ODEN: NSS, SCK and MOSI open drain (16.3.2).
    bool open_drain = false;
    /// HSCR.HSRXEN (16.3.8): a host's high-speed read, /2 only.
    bool high_speed_read = false;
};

/// The refusals the chapter owes: CRC "can only be used in full-duplex
/// mode" (16.3.1), a polynomial of zero computes nothing, a client has no
/// NSS output (SSOE is a host verb), and the high-speed read is a host's
/// and "only valid when the clock is divided by 2" (16.3.8).
constexpr bool spi_config_valid(const SpiConfig& c) {
    if (c.crc && (c.direction != SpiDirection::full_duplex || c.crc_polynomial == 0u)) {
        return false;
    }
    if (c.role == SpiRole::client && c.nss == SpiNss::hardware_output) {
        return false;
    }
    if (c.high_speed_read && (c.role != SpiRole::host || c.clock != SpiClock::div2)) {
        return false;
    }
    return true;
}

/// What CTLR1 holds for a configuration, SPE clear.
constexpr uint16_t spi_ctlr1_of(const SpiConfig& c) {
    uint16_t v = 0;
    if (spi_mode_cpha(c.mode)) { v |= spi_cpha; }
    if (spi_mode_cpol(c.mode)) { v |= spi_cpol; }
    if (c.role == SpiRole::host) { v |= spi_mstr; }
    v |= static_cast<uint16_t>(static_cast<uint16_t>(c.clock) << 3);
    if (c.lsb_first) { v |= spi_lsbfirst; }
    if (c.nss == SpiNss::software) {
        v |= spi_ssm;
        if (c.role == SpiRole::host) { v |= spi_ssi; }   // a client under SSM keeps SSI low (16.2.3)
    }
    if (c.bits == SpiDataSize::bits16) { v |= spi_dff; }
    if (c.crc) { v |= spi_crcen; }
    switch (c.direction) {
        case SpiDirection::full_duplex:     break;
        case SpiDirection::receive_only:    v |= spi_rxonly; break;
        case SpiDirection::half_duplex_out: v |= spi_bidimode | spi_bidioe; break;
        case SpiDirection::half_duplex_in:  v |= spi_bidimode; break;
    }
    return v;
}

/// What CTLR2 holds for a configuration, the interrupt enables clear.
constexpr uint16_t spi_ctlr2_of(const SpiConfig& c) {
    uint16_t v = 0;
    if (c.nss == SpiNss::hardware_output) { v |= spi_ssoe; }
    if (c.dma_transmit) { v |= spi_txdmaen; }
    if (c.dma_receive) { v |= spi_rxdmaen; }
    if (c.open_drain) { v |= spi_oden; }
    return v;
}

// =============================================================================
// The resource
// =============================================================================

/**
 * Spi<n>: the register block and its verbs. `configure()` refuses what
 * spi_config_valid() refuses and writes the control words with SPE clear,
 * HSCR whole (its one bit is write-only, so the resource keeps a copy);
 * `enable()` raises SPE; `disable()` runs the drain procedure. The ISR
 * body returns the raised-and-enabled sources; it consumes nothing.
 */
template <uint8_t n>
struct Spi {
    static_assert(spi_base_for(n) != 0, "brio Spi: this series has SPI1 alone (RM ch. 16)");

    Spi() = delete;

    static constexpr uint8_t number = n;
    /// RM 9.2.3 (ch32x035/dma_engine.hpp's table): the two channels this
    /// instance's requests reach.
    static constexpr uint8_t dma_rx_channel = dma_request_channel(DmaRequest::spi1_rx);
    static constexpr uint8_t dma_tx_channel = dma_request_channel(DmaRequest::spi1_tx);
    static_assert(dma_rx_channel == 2u && dma_tx_channel == 3u,
                  "RM 9.2.3: SPI_RX on channel 2, SPI_TX on channel 3");

    static SpiRegs& regs() { return *reinterpret_cast<SpiRegs*>(spi_base_for(n)); }
    static constexpr Irq irq() { return Irq::spi1; }
    static volatile void* data_address() { return &regs().DATAR; }

    static void bus_clock(bool on) {
        if (on) { Rcc::enable(Bus::pb2, rcc_pb2_spi1); } else { Rcc::disable(Bus::pb2, rcc_pb2_spi1); }
    }
    static bool bus_clock() { return Rcc::enabled(Bus::pb2, rcc_pb2_spi1); }
    /// The RCC reset pulse: every register back to its reset value, HSCR
    /// included - and with it the copy.
    static void reset() {
        (void)Rcc::reset(Bus::pb2, rcc_pb2_spi1);
        hscr_ = 0;
    }

    /// The whole configuration, with SPE clear on the way in (DFF and
    /// CRCEN "can only be written when SPE is 0", 16.3.1). Refused by the
    /// chapter's rules; the interrupt enables are kept as they are.
    static bool configure(const SpiConfig& c) {
        if (!spi_config_valid(c)) {
            return false;
        }
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~spi_spe);
        if (c.crc) {
            regs().CRCR = c.crc_polynomial;
        }
        regs().CTLR1 = spi_ctlr1_of(c);
        regs().CTLR2 = static_cast<uint16_t>((regs().CTLR2 & (spi_txeie | spi_rxneie | spi_errie)) |
                                             spi_ctlr2_of(c));
        high_speed_read_raw(c.high_speed_read);
        return true;
    }

    static void enable() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | spi_spe); }
    static bool enabled() { return (regs().CTLR1 & spi_spe) != 0u; }

    /// The drain-then-disable procedure: the buffer empty (TXE), the
    /// shifter idle (not BSY), then SPE down. Each wait is bounded; false
    /// says one ran out and the bit was dropped regardless.
    static bool disable() {
        bool ok = true;
        if (enabled()) {
            const uint32_t polls = wait_polls();
            ok = wait_until(polls, [] { return txe(); }) && wait_until(polls, [] { return !busy(); });
        }
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~spi_spe);
        return ok;
    }

    // ---- data -------------------------------------------------------------

    /// Write one frame; in 8-bit mode the low byte is the frame.
    static void data(uint16_t v) { regs().DATAR = v; }
    /// Read one frame, which is also what clears RXNE. In 8-bit mode the
    /// high byte reads zero (16.3.4).
    static uint16_t data() { return regs().DATAR; }

    static bool rxne() { return (regs().STATR & spi_rxne) != 0u; }
    static bool txe() { return (regs().STATR & spi_txe) != 0u; }
    static bool busy() { return (regs().STATR & spi_bsy) != 0u; }
    static uint16_t status() { return regs().STATR; }

    /// Throw away what the receive buffer holds and the OVR it raised:
    /// STATR, DATAR, STATR. 16.2.7's sequence is the last two, which alone
    /// leave OVR standing on this die: the flag falls at a DATAR read after a
    /// load that showed it (test_x035_spi letter e).
    static void flush_rx() {
        (void)regs().STATR;
        (void)regs().DATAR;
        (void)regs().STATR;
    }

    // ---- errors (16.2.7) --------------------------------------------------

    static bool overrun() { return (regs().STATR & spi_ovr) != 0u; }
    /// A load that shows the flag, then a DATAR read (flush_rx()).
    static void clear_overrun() { flush_rx(); }
    static bool mode_fault() { return (regs().STATR & spi_modf) != 0u; }
    /// 16.2.7's two steps, "First perform a read or write operation to
    /// R16_SPI1_STATR, and then write R16_SPI1_CTLR1", done strictly - no
    /// other access to the block between them: CTLR1 is read FIRST and the
    /// value kept is what the write puts back (an assignment `CTLR1 =
    /// CTLR1` would load CTLR1 between the steps, which the chapter's
    /// sequence does not provide for). Answers whether the flag went down
    /// rather than promising it (test_x035_spi letter u judges it): this
    /// core posts a store to a peripheral and runs on (qingke/schedule.hpp
    /// measures the same for the PFIC), so a STATR load right behind the
    /// CTLR1 write can complete before the write lands - measured on the
    /// CH32X035F8U6, a read in the next instruction showing the flag
    /// standing in some builds while a write raising SPE, which does not
    /// take while it stands, took right after. So the flag is read up to
    /// eight times, some tens of cycles, past any store still in flight.
    /// MODF has also cleared SPE and MSTR; the caller reconfigures. From
    /// the block's owner; masks nothing, and waits only those reads.
    static bool clear_mode_fault() {
        const uint16_t ctlr1 = static_cast<uint16_t>(regs().CTLR1);
        (void)regs().STATR;
        regs().CTLR1 = ctlr1;
        for (uint8_t k = 0; k < 8u; ++k) {
            if (!mode_fault()) {
                return true;
            }
        }
        return false;
    }
    static bool crc_error() { return (regs().STATR & spi_crcerr) != 0u; }
    /// CRCERR is RW0 (16.3.3): a zero written clears it, a one keeps.
    static void clear_crc_error() { regs().STATR = static_cast<uint16_t>(~spi_crcerr); }

    // ---- CRC (16.2.5) -----------------------------------------------------

    /// Send the transmit CRC after the frame just written: "set
    /// immediately after the last data is written to the data register".
    static void crc_next() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | spi_crcnext); }
    /// Read with BSY clear (16.3.6, 16.3.7).
    static uint16_t rx_crc() { return regs().RCRCR; }
    static uint16_t tx_crc() { return regs().TCRCR; }

    // ---- the chip select, the pads' class, the high-speed read ------------

    /// SSI, for a configuration under SSM: high is "not selected" on a
    /// host (and what keeps it a host), low selects a client.
    static void software_select(bool selected) {
        if (selected) {
            regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~spi_ssi);
        } else {
            regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | spi_ssi);
        }
    }

    /// CTLR2.ODEN: NSS, SCK and MOSI open drain (16.3.2).
    static void open_drain(bool on) {
        if (on) { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 | spi_oden); }
        else { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 & ~spi_oden); }
    }
    static bool open_drain() { return (regs().CTLR2 & spi_oden) != 0u; }

    /// HSCR.HSRXEN, refused (false, nothing written) where 16.3.8 says the
    /// mode is not valid: on a client, and at any code but /2 - read from
    /// CTLR1 as it stands. The register is written whole (its one bit is
    /// write-only, nothing to read-modify-write) and the copy kept.
    static bool high_speed_read(bool on) {
        const uint16_t c1 = regs().CTLR1;
        if (on && ((c1 & spi_mstr) == 0u || (c1 & spi_br_mask) != 0u)) {
            return false;
        }
        high_speed_read_raw(on);
        return true;
    }
    /// The copy of HSRXEN: the bit itself is not readable (16.3.8).
    static bool high_speed_read() { return (hscr_ & spi_hsrxen) != 0u; }
    /// HSCR as a read answers - what the "not readable" means on this die
    /// is a measurement (test_x035_spi letter a), never a decision.
    static uint16_t hscr_register() { return regs().HSCR; }
    /// The store itself, unchecked: for the suite that measures what
    /// 16.3.1 and 16.3.8 disagree on, and for the host engine, which
    /// calls it only at /2.
    static void high_speed_read_raw(bool on) {
        hscr_ = on ? spi_hsrxen : uint16_t{0};
        regs().HSCR = hscr_;
    }

    static void dma_requests(bool tx, bool rx) {
        uint16_t v = static_cast<uint16_t>(regs().CTLR2 & ~(spi_txdmaen | spi_rxdmaen));
        if (tx) { v |= spi_txdmaen; }
        if (rx) { v |= spi_rxdmaen; }
        regs().CTLR2 = v;
    }

    /// The word a host on the engines raises around a block and drops at its
    /// end: the two DMA requests and ERRIE in ONE store, ERRIE up with the
    /// transmit request. A receive channel starved past a frame's time loses
    /// that frame to OVR (16.2.7) and the block's count can then never reach
    /// zero; ERRIE is what carries the overrun to the instance's vector. It
    /// rises with the transmit request because that request is what starts
    /// the clock: before it no frame moves and none can be lost, and a guard
    /// raised with the receive request alone would let a flag end the block
    /// while its transmit side is still being started.
    static void engine_requests(bool tx, bool rx) {
        uint16_t v = static_cast<uint16_t>(regs().CTLR2 & ~(spi_txdmaen | spi_rxdmaen | spi_errie));
        if (tx) { v |= spi_txdmaen | spi_errie; }
        if (rx) { v |= spi_rxdmaen; }
        regs().CTLR2 = v;
    }

    // ---- interrupts -------------------------------------------------------

    static void rxne_interrupt(bool on) { interrupt(spi_rxneie, on); }
    static void txe_interrupt(bool on) { interrupt(spi_txeie, on); }
    static void error_interrupt(bool on) { interrupt(spi_errie, on); }

    /// The raised sources that are enabled: RXNE and TXE under their own
    /// enables, the three errors under ERRIE (16.2.8). Nothing is cleared.
    [[gnu::always_inline]] static uint32_t isr() {
        const uint16_t st = regs().STATR;
        const uint16_t en = regs().CTLR2;
        uint32_t up = 0;
        if ((en & spi_rxneie) != 0u && (st & spi_rxne) != 0u) { up |= SpiFlag::rxne; }
        if ((en & spi_txeie) != 0u && (st & spi_txe) != 0u) { up |= SpiFlag::txe; }
        if ((en & spi_errie) != 0u) {
            up |= st & (spi_crcerr | spi_modf | spi_ovr);
        }
        return up;
    }

private:
    static void interrupt(uint16_t bit, bool on) {
        if (on) { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 | bit); }
        else { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 & ~bit); }
    }

    /// The bound of each of the drain's two waits, in polls of the flag. A poll
    /// is a load, a test, a count and two branches, five instructions, so at
    /// least four cycles of HCLK on any placement (the transaction's, measured at
    /// 9 to 25 cycles: take_budget()).
    /// As a host (MSTR) the wire's longest frame is 16 bits at /256, 4096
    /// cycles; a drain waits out at most two (the one in the buffer, the one in
    /// the shifter), so 8192 cycles are 2048 polls, and 256 polls for the block's
    /// own latency. As a client the clock is the far host's, which this chip
    /// does not know: 2^18 polls, at least 2^20 cycles (some 22 ms at 48 MHz). A
    /// handler landing in the wait costs time and no polls, so it only lengthens
    /// the wait.
    static constexpr uint32_t host_wait_polls = 2u * 4096u / 4u + 256u;
    static constexpr uint32_t client_wait_polls = 1UL << 18;
    static uint32_t wait_polls() {
        return (regs().CTLR1 & spi_mstr) != 0u ? host_wait_polls : client_wait_polls;
    }

    /// A bounded wait: true when the condition came, false when `polls` of it
    /// went by first - a bus whose clock never runs must not hang the kernel.
    template <typename Pred>
    static bool wait_until(uint32_t polls, Pred pred) {
        for (uint32_t spins = polls; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

    /// HSCR as last written (the bit is write-only).
    static inline uint16_t hscr_ = 0;
};

// =============================================================================
// The host engine
// =============================================================================

/// A DMA block the engines could not finish (a transfer error on either
/// channel): the engine's own status code, in the range
/// util/bus_master.hpp leaves to engines.
inline constexpr uint8_t spi_dma_fault = bus_engine_status;
// The two other codes this host answers are the vocabulary's
// (util/spi_bus.hpp): spi_rejected, a request naming SpiEngine::dma on a host
// with no engines or one they cannot carry, nothing on the wire; spi_stalled, a polled flag that never
// came within the transaction's budget - a clock that stopped, a block
// that is dead; the select is released, then the block reset and reconfigured
// inside start(), and the next request starts on a clean block.

/**
 * SpiHost<n, pins, TxEngine, RxEngine, Placement>
 *
 * The engine SpiBus (util/spi_bus.hpp = BusMaster) drives. Its start(),
 * called by the bus active object or by a program that owns the bus,
 * asserts the request's own chip select around the
 * transaction, a command phase goes out with D/C low and a data phase
 * with it high, the data phase has an optional out buffer (null = 0xFF
 * dummies) and an optional in buffer (null = the frames read back are
 * discarded), and every buffer
 * is lent until the reply lands. The mode, rate and frame size travel per
 * request; the bit order and the pads' class are the wire's.
 *
 *   using Bus = brio::SpiHost<1, brio::spi1_default_pins,     // PA5 SCK, PA7 MOSI, PA6 MISO
 *                             brio::DmaTxEngine<3, uint8_t>, brio::DmaRxEngine<2, uint8_t>>;
 *   using Spi = brio::SpiBus<Bus, P, 4, brio::BusPassThrough,
 *                            brio::ticks_from_ms<P>(20)>;   // the arbiter, in the Tenuto
 *   using Cs = brio::Pin<'A', 4>;
 *   Bus::init(clock, 8'000'000);                  // after the clock task; a ceiling for the bus
 *   Cs::output(true);
 *
 *   Bus::Request r{};
 *   r.cs = Cs::ref();
 *   r.cmd = brio::lend<brio::Lease::reply>(cmd);  r.cmd_len = 1;
 *   r.tx = brio::lend<brio::Lease::reply>(pixels); r.len = 64;
 *   r.clock = brio::SpiClock::div8;               // 6 MHz at 48
 *   r.mode = brio::SpiMode::mode0;
 *   r.reply = brio::reply_to<Display, brio::SpiDone>();
 *   r.engine = brio::SpiEngine::dma;
 *   brio::post<Spi>(r);                           // the command in the loop, the pixels on the engines
 *
 *   BRIO_CH32_VECTOR(dma1_channel2_handler) {
 *       if (Bus::dma_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
 *   }
 *   BRIO_CH32_VECTOR(dma1_channel3_handler) {
 *       if (Bus::dma_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
 *   }
 *   BRIO_CH32_VECTOR(spi1_handler) {              // a frame the engines lost
 *       if (Bus::error_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
 *   }
 *
 * The Request is lent for the call (util/bus_master.hpp): start() reads it
 * through the reference, and one that goes to the engines has what its tenure
 * needs - the two pins - copied as word stores into the host's tenure record.
 * Nothing in the Request is padding.
 *
 * The two engines (docs/design/spi-bus.md, "Two ways to run a request"):
 *
 *  - `SpiEngine::polled`: the loops below inside start(), at any length, on a
 *    host with engines or without: it never touches a channel and depends on
 *    no interrupt vector.
 *  - `SpiEngine::dma`: the DMA engines, at any length, start() returning false
 *    and dma_isr() ending the transaction. With no engines bound the request
 *    is refused: start() answers true at once with spi_rejected in status(),
 *    before it touches the block, the select or the D/C, so nothing reaches
 *    the wire; `has_dma` says so at compile time. An empty request completes
 *    on the spot, spi_ok. What the engines cannot carry is refused the same
 *    way, spi_rejected before anything is touched (engines_carry() below). A
 *    command phase followed by a data phase runs in the transmit-only loop
 *    inside start(), D/C low, then D/C high and the data phase on the engines:
 *    a command is short by nature, and a block of its own would cost a second
 *    launch and a second interrupt. A stall in that loop ends the request
 *    there: start() true, spi_stalled, the select released, the block reset. A
 *    command with no data phase rides the engines as the whole request, and
 *    its end raises D/C.
 *
 * The polled loops, from 16.2.2. A phase whose answers nobody wants (the
 * command phase, a write with no in buffer) runs the transmit-only loop: a
 * frame written whenever TXE says the buffer is free - a whole frame time
 * before the shifter needs it, so the clock never pauses and an interrupt
 * only pauses the stream - the answers left to overrun the receive buffer,
 * harmless to the transmit side (16.2.7), and cleared at the tail by the
 * DATAR read after the STATR load in which, TXE and then BSY having said the
 * last frame is out, the receive buffer shows that frame landed (its OVR, or
 * a lone frame's RXNE: BSY falls a few cycles before it on this die), one
 * STATR load behind it for 16.2.7's own order.
 * A phase with an in buffer runs the receive loop, ONE frame in flight at
 * every rate: write k, wait RXNE, read k and write k + 1 in the next
 * instruction. This host owns the clock, and the clock waits for the read:
 * a handler or a preemption of any length is a gap on the bus, never a lost
 * frame, so the loop tests no OVR. Writing frame k + 1 ahead into the
 * transmit buffer is what the silicon offers and this loop DECLINES: it
 * would keep the bus busy through the turn, and the one-deep receive buffer
 * (16.2.7) would then lose a frame to any handler longer than a frame.
 * The price, letter b's spi.frame table at 48 MHz: from the flash 16 to 44
 * cycles a frame over the wire, from SRAM 8 to 18, at every rate and in both
 * CPHA modes; a read that wants the wire names the engines
 * (docs/ch32x035/spi.md). Both loops are specialized by frame width and spend
 * one bounded budget for the whole transaction.
 *
 * The engine slots: `DmaTxEngine<3, Elem>` and `DmaRxEngine<2, Elem>`,
 * both or neither (ch32x035/dma.hpp), on the two channels RM 9.2.3 wires
 * to this instance and no others. A block is full duplex and its
 * completion is the receive block's - every frame that came back was
 * clocked out first, so the transmit block has ended when the receive
 * block ends - and the transmit engine is armed for its errors alone: one
 * interrupt a block. The beat is the frame: engines of uint16_t move
 * a 16-bit request in half-word beats when its buffers sit on a
 * half-word boundary (RM 9.3.6: a wide access ignores the low address
 * bits), engines of uint8_t serve the 8-bit requests alone. A request naming
 * the engines that they cannot carry so - 16-bit frames from an odd address,
 * or over engines of uint8_t - is refused: running it in the loop would hold
 * the core for the whole wire behind a request that said not to.
 *
 * The requests are raised around the engines and nowhere else: a request a
 * channel has not taken is held by this controller (measured on this part,
 * docs/ch32x035/dma.md), so RXDMAEN goes up only once the receive channel
 * is enabled, TXDMAEN only once the transmit one is, and both come down
 * at the block's end.
 *
 * Frames in a byte buffer: one byte per 8-bit frame, two bytes low-first
 * per 16-bit frame - one half-word in memory, which is what an engine's
 * beat moves.
 */
template <uint8_t n, SpiPins pins = spi1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
class SpiHost {
    using S = Spi<n>;
    /// The requests the engines serve, the owners they claim their channels
    /// for (dma_engine.hpp's file header).
    using TxOwner = DmaOwner<DmaPeriph::spi, n, DmaSignal::tx>;
    using RxOwner = DmaOwner<DmaPeriph::spi, n, DmaSignal::rx>;

    static_assert(HotPlacement<Placement, Ch32x035Platform<>>,
                  "brio SpiHost: the placement is util/placement.hpp's InFlash (the default) or InRam");

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine "
                  "from ch32x035/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio SpiHost: name both DMA engines or neither - the data phase is "
                  "full-duplex and its completion is the RECEIVE block's");
    static_assert([] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) <= 2u && sizeof(typename RxEngine::element) <= 2u;
        } else {
            return true;
        }
    }(), "brio SpiHost: DATAR is sixteen bits - the engines' widest beat is uint8_t or uint16_t");
    static_assert(dma_engines_distinct<TxEngine, RxEngine>(),
                  "brio SpiHost: the two engines must ride two different DMA channels");
    static_assert(dma_engine_channel<TxEngine>() == 0u ||
                      (dma_engine_channel<TxEngine>() == S::dma_tx_channel &&
                       dma_engine_channel<RxEngine>() == S::dma_rx_channel),
                  "brio SpiHost: on this series the channel IS the request (RM 9.2.3) - SPI1 "
                  "transmits on DMA channel 3 and receives on channel 2, and an engine on any "
                  "other channel would wait for a request that never comes");
    static_assert(spi_pins_valid(pins),
                  "brio SpiHost: these SPI pads are not a link - SCK is required, every pad must "
                  "be its column's own (afio.hpp, SPI1_RM) and bonded by this part");
    static_assert(pins.mosi.valid(),
                  "brio SpiHost: a host needs SCK and MOSI; MISO is optional only for a "
                  "write-only bus");
    static_assert(pad_can_drive(pins.sck) && pad_can_drive(pins.mosi),
                  "brio SpiHost: the host DRIVES SCK and MOSI, and this part shares one of those "
                  "pads' package pin with another pad - the datasheet forbids it as an output "
                  "(table 2-1, notes 4 to 7; parts/<part>.hpp's port_twinned)");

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
    /// Can this host run a request naming the engines? The contract's name for
    /// has_engines (docs/design/spi-bus.md): false refuses every request
    /// naming SpiEngine::dma, so a program that posts one asserts it -
    /// `static_assert(Bus::has_dma)`.
    static constexpr bool has_dma = has_engines;

    /// The transaction descriptor. The field names are the contract (the
    /// same on every stratum, filled by name); the order is this host's: the
    /// pads, the buffers and the lengths, then one word holding the setup time
    /// and the three fields apply() compares, then the reply - no padding
    /// anywhere.
    struct Request {
        PinRef cs;   ///< asserted low around the transaction
        PinRef dc;   ///< display D/C line; null = no such pin
        /// Phase 1, sent with DC low; lent until the reply lands.
        Borrowed<const uint8_t, Lease::reply> cmd;
        /// Phase 2 out, null = 0xFF dummies; lent until the reply lands.
        Borrowed<const uint8_t, Lease::reply> tx;
        /// Phase 2 in, null = discard; lent until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint16_t len;      ///< phase 2 length, in FRAMES
        uint8_t cmd_len;   ///< in FRAMES
        /// The engine that runs it (SpiEngine, util/spi_bus.hpp): polled, the
        /// loops inside start(); dma, the DMA engines, dma_isr() ending it -
        /// refused (spi_rejected) on a host with none (has_dma) and when they
        /// cannot carry it (the class comment).
        SpiEngine engine = SpiEngine::polled;
        /// Microseconds between the CS assertion and the first clock;
        /// spent spinning in start(), main context; 0 = none.
        uint8_t cs_setup_us = 0;
        /// Per-transaction bus configuration; the engine reprograms the
        /// block only when something changed.
        SpiClock clock = SpiClock::div16;
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        ReplyTo<SpiDone> reply;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 40u, "the Request is forty bytes with no padding on this ABI");
    static_assert(offsetof(Request, cmd) == 16u && offsetof(Request, rx) == 24u && offsetof(Request, len) == 28u &&
                      offsetof(Request, engine) == 31u && offsetof(Request, cs_setup_us) == 32u &&
                      offsetof(Request, clock) == 33u && offsetof(Request, mode) == 34u &&
                      offsetof(Request, bits) == 35u && offsetof(Request, reply) == 36u,
                  "the configuration is the Request's ninth word, one load (request_key())");

    /// What the bus is beyond the clock it runs from - written once by
    /// init(), never per transaction, because they are properties of the
    /// wire: the SCK ceiling; the pads' one class (ODEN: NSS, SCK and MOSI
    /// open drain, for a bus that carries its own pull-ups - this GPIO has
    /// no speed field, so this is the only choice the pads offer); and the
    /// high-speed read, HSRXEN, applied while the code in force is /2 and
    /// at no other (the file header).
    struct Config {
        uint32_t max_sck_hz = 0;   ///< the ceiling; 0 = none
        bool open_drain = false;
        bool high_speed_read = true;   ///< HSRXEN at /2: on, the file header
    };

    /// Is the host's per-frame path placed in SRAM (the file header)?
    static constexpr bool placed_in_ram = std::is_same_v<Placement, InRam>;

    // ---- lifecycle ----------------------------------------------------------

    /// Bring the instance up as a host: gate, reset, the column, the
    /// configuration, the engines' binding, the pads. A setup verb, main(),
    /// after the clock task and before interrupts are enabled globally;
    /// waits for nothing. `clock` is the app's Clock tag, the one truth of
    /// HCLK - which BR divides, this series having no bus prescaler; the
    /// ceiling and the chip-select setup timing are computed from the rate
    /// its type claims. False when the ceiling cannot be produced at this
    /// clock or the boot configuration is refused. With engines the
    /// instance's PFIC line is enabled for error_isr() (nothing of the block
    /// is armed under it until a block's ERRIE), and the two channels'
    /// vectors and SPI1's are the program's to bind (unbound, the crt's
    /// default_handler spins at the first lost frame, and `brio check`
    /// judges every image for it); with none it is left disabled.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(clock_follows<Clock, SpiHost>(),
                      "this SpiHost is initialized with a DynamicClock that does not list it "
                      "among its Users: its SCK ceiling would go stale, and its transfers would "
                      "run, across a clock change");
        wait_ = &delay_bound<Clock>;   // the select's setup, on this clock's own record
        Pfic::disable(S::irq());
        ceiling_hz_ = cfg.max_sck_hz;
        open_drain_ = cfg.open_drain;
        high_speed_ = cfg.high_speed_read;
        commit(clock_hz(clock));
        if (cfg.max_sck_hz != 0u && !ceiling_) {
            return false;   // not even HCLK/256 honours it
        }
        S::bus_clock(true);
        S::reset();
        Afio::remap(Remap::spi1, pins.remap);
        applied_ = boot_config();
        if (!S::configure(applied_)) {
            return false;
        }
        status_ = spi_ok;
        if constexpr (has_engines) {
            reset_owed_ = false;   // the reset above has paid it
            dma_active_ = false;   // the channels are stopped below: nothing is in flight
            // The receive side at very_high, the transmit at high
            // (docs/design/dma.md): the receive half of DATAR holds one
            // frame, and a starved receive channel loses the next under OVR
            // (16.2.7); a starved transmit channel only stops the host's
            // clock between two frames. The transmit engine is armed for
            // its errors alone - the receive block's end is the transaction's.
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)>
                vector_need_tx{};   // util/vector_need.hpp
            TxEngine::template arm<TxOwner>(S::data_address(), TxEngine::flag_error, DmaPriority::high);
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)>
                vector_need_rx{};   // util/vector_need.hpp
            RxEngine::template arm<RxOwner>(S::data_address(), DmaPriority::very_high);
            // The line error_isr() is bound on: nothing of the block's is
            // enabled under it until a block's ERRIE (engine_requests()).
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
                vector_need{};   // util/vector_need.hpp
            Pfic::enable(S::irq());
        }
        // The pads go to the peripheral only now, with the registers
        // already holding the idle polarity: a pad handed over first would
        // park undriven on the bus, and a client watching SCK cannot tell
        // a glitch from an edge. SPE is raised last.
        SckPin::function();
        MosiPin::function();
        if constexpr (pins.miso.valid()) {
            MisoPin::input();   // table 8-4: floating or pulled-up input
        }
        // The NSS pad is not claimed: the boot configuration is SSM/SSI and
        // 16.2.1 leaves the pad free under it - the engine's select is a
        // GPIO the Request carries. claim_nss_pad() is for a program that
        // moves the resource to a hardware arrangement.
        enable_applied();
        S::flush_rx();
        return true;
    }
    template <typename Clock>
    static bool init(Clock clock, uint32_t max_sck_hz = 0) {
        return init(clock, Config{.max_sck_hz = max_sck_hz});
    }

    /// HCLK changed (a DynamicClock's commit). A Request's `clock` is a
    /// division of HCLK and scales by itself; the ceiling is recomputed.
    /// The select's setup reads the clock when it runs and keeps nothing. The
    /// bus must be idle.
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
        hclk_hz_ = hz;
        ceiling_ = ceiling_hz_ != 0u ? spi_rate_for(hz, ceiling_hz_) : std::optional<SpiClock>{};
        // A slower rate is a LARGER code, so the ceiling clamps codes from
        // below; code 0 as the floor clamps nothing ("no ceiling").
        floor_code_ = ceiling_ ? static_cast<uint8_t>(*ceiling_) : 0u;
        // A new ceiling may clamp the last request's clock to another
        // code: the next request is folded and compared again.
        request_key_ = 0xFFFF'FFFFu;
    }

    static std::optional<SpiClock> clock_for(uint32_t hz) { return spi_rate_for(hclk_hz_, hz); }
    static uint32_t sck_hz(SpiClock c) { return spi_sck_hz(hclk_hz_, clamp(c)); }
    static uint32_t max_sck_hz() { return ceiling_hz_; }
    static std::optional<SpiClock> ceiling_clock() { return ceiling_; }
    static uint32_t reference_hz() { return hclk_hz_; }
    static bool open_drain() { return open_drain_; }
    /// Is the high-speed read asked for /2 (Config)? The bit itself is on
    /// only while /2 is in force: Spi::high_speed_read() is its copy.
    static bool high_speed_read() { return high_speed_; }

    /// Put the peripheral at this mode, rate and frame size now, moving no
    /// data - for a caller that frames the select window itself (Request.cs
    /// null). A mode change is a CPOL flip on the wire and a selected
    /// client counts it as an edge: prime first, then select. For the same
    /// reason it pays a reset a transfer error left owed, which can move the
    /// SCK pad in modes 2 and 3 and must not wait for a start() under a
    /// select the host does not know of.
    static void prime(SpiMode m, SpiClock c, SpiDataSize bits = SpiDataSize::bits8) {
        if constexpr (has_dma) {
            if (reset_owed_) {
                (void)reset_block();
            }
        }
        Request r{};
        r.clock = c;
        r.mode = m;
        r.bits = bits;
        apply(r, clamp(c));
    }

    /// The bus's bit order (LSBFIRST): a property of the wire, applied
    /// once, not a per-request field. The bus must be idle.
    static bool bit_order(bool lsb_first) {
        if (applied_.lsb_first == lsb_first) {
            return true;
        }
        applied_.lsb_first = lsb_first;
        (void)S::disable();
        const bool ok = S::configure(applied_);
        enable_applied();
        return ok;
    }
    static bool lsb_first() { return applied_.lsb_first; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a transaction (SpiBus calls it from main context) on the engine it
    /// names. True when it ended inside the call: a polled request, an empty
    /// one, a refused one (spi_rejected, nothing touched: what the engines
    /// cannot carry, a setup the wait would refuse), a command loop that
    /// stalled. False when the engines have it and dma_isr() will end it, a
    /// TransferDone following - util/bus_master.hpp's engine contract.
    /// spi_stalled in status() when a polled transaction's count of polls
    /// is spent (take_budget()): the D/C and the select released, then the block
    /// reset and reconfigured here. A request over a transfer of this host's
    /// own still on the engines is refused first, spi_rejected with nothing
    /// touched - the one busy check, its refusal in the returned SpiStart alone
    /// (util/spi_bus.hpp). Every request that moved the select ends
    /// with the D/C and the select high, whatever its status. The first thing
    /// a request that moves something does on a host with engines is the reset
    /// a transfer error left owed; a refused or an empty one leaves it owed.
    static SpiStart start(const Request& r) {
        // THE ONE BUSY CHECK (docs/design/spi-bus.md, "One busy check, before
        // anything moves"): this host's own transfer still on the engines refuses
        // the request, whichever engine it names, before the block, the select or
        // the D/C moves - one load and a branch, on a host with engines. The
        // refusal is the returned value alone: status() is the word the running
        // transfer's interrupt writes, and a refusal stored there could be
        // overwritten before the caller read it (util/spi_bus.hpp's SpiStart).
        if constexpr (has_dma) {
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
        if constexpr (!has_dma) {
            if (r.engine == SpiEngine::dma) {
                // SpiEngine::dma is DMA, and this host has no engines: refused
                // before the block, the select or the D/C is touched, so
                // nothing reaches the wire.
                status_ = spi_rejected;
                return true;
            }
        }
        status_ = spi_ok;
        if (r.cmd_len == 0u && r.len == 0u) {
            return true;
        }
        // A setup the bound wait would refuse refuses the request, before
        // anything moves (the class comment, "The select's setup").
        if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, false)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        if constexpr (has_dma) {
            if (r.engine == SpiEngine::dma) {
                return start_engines(r);
            }
        }
        pay_reset();
        const SpiClock code = clamp(r.clock);
        if (!open_window(r, code)) [[unlikely]] {
            return setup_refused(r);
        }
        uint32_t budget = polled_budget(static_cast<uint32_t>(r.cmd_len) + r.len);
        bool ok = true;
        if (r.cmd_len != 0u) {
            ok = poll_write_phase(r.bits, r.cmd.get(), r.cmd_len, budget);
        }
        r.dc.set();
        if (ok && r.len != 0u) {
            if (r.rx.get() == nullptr) {
                ok = poll_write_phase(r.bits, r.tx.get(), r.len, budget);
            } else {
                ok = poll_duplex_phase(r.bits, r.tx.get(), r.rx.get(), r.len, budget);
            }
        }
        r.cs.set();
        if (!ok) {
            stalled();
        }
        return true;
    }

    /// The DMA channels' interrupt body - call from BOTH channels' vectors
    /// (one vector a channel here), and from nowhere else. The receive
    /// channel's completion ends the transaction, D/C raised and the select
    /// released. A transfer error on either channel ends it
    /// with spi_dma_fault: requests down, channels put away, select released,
    /// and the block's reset left to the next request that moves something,
    /// or to prime() - this body waits for nothing and resets nothing. INTFR is read once for both. Compiles away
    /// on an engineless host. True when the transaction just completed: the
    /// edge the program's glue posts TransferDone{status()} on.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint32_t intfr = RxEngine::block_flags();
            const uint8_t tx = TxEngine::service(intfr);
            if ((tx & TxEngine::flag_error) != 0u && dma_active_) {
                finish_dma(spi_dma_fault);
                return true;
            }
            const uint8_t rx = RxEngine::service(intfr);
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

    /// SPI1'S OWN VECTOR'S BODY, a host with engines - call it from
    /// spi1_handler, the program's binding, and from nowhere else. One failure
    /// of a block ends neither channel: a receive channel starved past a
    /// frame's time - by a channel at its own level on a lower number, such as
    /// an unpaced copy, or by a core reading a peripheral back to back - has
    /// the next frame land on the unread one, OVR (16.2.7), that frame lost,
    /// and its count can then never reach zero. So a host on the engines
    /// raises ERRIE with the two requests for the block's whole tenure, its
    /// init() enables the instance's line, and this body ends such a block
    /// with spi_dma_fault: requests and ERRIE down, the channels put away, the
    /// select released and the reset owed, as a transfer error leaves it. A mode
    /// fault ends the block the same way: MODF takes SPE and MSTR away (a
    /// program moved the host to a hardware select and another device drove
    /// it), and no frame will come for the receive count. The guard stays
    /// armed for every block whatever else stands: the host's blocks run with
    /// CRCEN off and raise no CRC error, so a CRCERR a program left standing
    /// from its own use of the resource is cleared here (a zero written to it,
    /// the flag's one clear) and ERRIE kept, and an entry with no block on the
    /// engines drops ERRIE, there being nothing to guard. Masks nothing; one
    /// load of STATR and at most one store. True when the transaction just
    /// ended: the edge the glue posts TransferDone{status()} on. Compiles away
    /// on an engineless host. (The engines' cause and its finding:
    /// docs/ch32vx03/spi.md, the same controller design; this part's own
    /// letter is listed in its spi.md.)
    [[gnu::always_inline]] static bool error_isr() {
        if constexpr (has_dma) {
            const uint16_t st = S::status();
            if (dma_active_) {
                if ((st & (spi_ovr | spi_modf)) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((st & spi_crcerr) != 0u) {
                    S::clear_crc_error();   // rc_w0: the one write that clears it
                }
            } else {
                S::error_interrupt(false);   // no block on the engines: nothing to guard
            }
        }
        return false;
    }

    /// The engine's completion status, for the TransferDone payload: read
    /// in the vector right after dma_isr() answered true, or after a
    /// start() that answered true.
    static uint8_t status() { return status_; }

    /// Put the engine back where start() is legal, whatever it was doing
    /// (the verb a timed SpiBus calls on a transaction that never answered,
    /// and a program's that decides a request on the engines is lost; after
    /// spi_stalled and spi_dma_fault nothing needs it, the host has seen to
    /// the block): the D/C and the select released first, the engines put
    /// away, the drain, the block reset and reconfigured to the applied
    /// state. Main
    /// context, with no other request in flight; its answer spends up to two
    /// bounded waits on a dead block with SPE up. False when one ran out.
    static bool recover() {
        tenure_.dc.set();
        tenure_.cs.set();
        if constexpr (has_dma) {
            S::engine_requests(false, false);
            (void)TxEngine::abandon();
            RxEngine::stop();   // the binding stands: the next start() needs no arm()
        }
        dma_active_ = false;
        const bool ok = S::disable();
        const bool cfg = reset_block();
        return ok && cfg;
    }

    /// The block handed back: the engines stopped, the drain, the gate
    /// closed, the pads floating. No reset: the next init() starts from the
    /// block's reset line, before it configures and before it arms a
    /// channel (docs/design/dma.md's release contract: a raised request is
    /// held by this controller until the channel takes it or the block's
    /// reset line is pulsed, and with one owner a channel only this host
    /// meets it again). Main context, with no request in flight.
    static void release() {
        if constexpr (has_engines) {
            TxEngine::stop();
            RxEngine::stop();
            reset_owed_ = false;
        }
        Pfic::disable(S::irq());
        (void)S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        if constexpr (pins.miso.valid()) {
            MisoPin::release();
        }
    }

    /// Hand the NSS pad to the peripheral - an alternate output for SSOE
    /// (`hardware_output`), a pulled-up input for the multi-host
    /// arrangement (`hardware_input`) - or take it back, a floating input.
    /// Only for a program that has moved the resource to a hardware
    /// arrangement; the engine's own transactions never use it.
    template <SpiNss as = SpiNss::hardware_output>
    static void claim_nss_pad(bool on) {
        static_assert(as != SpiNss::software, "brio SpiHost: a software select has no pad to claim");
        static_assert(pins.nss.valid(), "brio SpiHost: these pins name no NSS pad");
        static_assert(as != SpiNss::hardware_output || pad_can_drive(pins.nss),
                      "brio SpiHost: SSOE DRIVES the NSS pad, and this part shares its package pin "
                      "with another pad (table 2-1, notes 4 to 7)");
        if (!on) {
            NssPin::release();
        } else if constexpr (as == SpiNss::hardware_output) {
            NssPin::function();
        } else {
            (void)NssPin::input(PinPull::up);
        }
    }

private:
    /// What dma_isr() and recover() read after start() has returned: the
    /// request's two pads, copied by start_engines() as word loads and stores.
    struct Tenure {
        PinRef cs;
        PinRef dc;
    };

    /// The configuration, D/C for the first phase, the select and its setup
    /// time. No flush of the receive buffer here: every path leaves it empty
    /// at its end, and the reset behind a stall or a transfer error, init() and
    /// recover() flush what a reset left.
    /// False when the bound wait refused the setup after the select fell (the
    /// class comment, "The select's setup", says who reaches it), with nothing
    /// clocked: setup_refused() is the caller's next step.
    [[gnu::always_inline]] static bool open_window(const Request& r, SpiClock code) {
        apply(r, code);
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

    /// The reset a transfer error left to the next request that moves
    /// something (finish_dma()): one load and a branch on a host with engines,
    /// nothing on one without.
    [[gnu::always_inline]] static void pay_reset() {
        if constexpr (has_dma) {
            if (reset_owed_) [[unlikely]] {
                (void)reset_block();
            }
        }
    }

    // ---- the polled loops ---------------------------------------------------

    template <typename T>
    [[gnu::always_inline]] static uint32_t load_frame(const uint8_t* p) {
        if constexpr (sizeof(T) == 2u) {
            return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8);
        } else {
            return p[0];
        }
    }
    template <typename T>
    [[gnu::always_inline]] static void store_frame(uint8_t* p, uint32_t v) {
        p[0] = static_cast<uint8_t>(v);
        if constexpr (sizeof(T) == 2u) {
            p[1] = static_cast<uint8_t>(v >> 8);
        }
    }

    /// THE POLLED BUDGET, one count of polls for the whole transaction, derived
    /// from the clocks when a rate is applied (take_budget(), from enable_applied()
    /// and reconfigure()) and kept as a shift, so a request pays one shift of its
    /// frames. A frame is 2^(code + 4) HCLK cycles at 8 bits and twice that at 16
    /// (BR divides HCLK, 16.3.1: the same at every HCLK). The budget is twice the
    /// request's frames in cycles, in polls of at least four cycles each, so
    /// shift = (code + 4 + DFF) + 1 - 2, plus 256 polls for the block's latency. A
    /// poll is a load, a test, a count and two branches, five instructions in the
    /// listing, so at least four cycles on any placement (measured by test_x035_spi
    /// letter f: 8.9 to 10.6 cycles from SRAM, 17.3 to 25.4 from the flash). So the
    /// budget never runs out before the wire has had twice its own time, and a
    /// handler landing in a wait costs time and no polls. A block that never moves
    /// ends after those polls: 16 frames of 8 bits at /16 are 1280, some 12 000 to
    /// 34 000 cycles at those costs. The largest figure fits a word: 65 790 frames at
    /// shift 11.
    static void take_budget() {
        const uint32_t code = (static_cast<uint32_t>(ctlr1_) & spi_br_mask) >> 3;
        budget_shift_ = static_cast<uint8_t>(code + 3u + ((ctlr1_ & spi_dff) != 0u ? 1u : 0u));
    }
    [[gnu::always_inline]] static uint32_t polled_budget(uint32_t frames) {
        return (frames << budget_shift_) + 256u;
    }

    /// The loops' four specializations, each one function of the host's
    /// placement (the file header): the trampoline's instance for that
    /// specialization's lambda, the loop flattened into it. Aligned to the
    /// FETCH'S WORD: from the flash a loop's cost is a function of its
    /// address modulo four, and no other bit of the address moves it - the
    /// same instructions moved half a word take a different cost (measured,
    /// docs/ch32x035/spi.md, "The fetch") - and -Os aligns a function to two
    /// bytes only, so without the attribute the image's layout picks the
    /// cost. Two bytes of padding at most, and the figures docs/ch32x035/spi.md
    /// states from the flash are the aligned loops'.
    [[gnu::aligned(4)]] static bool poll_write_phase(SpiDataSize bits, const uint8_t* out, uint16_t count, uint32_t& budget) {
        if (out == nullptr) {
            return spi_frame_is_halfword(bits) ? poll_write_at<uint16_t, true>(out, count, budget)
                                               : poll_write_at<uint8_t, true>(out, count, budget);
        }
        return spi_frame_is_halfword(bits) ? poll_write_at<uint16_t, false>(out, count, budget)
                                           : poll_write_at<uint8_t, false>(out, count, budget);
    }
    [[gnu::aligned(4)]] static bool poll_duplex_phase(SpiDataSize bits, const uint8_t* out, uint8_t* in,
                                                      uint16_t count, uint32_t& budget) {
        if (out == nullptr) {
            return spi_frame_is_halfword(bits) ? poll_duplex_at<uint16_t, true>(out, in, count, budget)
                                               : poll_duplex_at<uint8_t, true>(out, in, count, budget);
        }
        return spi_frame_is_halfword(bits) ? poll_duplex_at<uint16_t, false>(out, in, count, budget)
                                           : poll_duplex_at<uint8_t, false>(out, in, count, budget);
    }
    template <typename T, bool dummy>
    [[gnu::always_inline]] static bool poll_write_at(const uint8_t* p, uint16_t count, uint32_t& budget) {
        return Hot<Placement>::run([p, count, &budget] { return poll_write<T, dummy>(p, count, budget); });
    }
    template <typename T, bool dummy>
    [[gnu::always_inline]] static bool poll_duplex_at(const uint8_t* p, uint8_t* in, uint16_t count,
                                                      uint32_t& budget) {
        return Hot<Placement>::run([p, in, count, &budget] { return poll_duplex<T, dummy>(p, in, count, budget); });
    }
    /// The frame a phase sends: the next one of `p`, or with no out buffer
    /// (`dummy`) the 0xFF dummy as an immediate - no load, no stride.
    template <typename T, bool dummy>
    [[gnu::always_inline]] static uint32_t frame_at(const uint8_t* p) {
        if constexpr (dummy) {
            (void)p;
            return sizeof(T) == 2u ? 0xFFFFu : 0xFFu;
        } else {
            return load_frame<T>(p);
        }
    }

    /// The transmit-only loop (16.2.2): a frame written whenever TXE says
    /// the buffer is free, the answers left to overrun the receive buffer
    /// (16.2.7), the tail waiting TXE, then not BSY, then the last frame's
    /// mark in the receive buffer (OVR, or RXNE for a lone frame), and
    /// clearing RXNE and OVR with a DATAR read after that wait's last load,
    /// and a STATR load behind it for 16.2.7's own order. Specialized on the out buffer's
    /// presence, so the stride is a constant and the dummy an immediate:
    /// the loop is one poll (a load, a test, a branch not taken), the
    /// frame's load, the store, the step and ONE taken branch. From the
    /// flash and its two wait states every taken branch is a fetch the
    /// core waits for: this loop takes more than the wire's 16 cycles a
    /// frame at /2, the figure its function's alignment fixes
    /// (poll_write_phase); under InRam it runs at the wire (measured,
    /// docs/ch32x035/spi.md, "The host above the wire"). `count` >= 1.
    template <typename T, bool dummy>
    [[gnu::always_inline]] static bool poll_write(const uint8_t* p, uint16_t count, uint32_t& budget) {
        SpiRegs& regs = S::regs();
        uint32_t spins = budget;
        // The loop's own count is the pointer against its end where there
        // is a buffer (the step is then the exit test's operand, not a
        // block of its own), a counter for the dummy.
        if constexpr (dummy) {
            uint32_t left = count;
            do {
                while ((regs.STATR & spi_txe) == 0u) {
                    if (--spins == 0u) {
                        budget = 0;
                        return false;
                    }
                }
                regs.DATAR = static_cast<uint16_t>(frame_at<T, dummy>(p));
            } while (--left != 0u);
        } else {
            const uint8_t* const end = p + static_cast<uint32_t>(count) * sizeof(T);
            do {
                while ((regs.STATR & spi_txe) == 0u) {
                    if (--spins == 0u) {
                        budget = 0;
                        return false;
                    }
                }
                regs.DATAR = static_cast<uint16_t>(frame_at<T, dummy>(p));
                p += sizeof(T);
            } while (p != end);
        }
        while ((regs.STATR & spi_txe) == 0u) {
            if (--spins == 0u) {
                budget = 0;
                return false;
            }
        }
        while ((regs.STATR & spi_bsy) != 0u) {
            if (--spins == 0u) {
                budget = 0;
                return false;
            }
        }
        // BSY low is not yet the last frame in the receive buffer: in mode 3
        // at /256 its OVR has landed a few cycles after the load that showed
        // BSY low, between that load and the DATAR read, and stood after the
        // tail (test_x035_spi letter g) - this die clears OVR only at a DATAR
        // read after a load that showed it. So the tail waits for the last
        // frame's own mark, OVR behind a frame left unread or RXNE for a lone
        // frame (the host is full duplex: every frame lands), and reads DATAR
        // after that load.
        const uint16_t landed = count > 1u ? spi_ovr : spi_rxne;
        while ((regs.STATR & landed) == 0u) {
            if (--spins == 0u) {
                budget = 0;
                return false;
            }
        }
        (void)regs.DATAR;
        (void)regs.STATR;
        budget = spins;
        return true;
    }

    /// The receive loop, one frame in flight at every rate: frame 0 written;
    /// then for each frame the next one's load, the wait on RXNE,
    /// the DATAR read and the DATAR write back to back, the store. The
    /// buffer is empty by construction (the only frame out is the one just
    /// read), so this turn tests nothing but RXNE; the one frame out cannot
    /// overrun. `count` >= 1.
    template <typename T, bool dummy>
    [[gnu::always_inline]] static bool poll_duplex(const uint8_t* p, uint8_t* in, uint16_t count, uint32_t& budget) {
        constexpr uint32_t step = dummy ? 0u : sizeof(T);
        SpiRegs& regs = S::regs();
        uint32_t spins = budget;
        uint32_t to_write = count;
        uint32_t to_read = count;
        regs.DATAR = static_cast<uint16_t>(frame_at<T, dummy>(p));   // the shifter is idle: frame 0 moves at once
        p += step;
        --to_write;
        // The frames with one still to write after them, then the last one.
        while (to_write != 0u) {
            const uint32_t next = frame_at<T, dummy>(p);
            // The load belongs INSIDE the wire time: the compiler would sink
            // it past the poll, onto the bus's dead time.
            __asm__ volatile("" : : "r"(next));
            while ((regs.STATR & spi_rxne) == 0u) {
                if (--spins == 0u) {
                    budget = 0;
                    return false;
                }
            }
            const uint32_t got = regs.DATAR;
            regs.DATAR = static_cast<uint16_t>(next);
            p += step;
            --to_write;
            store_frame<T>(in, got);
            in += sizeof(T);
            --to_read;
        }
        while (to_read != 0u) {
            while ((regs.STATR & spi_rxne) == 0u) {
                if (--spins == 0u) {
                    budget = 0;
                    return false;
                }
            }
            store_frame<T>(in, regs.DATAR);
            in += sizeof(T);
            --to_read;
        }
        budget = spins;
        return true;
    }

    /// A polled flag that never came, the select already released (the two
    /// callers do that first: the reset can move the SCK pad in modes 2 and
    /// 3, and the device must have seen the transaction end): the status,
    /// and the block put back. Nothing is on the engines here.
    [[gnu::cold, gnu::noinline]] static void stalled() {
        status_ = spi_stalled;
        (void)reset_block();
    }

    /// The block put back, the one sequence behind a stall, the reset a
    /// transfer error leaves owed and recover(): the RCC pulse (which zeroes
    /// HSCR and the resource's copy), the applied configuration with the
    /// high-speed read as the code in force has it, SPE up, the receive
    /// buffer flushed. Every frame standing in the transmit buffer or shifting
    /// is thrown away with no drain: the select has been released, so a frame
    /// cut here reaches no device, and on a dead block a drain has nothing to
    /// wait for (S::disable()'s two bounded waits; docs/ch32x035/spi.md, "What
    /// each answer asks of the program"). Cold and out of line, in the flash under either
    /// placement: it runs at most once a failure, so SRAM has nothing to give
    /// it. The caller has nothing on the engines. False only if the applied
    /// configuration is refused, which no path of this host writes.
    [[gnu::cold, gnu::noinline]] static bool reset_block() {
        if constexpr (has_dma) {
            reset_owed_ = false;
        }
        S::reset();
        const bool cfg = S::configure(applied_);
        enable_applied();
        S::flush_rx();
        return cfg;
    }

    // ---- the engines --------------------------------------------------------

    /// Do the engines take a 16-bit beat?
    static constexpr bool engines_carry_halfwords = [] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) >= 2u && sizeof(typename RxEngine::element) >= 2u;
        } else {
            return false;
        }
    }();

    /// Can the engines carry a block of these frames between these buffers?
    /// Every block in 8-bit frames; one in 16-bit frames when they take
    /// half-words and both buffers sit on a half-word boundary (an absent
    /// buffer is the cell, aligned).
    [[gnu::always_inline]] static bool beats_serve(SpiDataSize bits, const uint8_t* a, const uint8_t* b) {
        if (!spi_frame_is_halfword(bits)) {
            return true;
        }
        if constexpr (engines_carry_halfwords) {
            const uint32_t odd = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(a)) |
                                 static_cast<uint32_t>(reinterpret_cast<uintptr_t>(b));
            return (odd & 1u) == 0u;
        } else {
            (void)a;
            (void)b;
            return false;
        }
    }
    /// Can the engines carry this request? What rides them is the data phase,
    /// or the command when it is the whole request, so that buffer's boundary
    /// is the one asked; a command in front of a data phase runs in the loop,
    /// from any address. dma_run_ok() refuses nothing else that can arrive
    /// here (never an empty run, never over 65535 frames). The transmit
    /// engine's claim cannot refuse the launch: the channel is this host's
    /// alone (one owner a channel, ch32x035/dma_engine.hpp), and start()'s
    /// busy check has refused a request over one of its own in flight.
    [[gnu::always_inline]] static bool engines_carry(const Request& r) {
        return r.len != 0u ? beats_serve(r.bits, r.tx.get(), r.rx.get()) : beats_serve(r.bits, r.cmd.get(), nullptr);
    }

    /// A request naming the engines, on a host that has them, its order the
    /// class comment's. Once a transaction, in the flash under either placement.
    /// False: the engines have it and dma_isr() ends it.
    static bool start_engines(const Request& r) {
        if (!engines_carry(r)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        pay_reset();
        const SpiClock code = clamp(r.clock);
        if (!open_window(r, code)) [[unlikely]] {
            return setup_refused(r);
        }
        tenure_.cs = r.cs;
        tenure_.dc = r.dc;
        const uint8_t* out = r.cmd.get();   // a command alone: the echo discarded
        uint8_t* in = nullptr;
        uint16_t count = r.cmd_len;
        if (r.len != 0u) {
            if (r.cmd_len != 0u) {
                uint32_t budget = polled_budget(r.cmd_len);
                const bool ok = poll_write_phase(r.bits, out, r.cmd_len, budget);
                r.dc.set();
                if (!ok) {
                    r.cs.set();
                    stalled();
                    return true;
                }
            }
            out = r.tx.get();
            in = r.rx.get();
            count = r.len;
        }
        // The receive buffer emptied and its OVR cleared before the engines
        // start (flush_rx()): a frame left there would be the receive
        // channel's first item, and an OVR left standing would end the block
        // at its first instant through the guard it raises (ERRIE).
        S::flush_rx();
        dma_active_ = true;
        if constexpr (engines_carry_halfwords) {
            if (spi_frame_is_halfword(r.bits)) {
                launch_beats<uint16_t>(out, in, count);
                return false;
            }
        }
        launch_beats<uint8_t>(out, in, count);
        return false;
    }

    /// The RECEIVE channel first: its request rises only when a frame has
    /// come back, and the transmit side is what starts the clock. The answers
    /// the two engines give are not read: engines_carry() has asked what they
    /// would refuse.
    template <typename T>
    static void launch_beats(const uint8_t* out, uint8_t* in, uint16_t count) {
        if constexpr (has_dma) {
            T* const rx = reinterpret_cast<T*>(in);
            const T* const tx = reinterpret_cast<const T*>(out);
            if (rx != nullptr) {
                (void)RxEngine::start(std::span<T>(rx, count));
            } else {
                (void)RxEngine::start_discard(reinterpret_cast<T*>(&rx_sink_), count);
            }
            S::engine_requests(false, true);
            if (tx != nullptr) {
                (void)TxEngine::start(std::span<const T>(tx, count));
            } else {
                (void)TxEngine::start_fixed(reinterpret_cast<const T*>(&tx_dummy_), count);
            }
            S::engine_requests(true, true);
        }
    }

    /// One exit for a tenure on the engines, the select released: the
    /// vector's caller posts completion. A failure decides and does not work:
    /// the requests down, the channels halted (two register stores each), the
    /// flag that makes the next request that moves something, or prime(),
    /// reset the block - a frame still on the
    /// wire, or one the stopped channel never took, goes with that reset. No
    /// critical section: this writes the flag only while a transaction is in
    /// flight, and main context reads and clears it only when none is.
    static void finish_dma(uint8_t st) {
        if constexpr (has_dma) {
            S::engine_requests(false, false);
            // The status is written at every end, spi_ok included: a request
            // the busy check refused while this one was in flight left
            // spi_rejected there for its own caller.
            status_ = st;
            if (st != spi_ok) {
                (void)TxEngine::abandon();
                RxEngine::stop();
                reset_owed_ = true;
            } else {
                // The receive block completing is proof the transmit one
                // did: every frame that came back was clocked out first.
                (void)TxEngine::complete();
            }
        }
        dma_active_ = false;
        tenure_.dc.set();   // a command alone ends with D/C up, as the loop leaves it
        tenure_.cs.set();
    }

    // ---- the configuration --------------------------------------------------

    [[gnu::always_inline]] static SpiClock clamp(SpiClock c) {
        return static_cast<uint8_t>(c) < floor_code_ ? static_cast<SpiClock>(floor_code_) : c;
    }

    static SpiConfig boot_config() {
        SpiConfig c{};
        c.role = SpiRole::host;
        c.mode = SpiMode::mode0;
        c.bits = SpiDataSize::bits8;
        c.clock = ceiling_ ? *ceiling_ : SpiClock::div16;
        c.nss = SpiNss::software;
        c.open_drain = open_drain_;
        c.high_speed_read = high_speed_ && c.clock == SpiClock::div2;
        // The DMA requests are NOT part of the applied configuration:
        // start_engines() raises them around the engines.
        return c;
    }

    /// SPE up over the applied configuration, and the control word the
    /// per-request compare is made against kept beside it.
    static void enable_applied() {
        ctlr1_ = static_cast<uint16_t>(spi_ctlr1_of(applied_) | spi_spe);
        S::regs().CTLR1 = ctlr1_;
        take_budget();
        Request r{};
        r.clock = applied_.clock;
        r.mode = applied_.mode;
        r.bits = applied_.bits;
        request_key_ = request_key(r);
    }

    /// The CTLR1 bits a request decides: CPHA and CPOL (the mode), BR (the
    /// rate), DFF (the width).
    static constexpr uint16_t request_bits_mask = spi_cpha | spi_cpol | spi_br_mask | spi_dff;
    static constexpr uint16_t request_bits(SpiMode m, SpiClock c, SpiDataSize bits) {
        uint16_t v = static_cast<uint16_t>(static_cast<uint16_t>(c) << 3);
        if (spi_mode_cpha(m)) { v |= spi_cpha; }
        if (spi_mode_cpol(m)) { v |= spi_cpol; }
        if (bits == SpiDataSize::bits16) { v |= spi_dff; }
        return v;
    }

    /// The request's clock, mode and width as one word: the three bytes lie
    /// together behind cs_setup_us at a word boundary (the static_assert
    /// above), so one load and a shift read them.
    [[gnu::always_inline]] static uint32_t request_key(const Request& r) {
        uint32_t w;
        __builtin_memcpy(&w, __builtin_assume_aligned(&r.cs_setup_us, 4), sizeof w);
        return w >> 8;
    }

    /// Put the peripheral where this request wants it. The compare is ONE
    /// WORD against the last request's; equal, nothing moves. Different,
    /// the fields are folded into the control word and compared with the
    /// one in force, and a changed word is written with the drain and the
    /// disable/enable pair 16.3.1 asks for DFF - and HSCR follows the code:
    /// the high-speed read on only at /2 (16.3.8), and dropped BEFORE any
    /// other code is written, since 16.3.1 makes the bit change what every
    /// other code divides by.
    [[gnu::always_inline]] static void apply(const Request& r, SpiClock code) {
        const uint32_t key = request_key(r);
        if (key != request_key_) {
            reconfigure(key, r.mode, code, r.bits);
        }
    }
    static void reconfigure(uint32_t key, SpiMode m, SpiClock c, SpiDataSize bits) {
        request_key_ = key;
        const uint16_t want = static_cast<uint16_t>((ctlr1_ & ~request_bits_mask) | request_bits(m, c, bits));
        if (want == ctlr1_) {
            return;
        }
        applied_.mode = m;
        applied_.clock = c;
        applied_.bits = bits;
        const bool hs = high_speed_ && c == SpiClock::div2;
        (void)S::disable();                                            // the drain, then SPE down
        if (hs != S::high_speed_read()) {
            S::high_speed_read_raw(false);                             // never on under another code
        }
        S::regs().CTLR1 = static_cast<uint16_t>(want & ~spi_spe);      // the new word, SPE still clear
        if (hs) {
            S::high_speed_read_raw(true);
        }
        applied_.high_speed_read = hs;
        S::regs().CTLR1 = want;                                        // and up
        ctlr1_ = want;
        take_budget();
    }

    // ---- the state ----------------------------------------------------------

    static inline Tenure tenure_{};
    static inline uint8_t status_ = spi_ok;
    static inline volatile bool dma_active_ = false;
    /// A transfer error has ended a transaction and the block has not been
    /// reset since (finish_dma()); no storage on a host with no engines.
    static inline volatile bool reset_owed_ = false;
    /// The dummy frame of the polled loops (read at a stride of zero), and
    /// the engines' discard and dummy cells - in SRAM, half-words so either
    /// beat moves them: a cell in flash costs the transmit channel the
    /// flash's wait states on every frame.
    static constexpr uint8_t dummy_bytes_[2] = {0xFFu, 0xFFu};
    static inline uint16_t rx_sink_ = 0;
    static inline uint16_t tx_dummy_ = 0xFFFFu;
    static inline SpiConfig applied_{};
    static inline uint16_t ctlr1_ = 0;          ///< CTLR1 as it stands, SPE included
    static inline uint8_t budget_shift_ = 0;   ///< take_budget(): the polled budget's shift
    static inline uint32_t request_key_ = 0;    ///< the last request's clock, mode and width as one word
    static inline uint8_t floor_code_ = 0;
    static inline uint32_t hclk_hz_ = 0;
    static inline uint32_t ceiling_hz_ = 0;
    static inline std::optional<SpiClock> ceiling_{};
    static inline bool open_drain_ = false;
    static inline bool high_speed_ = false;
    /// The select's setup wait, bound by init() to its clock
    /// (qingke/delay.hpp's delay_bound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

// =============================================================================
// The client task
// =============================================================================

/**
 * What this die does as a CLIENT that ANSWERS, mode by mode and order by
 * order, as test_x035_spi letters r and w measured it under the CH32V006's
 * host: exact in every mode MSb first; LSb first its MISO never moves
 * (16.3.1: "LSB is only supported by SPI as host"). 16.2.3's "mode 2 or
 * mode 3" does not hold on this die. A client that only LISTENS is served
 * in every mode and both orders (measured too).
 */
constexpr bool spi_client_answers(SpiMode m, bool lsb_first) {
    (void)m;
    return !lsb_first;
}

/**
 * SpiClient<n, pins>
 *
 * The other end of the wire: SCK, MOSI and NSS are inputs, the host sets
 * the pace, and the only thing this side controls is WHAT it has ready to
 * shift out when the next clock arrives.
 *
 * One frame ahead (`frames_ahead`). With no FIFO the transmit buffer holds
 * exactly the next answer: the buffer moves into the shifter "when the
 * first slave receive sample edge appears in SCK" and TXE rises then
 * (16.2.3) - the moment to write the next one, which then has the rest of
 * the frame to land. A client that falls behind does not stall the bus:
 * what the host reads is whatever the shifter held, a wrong answer and
 * never a missing one.
 *
 * The NSS pad is the window: the chapter publishes no flag for a client's
 * transaction end, so the runs read the pad (`selected()`). `drive_output`
 * makes this client a dark listener: MISO is handed to the peripheral only
 * for the window it answers in, a floating input otherwise.
 */
template <uint8_t n, SpiPins pins = spi1_default_pins>
class SpiClient {
    using S = Spi<n>;

    static_assert(spi_pins_valid(pins),
                  "brio SpiClient: these SPI pads are not a link - SCK is required, every pad must "
                  "be its column's own (afio.hpp, SPI1_RM) and bonded by this part");
    static_assert(pins.mosi.valid(), "brio SpiClient: a client listens on MOSI");
    static_assert(!pins.miso.valid() || pad_can_drive(pins.miso),
                  "brio SpiClient: the client DRIVES MISO, and this part shares that pad's package "
                  "pin with another pad - the datasheet forbids it as an output (table 2-1, notes "
                  "4 to 7; parts/<part>.hpp's port_twinned)");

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

    struct Config {
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        bool lsb_first = false;
        /// software: the pad is free and select() drives SSI.
        /// hardware_input: the NSS pad IS the chip select (the default).
        SpiNss nss = SpiNss::hardware_input;
        SpiDirection direction = SpiDirection::full_duplex;
        bool crc = false;
        uint16_t crc_polynomial = 0x0007u;
        /// Whether the MISO pad is handed to the peripheral at all.
        bool drive_output = true;
    };

    /// Is this configuration one the client serves? A client that answers
    /// (MISO driven, full duplex) only where spi_client_answers() says this
    /// die does; a listener in every mode and order.
    static constexpr bool config_served(const Config& c) {
        const bool answers = c.drive_output && pins.miso.valid() &&
                             (c.direction == SpiDirection::full_duplex ||
                              c.direction == SpiDirection::half_duplex_out);
        return !answers || spi_client_answers(c.mode, c.lsb_first);
    }

    /// How many answers must be queued ahead of the frame the host is about
    /// to clock: ONE here - no FIFO, one buffer.
    static constexpr uint8_t frames_ahead = 1;

    /// Bring the instance up as a client. The bus clock is required though
    /// the shifter runs on the host's SCK. False when the configuration is
    /// refused - by the chapter, or by what this die measured as a client
    /// (config_served).
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        (void)clock;
        if (!config_served(cfg)) {
            return false;
        }
        Pfic::disable(S::irq());
        S::bus_clock(true);
        S::reset();
        Afio::remap(Remap::spi1, pins.remap);
        if (!S::configure(config_of(cfg))) {
            return false;
        }
        // Inputs first, the output last.
        SckPin::input();
        MosiPin::input();
        if constexpr (has_nss_pad) {
            if (cfg.nss == SpiNss::hardware_input) {
                (void)NssPin::input(PinPull::up);   // table 8-4: floating, pulled up or down
            }
        }
        drive_output(cfg.drive_output);
        S::flush_rx();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
            vector_need{};   // util/vector_need.hpp
        Pfic::enable(S::irq());
        return true;
    }

    /// Hand the answer line to the peripheral, or take it back (a floating
    /// input, driving nothing).
    static void drive_output(bool on) {
        if constexpr (pins.miso.valid()) {
            if (on) { MisoPin::function(); } else { MisoPin::release(); }
        } else {
            (void)on;
        }
    }

    /// SPE up and the first answer in the buffer before the host's clock can
    /// arrive. Call it with NSS still high.
    static void enable(uint16_t first) {
        S::enable();
        write(first);
    }
    /// SPE up with the transmit buffer EMPTY: the opening of a run, which
    /// writes its own first answer.
    static void enable() { S::enable(); }
    static bool disable() { return S::disable(); }

    /// Load the next frame to shift out; on TXE, for the one-ahead rule.
    static void write(uint16_t v) { S::data(v); }
    static bool writable() { return S::txe(); }

    /// One received frame, or nothing. Reading DATAR clears RXNE.
    static std::optional<uint16_t> poll() {
        if (!S::rxne()) {
            return {};
        }
        return static_cast<uint16_t>(S::data() & spi_frame_mask(bits_));
    }

    /// Is the host holding NSS low right now? A live pad read; always false
    /// without an NSS pad.
    static bool selected() {
        if constexpr (has_nss_pad) {
            return !NssPin::read();
        } else {
            return false;
        }
    }

    /// The software select, for a client under SSM.
    static void select(bool on) { S::software_select(on); }

    static bool overrun() { return S::overrun(); }
    static void clear_overrun() { S::clear_overrun(); }
    static bool crc_error() { return S::crc_error(); }
    static void clear_crc_error() { S::clear_crc_error(); }
    static uint16_t status() { return S::status(); }

    // ---- the polled runs ---------------------------------------------------
    //
    // A client's unit is the run: the answers to a transaction, or what it
    // brings, served polled in one call - the per-frame verbs above being
    // its degenerate case. What bounds a run is the one transmit buffer in
    // front of the shifter: TXE rises as frame k enters the shifter, and
    // frame k + 1's answer may be written from then to frame k + 1's first
    // edge, most of a frame of window. The receive buffer is ONE frame
    // deep, so a run that reads must read each frame inside the next one.
    // The select pad is the window: a run waits for the pad to fall before
    // it takes a high pad for the close, reading it once for every four
    // polls of the flag; a run without an NSS pad ends on its count or its
    // budget alone. They are always inline: the caller places them.

    /// How a run ended.
    enum class RunEnd : uint8_t {
        complete,   ///< every frame of the run moved
        closed,     ///< the host raised the select (the NSS pad read high)
        stalled,    ///< the spin budget ran out first
    };

    /// What a run did: `count` frames - answers written for answer(),
    /// frames received for exchange() and receive() - and how it ended.
    struct Run {
        uint16_t count;
        RunEnd end;
    };

    /**
     * Answer a transaction with `out`, polled on TXE alone, reading
     * nothing. Call it with SPE up (`enable()`), the buffer empty and the
     * select still high: the first answer goes into the buffer at once,
     * every later one on the TXE of the frame before it. Ends when the host
     * raises the select; the answers past the run's end carry what the
     * shifter is left with. The receive buffer overruns from the second
     * frame (nothing is read) and the tail clears it.
     */
    template <typename T>
    [[gnu::always_inline]] static Run answer(std::span<const T> out, uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen (DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        SpiRegs& regs = S::regs();
        const T* const first = out.data();
        const T* const end = first + out.size();
        const T* p = first;
        RunEnd how = RunEnd::closed;
        if (p != end) {
            regs.DATAR = *p++;
        }
        if (!await_select(spins)) {
            how = RunEnd::stalled;
            goto tail;
        }
        for (; p != end; ++p) {
            const T next = *p;
            if (!await<spi_txe>(spins, how)) {
                goto tail;
            }
            regs.DATAR = next;
        }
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
        S::flush_rx();
        return {static_cast<uint16_t>(p - first), how};
    }

    /**
     * EXCHANGE: answer with `out` and keep what the host sends in `in`, the
     * run's length the shorter of the two. The answers go as answer()'s;
     * each turn then reads the frame the TXE belonged to, on its RXNE. Ends
     * `complete` when the last frame is in, `closed` when the host raised
     * the select first (what arrived before is in `in`), `stalled` on the
     * budget. The receive side is cleared at the start, the select high.
     */
    template <typename T>
    [[gnu::always_inline]] static Run exchange(std::span<const T> out, std::span<T> in, uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen (DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const uint32_t len = out.size() < in.size() ? out.size() : in.size();
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        SpiRegs& regs = S::regs();
        S::flush_rx();
        const T* p = out.data();
        const T* const p_end = p + len;
        T* const first = in.data();
        T* const q_end = first + len;
        T* q = first;
        RunEnd how = RunEnd::complete;
        regs.DATAR = *p++;
        if (!await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        for (; p != p_end; ++p, ++q) {
            const T next = *p;
            if (!await<spi_txe>(spins, how)) {
                goto drain;
            }
            regs.DATAR = next;
            if (!await<spi_rxne>(spins, how)) {
                goto drain;
            }
            *q = static_cast<T>(regs.DATAR);
        }
        if (!await<spi_rxne>(spins, how)) {
            goto drain;
        }
        *q++ = static_cast<T>(regs.DATAR);
        return {static_cast<uint16_t>(q - first), RunEnd::complete};
    drain:
        if (q != q_end && (regs.STATR & spi_rxne) != 0u) {
            *q++ = static_cast<T>(regs.DATAR);
        }
        return {static_cast<uint16_t>(q - first), how};
    }

    /**
     * RECEIVE a run into `in`, polled on RXNE alone, writing nothing. The
     * receive buffer is NOT flushed at the start, so a frame standing in it
     * when the run began is the run's first. Ends as exchange() does.
     */
    template <typename T>
    [[gnu::always_inline]] static Run receive(std::span<T> in, uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen (DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        SpiRegs& regs = S::regs();
        T* const first = in.data();
        T* const q_end = first + in.size();
        T* q = first;
        RunEnd how = RunEnd::complete;
        if ((regs.STATR & spi_rxne) == 0u && !await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        for (; q != q_end; ++q) {
            if (!await<spi_rxne>(spins, how)) {
                if ((regs.STATR & spi_rxne) != 0u) {
                    *q++ = static_cast<T>(regs.DATAR);
                }
                break;
            }
            *q = static_cast<T>(regs.DATAR);
        }
        return {static_cast<uint16_t>(q - first), how};
    }

    /// The ISR body: the raised-and-enabled sources, for the app's glue.
    [[gnu::always_inline]] static uint32_t isr() { return S::isr(); }

    static void rxne_interrupt(bool on) { S::rxne_interrupt(on); }
    static void txe_interrupt(bool on) { S::txe_interrupt(on); }
    static void error_interrupt(bool on) { S::error_interrupt(on); }

    static SpiDataSize bits() { return bits_; }

    /// The block handed back: the drain, the reset pulse before the gate
    /// closes, the pads floating. The client takes no DMA engine, so
    /// docs/design/dma.md's release contract does not reach it: the pulse
    /// leaves the block at its reset values for the instance's next user.
    static void release() {
        Pfic::disable(S::irq());
        (void)S::disable();
        S::reset();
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
        s.bits = c.bits;
        s.lsb_first = c.lsb_first;
        s.nss = c.nss;
        s.direction = c.direction;
        s.crc = c.crc;
        s.crc_polynomial = c.crc_polynomial;
        return s;
    }

    template <typename T>
    static constexpr bool run_frame = std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>;

    /// The NSS pad read low, the window open (yes at once without a pad).
    [[gnu::always_inline]] static bool pad_low() {
        if constexpr (has_nss_pad) {
            return (NssPin::P::regs().INDR & NssPin::mask) == 0u;
        } else {
            return true;
        }
    }

    [[gnu::always_inline]] static bool await_select(uint32_t& spins) {
        while (!pad_low()) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }

    /// Poll STATR until `flag` stands: true. False when the host raised the
    /// select or the budget ran out, `how` saying which. Four polls a look:
    /// the pad and the budget are asked once every four reads, so the read
    /// that sees the flag is a load, a test and a branch from the one
    /// before it.
    template <uint16_t flag>
    [[gnu::always_inline]] static bool await(uint32_t& spins, RunEnd& how) {
        SpiRegs& regs = S::regs();
        for (;;) {
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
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
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// 16.3.1's BR table at the 48 MHz the HSI gives; table 3-19's 24 MHz.
static_assert(spi_sck_hz(48'000'000UL, SpiClock::div2) == 24'000'000UL);
static_assert(spi_sck_hz(48'000'000UL, SpiClock::div256) == 187'500UL);
static_assert(spi_rate_for(48'000'000UL, 24'000'000UL) == SpiClock::div2);
static_assert(spi_rate_for(48'000'000UL, 23'999'999UL) == SpiClock::div4);
static_assert(spi_rate_for(48'000'000UL, 1'000'000UL) == SpiClock::div64);
static_assert(!spi_rate_for(48'000'000UL, 187'499UL).has_value());
static_assert(!spi_rate_for(0, 1'000'000UL).has_value());

// The Motorola numbering (the file header).
static_assert(!spi_mode_cpol(SpiMode::mode1) && spi_mode_cpha(SpiMode::mode1));
static_assert(spi_mode_cpol(SpiMode::mode2) && !spi_mode_cpha(SpiMode::mode2));

// The refusals spi_config_valid() owes the chapter.
static_assert(spi_config_valid(SpiConfig{}));
static_assert(!spi_config_valid(SpiConfig{.direction = SpiDirection::half_duplex_out, .crc = true}));
static_assert(!spi_config_valid(SpiConfig{.crc = true, .crc_polynomial = 0}));
static_assert(!spi_config_valid(SpiConfig{.role = SpiRole::client, .nss = SpiNss::hardware_output}));
static_assert(!spi_config_valid(SpiConfig{.clock = SpiClock::div4, .high_speed_read = true}));
static_assert(spi_config_valid(SpiConfig{.clock = SpiClock::div2, .high_speed_read = true}));
static_assert(!spi_config_valid(SpiConfig{.role = SpiRole::client, .clock = SpiClock::div2, .high_speed_read = true}));

// The columns (8.3.2.1) and the link rule.
static_assert(spi1_default_pins.nss == Pad{'A', 4} && spi1_default_pins.sck == Pad{'A', 5} &&
              spi1_default_pins.miso == Pad{'A', 6} && spi1_default_pins.mosi == Pad{'A', 7});
static_assert(spi1_pins_for(3).sck == Pad{'C', 5} && spi1_pins_for(3).remap == 3u);
static_assert(!spi_pins_valid(SpiPins{.sck = {'A', 5}, .mosi = {'A', 6}}));   // MOSI not the column's
static_assert(!spi_pins_valid(SpiPins{.mosi = {'A', 7}}));                   // no SCK
static_assert(!spi_pins_valid(SpiPins{.sck = {'A', 5}, .remap = 4}));        // no such code

// The control words: mode 3 host at /16 under software select; ODEN.
static_assert(spi_ctlr1_of(SpiConfig{.mode = SpiMode::mode3, .clock = SpiClock::div16}) ==
              (spi_cpha | spi_cpol | spi_mstr | (3u << 3) | spi_ssm | spi_ssi));
static_assert(spi_ctlr2_of(SpiConfig{.nss = SpiNss::hardware_output, .dma_receive = true, .open_drain = true}) ==
              (spi_ssoe | spi_rxdmaen | spi_oden));

} // namespace brio
