/*
 * spi.hpp
 *
 * The SPI and the I2S of the STM32F4 (RM0090 ch. 28, RM0390 ch. 26,
 * RM0383 ch. 20 - one chapter, three manuals, the same registers) as a
 * program uses them: a device on three or four wires with this chip as
 * the host that drives the clock, the same wires with this chip as the
 * client that answers, or an I2S audio stream. Up to six instances of
 * one block that wears two faces, chosen by one bit of I2SCFGR, in the
 * layers every brio bus driver has (docs/design/spi-bus.md):
 *
 *  Spi<n>                the resource in its SPI face: the register
 *                        block, its bus, its gate and its reset, its one
 *                        vector, and the whole register description as
 *                        verbs - both roles, the four modes, 8- or
 *                        16-bit frames, the eight baud rates off the
 *                        instance's own APB clock, the three NSS
 *                        arrangements, the simplex and bidirectional
 *                        line modes, the hardware CRC with CRCNEXT, the
 *                        TI frame format, every flag with its clearing
 *                        sequence, the interrupt enables, the two DMA
 *                        requests, and one ISR body. It decides nothing.
 *  I2s<n> / I2sExt<n>    the resource in its I2S face: I2SMOD, the four
 *                        standards with PCM's two frame lengths, the
 *                        data and channel lengths, the master clock
 *                        output, and the I2SDIV/ODD arithmetic against
 *                        the audio PLL (stm32f4/clock.hpp's `Rcc`).
 *                        `I2sExt<n>` is the full-duplex extension block
 *                        the classes that have one give SPI2 and SPI3.
 *  SpiHost<n, pins, ...> the engine util/spi_bus.hpp's SpiBus drives:
 *                        one transaction at a time (a select, a command
 *                        phase, a data phase), polled or on its DMA
 *                        engines. Its Request has the
 *                        shared Request's fields by name
 *                        (docs/design/spi-bus.md, "Realizations"), the
 *                        rate and the frame size in this family's types
 *                        and in this family's declaration order, so code
 *                        that sets the fields by name over SpiBus needs
 *                        no change here.
 *  SpiClient<n, pins>    the other end of the wire, a thin polled
 *                        surface with an ISR body: a client is a
 *                        protocol and which one is the application's.
 *
 * The smallest use, a device that owns its bus, polled, is written out
 * in docs/stm32f4/spi.md: the pads named with the alternate function the
 * datasheet gives them (`SpiPins`), `using Bus = brio::SpiHost<5,
 * spi5>`, `Bus::init(clock)` after the clock task (`clock` is the
 * program's tag object of its stm32f4/clock.hpp Clock type, the rates
 * init() reads), the select pad an output parked high, then a
 * `Bus::Request` with `SpiEngine::polled` handed to `Bus::start()`. A bus
 * several active objects share is a SpiBus over the same host: the
 * client posts the Request with a reply channel and gets a SpiDone back.
 * A request runs on the engine it names and on no other, whatever its
 * length. SpiEngine::polled is the loop inside start(): it needs no
 * interrupt vector and no engine. SpiEngine::dma is the DMA engines: the
 * host names its two, and the program binds the two streams' vectors to
 * `Bus::dma_isr()` and the instance's own vector to `Bus::error_isr()`,
 * and posts TransferDone to the SpiBus active object when either answers
 * true; what the engines cannot carry - on a host with none, everything -
 * is refused (`spi_rejected`, nothing on the wire). Which way
 * costs the core fewer cycles at a given length and rate is a figure
 * docs/stm32f4/spi.md gives as guidance; nothing here reads it.
 * "Engine" names two things here: SpiHost is the bus's engine, the task
 * SpiBus hands one transaction at a time; its two optional DMA engines
 * (the TxEngine and RxEngine slots, stm32f4/dma.hpp) move its frames
 * without the CPU.
 *
 * Who calls what, and from where. init(), release(), commit(),
 * bit_order(), sck_speed() and mosi_speed() are setup verbs of the main
 * context, the last four on an idle bus. start() is called from main
 * context (setup, or an active object's dispatch, which run there) - by
 * SpiBus's dispatch, or by a program driving the engine alone. A polled
 * request runs an explicit loop and completes inside it, whatever its
 * length and whatever engines the host names: it spins with interrupts
 * enabled under one budget for the whole transaction (the request's wire
 * time and two frames more at the applied rate, in polls of at least a
 * cycle each, budget_for(); a rate, mode or width change's disable runs
 * before it, with
 * bounded waits of its own and an answer dropped), no interrupt of the block
 * or of a stream armed, and a Request's `cs_setup_us` is spent there too:
 * delay_us(clock, us) for the clock init() was given, which init() binds
 * (cortexm/delay.hpp's DelayBound) and the request calls through the one
 * pointer, so the wait reads the clock's record when it runs - the watched
 * form under the dynamic clock, which starts again when a crystal's failure
 * or a preempting round moves the rate under it - and nothing of it is
 * stored at a commit. A setup the wait would refuse refuses the request:
 * start() asks the bound judgement (delay_admits()) before anything moves,
 * and a setup it would not serve - SysTick not running (no Ticker and no
 * SysTickCounter started yet), the rate not settled (a switch in progress,
 * a Stop's wake before restore()) - is answered `spi_rejected`, neither the
 * select nor the D/C moved. The wait judges again when it begins, and no
 * refusal is met there: the rate can move in between only by a crystal's
 * failure, or by a clock round that preempted an active object which calls
 * start() itself and is not among the power manager's voters (a bus object
 * answers the round after its dispatch; docs/design/spi-bus.md, "Chip-select
 * setup time is a device parameter") - and either has ended before this
 * context resumes, so the rate is settled and the setup is served at it.
 * That round still moves SCK under the request's frames, which is why such
 * an object is named a voter. Were the wait refused, start() would release
 * the select and the D/C and answer `spi_rejected` the same way, nothing
 * clocked. The cap below one SysTick
 * period is judged too and is not reachable: a uint8_t of microseconds
 * against a period of a millisecond at this family's rates (HCLK
 * undivided, a megahertz or more: 255 x 2 cycles against 1000). On a
 * stall it releases the
 * select and the D/C, resets the block, sets `spi_stalled` and still returns true, so
 * status() is the answer and the program calls nothing before the next
 * request. A request naming the engines returns false at once and
 * dma_isr() - the body the program's handlers for the two streams'
 * vectors call, and nothing else does, running to completion like every
 * interrupt handler in brio - ends it; its command phase, when it has a
 * data phase too, runs in the loop inside start() first. A transfer error,
 * or a frame the receive stream lost to an overrun (error_isr(), the
 * instance's vector), ends it with `spi_dma_fault`, and the next start() resets the block
 * before anything else (SpiHost's comment), so there too the program calls
 * nothing. WHEN A REQUEST ENDS THE WIRE HAS ENDED, on both engines: the
 * select rises, and start() or dma_isr() answers, after the last SCK edge
 * - which in the CPHA = 0 modes comes half a bit after the last RXNE, so
 * the loops' tails and the vector wait for the SCK pad's idle level, the
 * vector with every other interrupt held off for that half bit at most
 * when the edge comes, and for its bound's polls when it does not
 * (SpiHost's comment). This header takes no critical section of its own; the engines'
 * arming is stm32f4/dma.hpp's. The Request's three
 * buffers are lent (Lease::reply: each field is a Borrowed pointer,
 * made with brio::lend<brio::Lease::reply>(buf), kernel/borrowed.hpp): a
 * polled request's are the caller's again when start() returns; one on
 * the engines keeps them untouched and in scope from the post to the
 * SpiDone reply, a lending nothing checks. The Request object itself is
 * read through the reference, and a request that goes to the engines has
 * the two pads its tenure (the time the transaction holds the bus) moves
 * at its end copied, so a program driving the engine alone has its
 * Request back when start() returns; a posted one lies in the arbiter's slot until the
 * dispatch ends (util/bus_master.hpp). The resource's verbs carry no
 * guard of their own: setup verbs refuse what spi_config_valid()
 * refuses, and the flag and data verbs are single register accesses.
 *
 * The F1 lineage, like the USART of this family. There is no FIFO and no
 * frame size beyond eight or sixteen bits: one transmit buffer, one
 * receive buffer, one shift register (26.3.9), so TXE means "the buffer
 * moved into the shifter" - at the first bit of the frame, which is what
 * lets the next frame be stored behind it for a continuous stream - and
 * RXNE "a frame has been shifted BOTH ways", the one witness that a
 * frame is back and the receive buffer is the next frame's. The host's
 * loops are written on those two facts: the polled receive loop keeps
 * one frame in flight at every rate (SpiHost's comment), and the DMA
 * engines move a block on the two requests, its end the receive stream's
 * last beat - and, in the CPHA = 0 modes, half a bit later the SCK pad's
 * return to idle, which the host waits for (SpiHost's comment). DFF and CRCEN "should be
 * written only when SPE is 0" (28.5.1), which is what makes a request
 * that changes the frame size pay a disable/enable pair.
 *
 * The rate is the instance's own APB clock over a power of two, /2 to
 * /256 - and on this family the two APBs differ from HCLK at every rate
 * above their ceilings, so a host asks `apb_hz(clock, on_apb2)`
 * (stm32f4/clock.hpp) and never SYSCLK. SPI1, SPI4, SPI5 and SPI6 are
 * APB2's; SPI2 and SPI3 are APB1's.
 *
 * Four errata of this chapter are live on every part with a manual on
 * the desk (ES0206 2.12, ES0287 2.11, ES0298 2.14), and three of them
 * are answered as code:
 *  - BSY may stay high when the SPI is disabled. `disable()` waits for
 *    TXE and then for BSY in the transmitting configurations, as the
 *    workaround says, and in master receive-only (RXONLY, or
 *    bidirectional with the output off) it does not look at BSY at all -
 *    the errata's own instruction, and the manual's 28.3.7 already warns
 *    the flag is kept low there.
 *  - Anticipated communication upon a transit from slave receiver to
 *    master: the clock starts on the MSTR write even with SPE clear.
 *    `configure()` therefore pulses the RCC reset line before it writes
 *    a host configuration over a client receive-only one - the first of
 *    the two workarounds, and the one that needs no ordering trick.
 *  - A wrong CRC when the polynomial is even: `spi_config_valid()`
 *    refuses an even polynomial, so the CRC unit is never armed with a
 *    divisor that computes nonsense. (The reset value 0x0007 is odd.)
 *  - The last received bit may be wrong when the SCK feedback is slow.
 *    The internal loop back from the SCK pad must return inside two APB
 *    periods, and the errata's table gives the ceiling per pad speed
 *    at a 30 pF load: 84 MHz of APB at `high` or `very_high`, 75 at
 *    `medium`, 25 at `low`. It is a pad fact and not a rate fact - the
 *    SPI's own bit rate does not enter it - so a host's SCK pad goes out
 *    at the class the table allows at the instance's APB rate, `medium`
 *    where it allows it and `high` above 75 MHz, unless the task's Config
 *    names one; `sck_speed()` is the verb that moves it and
 *    `spi_errata_apb_ceiling_hz()` the table. A part run
 *    at 90 MHz of PCLK2 is above the ceiling at every pad speed, and
 *    what that costs is a bench measurement and not a promise.
 *
 * Two optional DMA engine slots, the shape every brio bus task has: name
 * a stm32f4/dma.hpp DmaTxEngine and/or DmaRxEngine and the data phase
 * moves without the CPU; name neither (the default) and every engine
 * branch disappears. A stream and a channel are not free here - the
 * request mapping gives an instance one, two or three (controller,
 * stream, channel) cells and no others - so a slot is checked against
 * the reserve's SPI slice of those tables at compile time (the reserve:
 * stm32f4/device_tables.hpp, the table of what each part has), and
 * refused on a part class whose manual was not read.
 *
 * The pads are the application's, as `UartPins` has them: SCK, MISO,
 * MOSI and NSS as `PinSel`s, each with the alternate function the
 * datasheet gives that signal on that pad - AF5 for SPI1, SPI2, SPI4,
 * SPI5 and SPI6, AF6 for SPI3 and for the I2S signals that share a pad
 * with it, with a handful of AF5/AF6 exceptions per pad that only the
 * datasheet's table 12 can settle. The device header carries no pin
 * table at all, so nothing here can check an AF: the bench is the check.
 *
 * NOT COVERED YET is at the end of docs/stm32f4/spi.md.
 */

#pragma once

#include <stdint.h>

#include <bit>
#include <optional>
#include <span>
#include <type_traits>

#include "stm32f4xx.h"

#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "kernel/borrowed.hpp"
#include "util/vector_need.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/spi_bus.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// The SR bits, spelled once for the handlers and the suites (28.5.3).
struct SpiFlag {
    SpiFlag() = delete;
    static constexpr uint32_t rxne = SPI_SR_RXNE;
    static constexpr uint32_t txe = SPI_SR_TXE;
    static constexpr uint32_t channel_side = SPI_SR_CHSIDE;   ///< I2S only
    static constexpr uint32_t underrun = SPI_SR_UDR;          ///< I2S only
    static constexpr uint32_t crc_error = SPI_SR_CRCERR;
    static constexpr uint32_t mode_fault = SPI_SR_MODF;
    static constexpr uint32_t overrun = SPI_SR_OVR;
    static constexpr uint32_t busy = SPI_SR_BSY;
    static constexpr uint32_t frame_error = SPI_SR_FRE;       ///< TI slave / I2S slave
    /// What ERRIE puts on the vector.
    static constexpr uint32_t errors = crc_error | mode_fault | overrun | underrun | frame_error;
};

/// CPOL and CPHA as the four Motorola modes (28.3.1, figure 248).
enum class SpiMode : uint8_t { mode0 = 0, mode1 = 1, mode2 = 2, mode3 = 3 };

constexpr bool spi_mode_cpol(SpiMode m) { return (static_cast<uint8_t>(m) & 2u) != 0u; }
constexpr bool spi_mode_cpha(SpiMode m) { return (static_cast<uint8_t>(m) & 1u) != 0u; }

/// BR[2:0] (28.5.1): the instance's APB clock over two to the code plus one.
enum class SpiClock : uint8_t {
    div2 = 0, div4 = 1, div8 = 2, div16 = 3, div32 = 4, div64 = 5, div128 = 6, div256 = 7,
};

constexpr uint32_t spi_sck_hz(uint32_t pclk, SpiClock c) {
    return pclk >> (static_cast<uint8_t>(c) + 1u);
}

/// The coarsest code whose SCK does not exceed `max_hz`; nullopt when even
/// PCLK/256 does - refused, never rounded up.
constexpr std::optional<SpiClock> spi_rate_for(uint32_t pclk, uint32_t max_hz) {
    if (pclk == 0u || max_hz == 0u) {
        return {};
    }
    for (uint8_t code = 0; code < 8u; ++code) {
        if ((pclk >> (code + 1u)) <= max_hz) {
            return static_cast<SpiClock>(code);
        }
    }
    return {};
}

/// DFF: the two frame sizes this block has.
enum class SpiDataSize : uint8_t { bits8 = 0, bits16 = 1 };

constexpr bool spi_frame_is_halfword(SpiDataSize s) { return s == SpiDataSize::bits16; }
constexpr uint8_t spi_data_bits(SpiDataSize s) { return s == SpiDataSize::bits16 ? 16u : 8u; }
constexpr uint16_t spi_frame_mask(SpiDataSize s) { return s == SpiDataSize::bits16 ? 0xFFFFu : 0x00FFu; }

enum class SpiRole : uint8_t { client = 0, host = 1 };

/// The chip-select arrangements (28.3.1): `software` is SSM/SSI, the NSS
/// pad free (what the engine's GPIO select needs); `hardware_output` is
/// SSOE, the pad driven low by the host while SPE is set and unusable in
/// a multi-host system; `hardware_input` is the pad as an input, whose low
/// level on a host raises MODF and demotes it to a client.
enum class SpiNss : uint8_t { software, hardware_output, hardware_input };

/// 28.3.4's line arrangements.
enum class SpiDirection : uint8_t {
    full_duplex,       ///< two data lines, both ways
    receive_only,      ///< RXONLY: two lines, the output one released
    half_duplex_out,   ///< BIDIMODE + BIDIOE: one line, transmitting
    half_duplex_in,    ///< BIDIMODE, BIDIOE clear: one line, receiving
};

/// CR2.FRF: Motorola (CPOL/CPHA and a level select) or TI (an NSS pulse
/// framing every word, and no CPOL, CPHA, LSBFIRST or software select).
enum class SpiFrameFormat : uint8_t { motorola = 0, ti = 1 };

/**
 * ES0206 2.12.4 / ES0287 2.11.4 / ES0298's twin, table 5: the highest APB
 * frequency at which a MASTER's last received bit is still captured, per
 * the SCK pad's OSPEEDR class at a 30 pF load. Above it the last bit of
 * each received frame may keep the previous pattern's value, and a CRC
 * over such data may report a false error. `for_i2s` gives the I2S
 * column, which is half as forgiving.
 */
constexpr uint32_t spi_errata_apb_ceiling_hz(PinSpeed sck_speed, bool for_i2s = false) {
    switch (sck_speed) {
        case PinSpeed::very_high:
        case PinSpeed::high:   return for_i2s ? 42'000'000u : 84'000'000u;
        case PinSpeed::medium: return for_i2s ? 35'000'000u : 75'000'000u;
        case PinSpeed::low:    return for_i2s ? 16'000'000u : 25'000'000u;
    }
    return 0u;
}

/// The slew class a host's SCK pad takes when the program names none:
/// `medium`, the class a bus of wires carries, at every APB rate at which
/// the table above allows it; `high` above that rate (75 MHz), the table's
/// next row. Above 84 MHz no row covers the rate and `high` stays: the
/// table gives `very_high` the same figure.
constexpr PinSpeed spi_default_sck_speed(uint32_t apb_hz) {
    return apb_hz <= spi_errata_apb_ceiling_hz(PinSpeed::medium) ? PinSpeed::medium : PinSpeed::high;
}

/// The same for a clock: at the instance's APB rate, and for a dynamic
/// clock at the fastest APB rate among the rates of its pack - which need
/// not be the fastest core's, the APB prescaler following the rate. A
/// constant of the Clock type: init() loads it, nothing is computed there.
template <typename Clock>
consteval PinSpeed spi_default_sck_speed_for(bool on_apb2) {
    if constexpr (Clock::is_static) {
        return spi_default_sck_speed(apb_hz(Clock{}, on_apb2));
    } else {
        uint32_t fastest = 0;
        for (uint8_t i = 0; i < Clock::rate_count; ++i) {
            const uint32_t hz = on_apb2 ? Clock::rate_pclk2_hz(i) : Clock::rate_pclk1_hz(i);
            fastest = hz > fastest ? hz : fastest;
        }
        return spi_default_sck_speed(fastest);
    }
}

struct SpiConfig {
    SpiRole role = SpiRole::host;
    SpiMode mode = SpiMode::mode0;
    SpiClock clock = SpiClock::div16;
    SpiDataSize bits = SpiDataSize::bits8;
    bool lsb_first = false;
    SpiNss nss = SpiNss::software;
    SpiDirection direction = SpiDirection::full_duplex;
    SpiFrameFormat frame_format = SpiFrameFormat::motorola;
    bool crc = false;
    uint16_t crc_polynomial = 0x0007u;   ///< the reset value; MUST be odd
    bool dma_transmit = false;
    bool dma_receive = false;
};

/**
 * The refusals the chapter and the errata owe:
 *  - AN EVEN CRC POLYNOMIAL computes the wrong checksum on every part
 *    with an errata sheet on the desk, and zero is even too;
 *  - SSOE IS A HOST'S: a client has no NSS output to enable;
 *  - TI MODE USES NEITHER the software select nor LSBFIRST (28.5.1's
 *    notes on SSM, SSI and LSBFIRST), so a configuration that names one
 *    beside it is a statement the silicon will not honour.
 */
constexpr bool spi_config_valid(const SpiConfig& c) {
    if (c.crc && (c.crc_polynomial % 2u) == 0u) {
        return false;
    }
    if (c.role == SpiRole::client && c.nss == SpiNss::hardware_output) {
        return false;
    }
    if (c.frame_format == SpiFrameFormat::ti && (c.lsb_first || c.nss == SpiNss::software)) {
        return false;
    }
    return true;
}

/// What CR1 holds for a configuration, SPE and CRCNEXT clear.
constexpr uint32_t spi_cr1_of(const SpiConfig& c) {
    uint32_t v = 0;
    if (spi_mode_cpha(c.mode)) { v |= SPI_CR1_CPHA; }
    if (spi_mode_cpol(c.mode)) { v |= SPI_CR1_CPOL; }
    if (c.role == SpiRole::host) { v |= SPI_CR1_MSTR; }
    v |= static_cast<uint32_t>(c.clock) << SPI_CR1_BR_Pos;
    if (c.lsb_first) { v |= SPI_CR1_LSBFIRST; }
    if (c.nss == SpiNss::software) {
        v |= SPI_CR1_SSM;
        // A host under SSM must hold SSI HIGH or it faults itself
        // (28.3.10: SSI low on a master is a mode fault); a client under
        // SSM keeps it low, which is "selected".
        if (c.role == SpiRole::host) { v |= SPI_CR1_SSI; }
    }
    if (c.bits == SpiDataSize::bits16) { v |= SPI_CR1_DFF; }
    if (c.crc) { v |= SPI_CR1_CRCEN; }
    switch (c.direction) {
        case SpiDirection::full_duplex:     break;
        case SpiDirection::receive_only:    v |= SPI_CR1_RXONLY; break;
        case SpiDirection::half_duplex_out: v |= SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE; break;
        case SpiDirection::half_duplex_in:  v |= SPI_CR1_BIDIMODE; break;
    }
    return v;
}

/// What CR2 holds for a configuration, the interrupt enables kept apart.
constexpr uint32_t spi_cr2_of(const SpiConfig& c) {
    uint32_t v = 0;
    if (c.nss == SpiNss::hardware_output) { v |= SPI_CR2_SSOE; }
    if (c.frame_format == SpiFrameFormat::ti) { v |= SPI_CR2_FRF; }
    if (c.dma_transmit) { v |= SPI_CR2_TXDMAEN; }
    if (c.dma_receive) { v |= SPI_CR2_RXDMAEN; }
    return v;
}

/// Whether a configuration is a MASTER RECEIVE-ONLY one - the shape whose
/// BSY flag the manual (28.3.7) keeps low and the errata calls unreliable.
constexpr bool spi_master_receive_only(const SpiConfig& c) {
    return c.role == SpiRole::host &&
           (c.direction == SpiDirection::receive_only || c.direction == SpiDirection::half_duplex_in);
}

// =============================================================================
// Spi<n>: the resource, SPI face
// =============================================================================

/**
 * One SPI instance, register by register. Every verb stores what it names
 * and nothing else; a verb whose combination the chapter or an errata
 * declares wrong refuses (false, nothing written). The tasks below are
 * written on these verbs; a program that wants the chapter beyond a bus
 * transaction - a CRC-checked link, a TI-framed one, a receive-only
 * stream - reaches them here.
 */
template <uint8_t n>
struct Spi {
    static_assert(spi_present(n),
                  "brio Spi: this device has no SPI instance of that number (the device "
                  "header declares no SPIn_BASE for it)");

    Spi() = delete;

    static constexpr uint8_t number = n;
    static constexpr bool on_apb2 = spi_on_apb2(n);
    static constexpr IRQn_Type irq = spi_irq(n);
    /// Whether this instance wears the I2S face at all on this part class
    /// (stm32f4/device_tables.hpp: the manuals' memory maps, not the
    /// header, and a class whose manual was not read answers false).
    static constexpr bool has_i2s = spi_i2s_capable(n);

    static SPI_TypeDef& regs() { return *reinterpret_cast<SPI_TypeDef*>(spi_base(n)); }

    // ---- the gate and the reset ------------------------------------------------
    static void bus_clock(bool on) {
        if constexpr (on_apb2) {
            Rcc::apb2_clock(spi_clock_mask(n), on);
        } else {
            Rcc::apb1_clock(spi_clock_mask(n), on);
        }
    }
    static bool bus_clock() {
        if constexpr (on_apb2) {
            return Rcc::apb2_clock(spi_clock_mask(n));
        } else {
            return Rcc::apb1_clock(spi_clock_mask(n));
        }
    }
    /// Every register to its reset value through the RCC's reset line.
    static void reset() {
        if constexpr (on_apb2) {
            Rcc::apb2_reset(spi_clock_mask(n));
        } else {
            Rcc::apb1_reset(spi_clock_mask(n));
        }
    }

    // ---- the configuration -------------------------------------------------------
    /**
     * The whole configuration, with SPE clear on the way in (DFF and CRCEN
     * are enable-protected, 28.5.1). Refused by spi_config_valid()'s rules;
     * the interrupt enables in CR2 are kept as they are.
     *
     * ERRATA 2.12.2: writing MSTR while the block stands in a CLIENT
     * receive-only or bidirectional-receive configuration starts the
     * communication clock even with SPE clear. So a move from such a state
     * to a host one pulses the RCC reset first - which is the errata's own
     * first workaround and costs nothing on the ordinary path, where the
     * block is not a client at all.
     */
    static bool configure(const SpiConfig& c) {
        if (!spi_config_valid(c)) {
            return false;
        }
        SPI_TypeDef& r = regs();
        const uint32_t cr1 = r.CR1;
        const bool was_client_receiving =
            (cr1 & SPI_CR1_MSTR) == 0u &&
            ((cr1 & SPI_CR1_RXONLY) != 0u ||
             ((cr1 & SPI_CR1_BIDIMODE) != 0u && (cr1 & SPI_CR1_BIDIOE) == 0u));
        if (c.role == SpiRole::host && was_client_receiving) {
            const uint32_t keep = r.CR2 & (SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
            reset();
            r.CR2 = keep;
        }
        r.CR1 = cr1 & ~SPI_CR1_SPE;
        if (c.crc) {
            r.CRCPR = c.crc_polynomial;
        }
        r.CR1 = spi_cr1_of(c);
        r.CR2 = (r.CR2 & (SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE)) | spi_cr2_of(c);
        return true;
    }

    static void enable() { regs().CR1 |= SPI_CR1_SPE; }
    static bool enabled() { return (regs().CR1 & SPI_CR1_SPE) != 0u; }

    /**
     * 28.3.8's disable procedure, with ES0206 2.12.1 folded in: in a
     * transmitting configuration wait for TXE and then for BSY to fall
     * before dropping SPE; in MASTER RECEIVE-ONLY do not look at BSY at
     * all, because the flag is kept low there by design and unreliable by
     * errata. The manual's first step - wait for RXNE, to take the last
     * frame - is the CALLER'S: the engine above has already read it, and
     * waiting here would hang on a frame nobody is going to send. Each
     * wait is bounded; false says one ran out and SPE was dropped anyway.
     */
    static bool disable() {
        bool ok = true;
        if (enabled() && !master_receive_only()) {
            ok = wait_until([] { return tx_empty(); }, frame_spins) && wait_until([] { return !busy(); }, frame_spins);
        }
        regs().CR1 &= ~SPI_CR1_SPE;
        return ok;
    }

    static bool master_receive_only() {
        const uint32_t cr1 = regs().CR1;
        if ((cr1 & SPI_CR1_MSTR) == 0u) {
            return false;
        }
        return (cr1 & SPI_CR1_RXONLY) != 0u ||
               ((cr1 & SPI_CR1_BIDIMODE) != 0u && (cr1 & SPI_CR1_BIDIOE) == 0u);
    }

    /// BIDIOE alone: the line's direction inside bidirectional mode, the
    /// one configuration bit the chapter lets a program flip while the
    /// block runs - what a three-wire device (a command out, an answer
    /// back on the same pad) needs between its two phases. Clearing it on
    /// a MASTER also starts a continuous receive, so the caller's next
    /// business is 28.3.8's stop.
    ///
    /// THE PAD IS THE CALLER'S TO TURN ROUND, and it must: this bit stops
    /// the SHIFTER from driving and not the pad's output stage, so a pad
    /// left as a push-pull alternate function keeps the line driven and
    /// the device's answer never arrives (measured - docs/stm32f4/spi.md).
    /// The receive window wants the pad in its alternate function still,
    /// but OPEN DRAIN with a pull-up; a plain input takes the peripheral's
    /// input away with the output.
    static void bidirectional_output(bool transmitting) {
        if (transmitting) {
            regs().CR1 |= SPI_CR1_BIDIOE;
        } else {
            regs().CR1 &= ~SPI_CR1_BIDIOE;
        }
    }
    static bool bidirectional() { return (regs().CR1 & SPI_CR1_BIDIMODE) != 0u; }

    // ---- data ---------------------------------------------------------------------
    /// 28.5 opens with the access rule: "the peripheral registers must be
    /// accessed by half-words (16 bits) or words (32 bits)". A frame goes
    /// out as ONE WORD store whatever DFF says - the buffer behind DR is
    /// one frame wide, and in 8-bit mode only DR[7:0] is used. (A byte
    /// store is what the DMA engines do, and the request mapping is what
    /// makes that legal for them: it is a stream's access width, not a
    /// core access to the register.)
    static void data(uint16_t v) { regs().DR = v; }
    /// Read one frame, which is also what clears RXNE.
    static uint16_t data(SpiDataSize bits) {
        return static_cast<uint16_t>(regs().DR) & spi_frame_mask(bits);
    }
    static uint16_t data() { return static_cast<uint16_t>(regs().DR); }
    static void data8(uint8_t v) { data(v); }
    static uint8_t data8() { return static_cast<uint8_t>(regs().DR); }
    static volatile uint32_t* data_address() { return &regs().DR; }

    static bool rx_ready() { return (regs().SR & SPI_SR_RXNE) != 0u; }
    static bool tx_empty() { return (regs().SR & SPI_SR_TXE) != 0u; }
    static bool busy() { return (regs().SR & SPI_SR_BSY) != 0u; }
    static uint32_t status() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }

    /// Throw away whatever the receive buffer holds, and the OVR it may
    /// have raised: the DR read then the SR read IS the overrun's own
    /// clearing sequence (28.3.10).
    static void flush_rx() {
        (void)regs().DR;
        (void)regs().SR;
    }

    // ---- the errors and their sequences (28.3.10) ---------------------------------
    static bool overrun() { return (regs().SR & SPI_SR_OVR) != 0u; }
    /// A DR read followed by an SR read, in that order.
    static void clear_overrun() {
        (void)regs().DR;
        (void)regs().SR;
    }
    static bool mode_fault() { return (regs().SR & SPI_SR_MODF) != 0u; }
    /**
     * 28.3.10's MODF sequence (RM0390 26.3.13 on the F446, the same
     * words): "Make a read or write access to the SPI_SR register while
     * the MODF bit is set. Then write to the SPI_CR1 register." MODF has
     * also cleared SPE and MSTR, and the silicon refuses to set either
     * again until the sequence has run - so the caller reconfigures after
     * it.
     *
     * The two steps are kept adjacent: CR1 is read BEFORE the SR access
     * and the value kept is written back, so no other access to the block
     * falls between step one and step two (`CR1 = CR1` would load CR1
     * between them). The chapter does not forbid such an access, but a
     * QingKe part of the same SPI generation leaves MODF standing after
     * one (brio/ch32vx03/spi.hpp), and the strict order costs nothing.
     * Measured on the STM32F446RE by test_stm32f4_spi's letter d (SPI2,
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
     * any prescaler. On the STM32F446RE the first read already finds it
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
    static bool crc_error() { return (regs().SR & SPI_SR_CRCERR) != 0u; }
    /// The one rc_w0 bit of this register: a zero written into it.
    static void clear_crc_error() { regs().SR = ~SPI_SR_CRCERR; }
    /// TI slave framing, and the I2S slave's desynchronization: one flag,
    /// cleared by reading SR.
    static bool frame_error() { return (regs().SR & SPI_SR_FRE) != 0u; }
    static void clear_frame_error() { (void)regs().SR; }

    // ---- the CRC unit (28.3.6) -----------------------------------------------------
    /// The polynomial. Refused when even (the errata) and while the unit
    /// is enabled - CRCEN's own note wants SPE clear for a CRC change, and
    /// this register is the divisor the running calculation uses.
    static bool crc_polynomial(uint16_t poly) {
        if ((poly % 2u) == 0u || enabled()) {
            return false;
        }
        regs().CRCPR = poly;
        return true;
    }
    static uint16_t crc_polynomial() { return static_cast<uint16_t>(regs().CRCPR); }
    /// CRCEN. Writing a one RESETS both CRC registers (28.3.6), which is
    /// also the chapter's way of clearing a stale calculation between two
    /// client selections. Refused while SPE stands.
    static bool crc_enable(bool on) {
        if (enabled()) {
            return false;
        }
        if (on) {
            regs().CR1 |= SPI_CR1_CRCEN;
        } else {
            regs().CR1 &= ~SPI_CR1_CRCEN;
        }
        return true;
    }
    static bool crc_enabled() { return (regs().CR1 & SPI_CR1_CRCEN) != 0u; }
    /// CRCNEXT: the frame after the one just written is the CRC. In full
    /// duplex or transmit-only it is written IMMEDIATELY after the last
    /// data goes into DR; in receive-only, after the second-to-last frame
    /// has arrived. Under DMA it is not used at all - the block sends and
    /// checks the pattern by itself (28.3.9).
    static void crc_next() { regs().CR1 |= SPI_CR1_CRCNEXT; }
    static bool crc_next_pending() { return (regs().CR1 & SPI_CR1_CRCNEXT) != 0u; }
    /// A read while BSY stands "could return an incorrect value" (28.5.6).
    static uint16_t rx_crc() { return static_cast<uint16_t>(regs().RXCRCR); }
    static uint16_t tx_crc() { return static_cast<uint16_t>(regs().TXCRCR); }

    // ---- the chip select ------------------------------------------------------------
    /// SSI, for a configuration under SSM: high is "not selected" on a
    /// host (and what keeps it a host - a low SSI is a mode fault), low
    /// selects a client.
    static void software_select(bool selected) {
        if (selected) {
            regs().CR1 &= ~SPI_CR1_SSI;
        } else {
            regs().CR1 |= SPI_CR1_SSI;
        }
    }
    static bool software_selected() { return (regs().CR1 & SPI_CR1_SSI) == 0u; }
    /// SSOE: the NSS pad driven by a host while SPE is set. "The cell
    /// cannot work in a multimaster environment" once it is on.
    static void nss_output(bool on) {
        if (on) {
            regs().CR2 |= SPI_CR2_SSOE;
        } else {
            regs().CR2 &= ~SPI_CR2_SSOE;
        }
    }
    static bool nss_output() { return (regs().CR2 & SPI_CR2_SSOE) != 0u; }

    // ---- DMA and interrupts -----------------------------------------------------------
    static void dma_requests(bool tx, bool rx) {
        uint32_t v = regs().CR2 & ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
        if (tx) { v |= SPI_CR2_TXDMAEN; }
        if (rx) { v |= SPI_CR2_RXDMAEN; }
        regs().CR2 = v;
    }
    /// The word a host on the engines raises around a block and drops at
    /// its end: the two DMA requests and ERRIE in ONE store of CR2, ERRIE up
    /// while either request is. A receive stream starved past two frames'
    /// time finds the one-frame buffer full, OVR (RM0383 20.3.10), and the block's
    /// count can then never reach zero; ERRIE carries the overrun to the
    /// instance's vector.
    static void engine_requests(bool tx, bool rx) {
        uint32_t v = regs().CR2 & ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);
        if (tx) { v |= SPI_CR2_TXDMAEN; }
        if (rx) { v |= SPI_CR2_RXDMAEN; }
        if (tx || rx) { v |= SPI_CR2_ERRIE; }
        regs().CR2 = v;
    }
    static void dma_transmit(bool on) { bit(regs().CR2, SPI_CR2_TXDMAEN, on); }
    static void dma_receive(bool on) { bit(regs().CR2, SPI_CR2_RXDMAEN, on); }

    static void rxne_interrupt(bool on) { bit(regs().CR2, SPI_CR2_RXNEIE, on); }
    static bool rxne_interrupt() { return (regs().CR2 & SPI_CR2_RXNEIE) != 0u; }
    static void txe_interrupt(bool on) { bit(regs().CR2, SPI_CR2_TXEIE, on); }
    static void error_interrupt(bool on) { bit(regs().CR2, SPI_CR2_ERRIE, on); }

    /**
     * The instance's ONE interrupt body - call from its vector. Returns
     * the raised sources that are ENABLED (table 126): RXNE and TXE under
     * their own enables, and the five error flags under ERRIE. It
     * CONSUMES NOTHING - every one of those flags is cleared by a
     * sequence only the owner can decide to run (a DR read takes a frame,
     * a CR1 write re-states a configuration).
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t sr = regs().SR;
        const uint32_t cr2 = regs().CR2;
        uint32_t up = 0;
        if ((cr2 & SPI_CR2_RXNEIE) != 0u && (sr & SPI_SR_RXNE) != 0u) { up |= SpiFlag::rxne; }
        if ((cr2 & SPI_CR2_TXEIE) != 0u && (sr & SPI_SR_TXE) != 0u) { up |= SpiFlag::txe; }
        if ((cr2 & SPI_CR2_ERRIE) != 0u) { up |= sr & SpiFlag::errors; }
        return up;
    }

private:
    static void bit(volatile uint32_t& r, uint32_t mask, bool on) {
        if (on) {
            r |= mask;
        } else {
            r &= ~mask;
        }
    }

    /// A bounded wait: true when the condition came, false when `spins`
    /// turns ran out first (a bus whose clock never runs must not hang
    /// the kernel).
    template <typename Pred>
    static bool wait_until(Pred pred, uint32_t spins) {
        for (; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

public:
    /**
     * disable()'s budget, derived from what it waits for: TXE within the
     * frame in flight, BSY at the end of the next - each wait one frame at
     * most. The slowest frame this generator makes is 16 bits (CR1.DFF) of
     * 256 PCLK cycles (CR1.BR, RM0390 26.7.1), the core at most 16 HCLK
     * cycles to one PCLK cycle (RCC_CFGR.PPRE1/PPRE2, 6.3.3), and a turn of
     * the polling loop never under 7 core cycles (the release listing: a
     * load of SR, a test, an untaken branch, a decrement and a taken
     * branch, 2 + 1 + 1 + 1 + 2 on the Cortex-M4, ARM DDI 0439B 3.3.1). A
     * CLIENT's frame is its host's, which this chip cannot bound: the same
     * budget covers a host no slower than this generator's slowest rung at
     * this chip's PCLK.
     */
    static constexpr uint32_t poll_turn_cycles = 7u;
    static constexpr uint32_t frame_spins = (16u * 256u * 16u + poll_turn_cycles - 1u) / poll_turn_cycles;
    static_assert(frame_spins == 9'363u, "the comment above states the arithmetic");
};

// =============================================================================
// I2s<n>: the resource, I2S face
// =============================================================================

/// I2SCFG[1:0] (28.5.8): what the block is on the audio bus.
enum class I2sMode : uint8_t {
    client_transmit = 0,
    client_receive = 1,
    host_transmit = 2,
    host_receive = 3,
};

constexpr bool i2s_mode_is_host(I2sMode m) {
    return m == I2sMode::host_transmit || m == I2sMode::host_receive;
}
constexpr bool i2s_mode_is_transmit(I2sMode m) {
    return m == I2sMode::host_transmit || m == I2sMode::client_transmit;
}

/// I2SSTD[1:0]: the four audio protocols (28.4.3).
enum class I2sStandard : uint8_t {
    philips = 0,        ///< the I2S Philips standard, WS one clock ahead
    msb_justified = 1,  ///< left justified
    lsb_justified = 2,  ///< right justified
    pcm = 3,            ///< PCM, whose frame length PCMSYNC picks
};

/// DATLEN[1:0]: the data a frame carries.
enum class I2sDataLength : uint8_t { bits16 = 0, bits24 = 1, bits32 = 2 };

/// CHLEN: the channel's width. 28.5.8: the bit "has a meaning only if
/// DATLEN = 00, otherwise the channel length is fixed to 32-bit by
/// hardware whatever the value filled in".
enum class I2sChannelLength : uint8_t { bits16 = 0, bits32 = 1 };

struct I2sConfig {
    I2sMode mode = I2sMode::host_transmit;
    I2sStandard standard = I2sStandard::philips;
    bool pcm_long_frame = false;     ///< PCMSYNC, and only under `pcm`
    I2sDataLength data = I2sDataLength::bits16;
    I2sChannelLength channel = I2sChannelLength::bits16;
    bool clock_idle_high = false;    ///< CKPOL, the steady state of CK
    bool master_clock_out = false;   ///< MCKOE: MCK on its own pad, 256 x FS
    uint8_t div = 2;                 ///< I2SDIV, 2..255 (0 and 1 forbidden)
    bool odd = false;                ///< ODD: the real divider is 2 x div + 1
    bool dma_transmit = false;
    bool dma_receive = false;
};

/// The channel width the silicon really uses: 32 bits whenever the data
/// is wider than 16, whatever CHLEN was written with (28.5.8).
constexpr bool i2s_channel_is_32(const I2sConfig& c) {
    return c.data != I2sDataLength::bits16 || c.channel == I2sChannelLength::bits32;
}

/// The whole divisor the clock generator applies, 28.4.4: the bit clock is
/// I2SxCLK over `2 x I2SDIV + ODD`, and one audio frame is two channels of
/// 16 or 32 bits - or, with MCK out, a fixed 256 x FS.
constexpr uint32_t i2s_frame_factor(bool channel_32, bool master_clock_out) {
    if (master_clock_out) {
        return 256u;   // 16*2*8 and 32*2*4 are both 256 - the MCK = 256 x FS rule
    }
    return channel_32 ? 64u : 32u;
}

/// The sampling frequency a divider pair produces. 0 for a forbidden
/// divider (I2SDIV of 0 or 1).
constexpr uint32_t i2s_fs_hz(uint32_t i2s_clk_hz, uint8_t div, bool odd, bool channel_32,
                             bool master_clock_out) {
    if (div < 2u) {
        return 0u;
    }
    const uint32_t whole = 2u * static_cast<uint32_t>(div) + (odd ? 1u : 0u);
    const uint32_t den = i2s_frame_factor(channel_32, master_clock_out) * whole;
    return den == 0u ? 0u : i2s_clk_hz / den;
}

struct I2sPrescaler {
    uint8_t div = 0;
    bool odd = false;
};

/// The divider pair whose FS is nearest `fs_hz`, or nullopt when the whole
/// divisor would fall outside 4..511 (I2SDIV 2..255 with ODD). The
/// rounding is to nearest, and `i2s_fs_hz` says what really comes out -
/// an audio rate is hardly ever exact and the chapter's own table 127
/// prints the error.
constexpr std::optional<I2sPrescaler> i2s_prescaler_for(uint32_t i2s_clk_hz, uint32_t fs_hz,
                                                        bool channel_32, bool master_clock_out) {
    if (i2s_clk_hz == 0u || fs_hz == 0u) {
        return {};
    }
    const uint32_t unit = i2s_frame_factor(channel_32, master_clock_out) * fs_hz;
    if (unit == 0u) {
        return {};
    }
    const uint32_t whole = (i2s_clk_hz + unit / 2u) / unit;
    if (whole < 4u || whole > 511u) {
        return {};
    }
    return I2sPrescaler{static_cast<uint8_t>(whole / 2u), (whole & 1u) != 0u};
}

/// The refusals the chapter owes: a forbidden divider, and PCM's long
/// frame named outside PCM.
constexpr bool i2s_config_valid(const I2sConfig& c) {
    if (i2s_mode_is_host(c.mode) && c.div < 2u) {
        return false;
    }
    if (c.pcm_long_frame && c.standard != I2sStandard::pcm) {
        return false;
    }
    return true;
}

constexpr uint32_t i2s_i2scfgr_of(const I2sConfig& c) {
    uint32_t v = SPI_I2SCFGR_I2SMOD;
    v |= static_cast<uint32_t>(c.mode) << SPI_I2SCFGR_I2SCFG_Pos;
    v |= static_cast<uint32_t>(c.standard) << SPI_I2SCFGR_I2SSTD_Pos;
    if (c.pcm_long_frame) { v |= SPI_I2SCFGR_PCMSYNC; }
    v |= static_cast<uint32_t>(c.data) << SPI_I2SCFGR_DATLEN_Pos;
    if (c.channel == I2sChannelLength::bits32) { v |= SPI_I2SCFGR_CHLEN; }
    if (c.clock_idle_high) { v |= SPI_I2SCFGR_CKPOL; }
    return v;
}

constexpr uint32_t i2s_i2spr_of(const I2sConfig& c) {
    uint32_t v = c.div;
    if (c.odd) { v |= SPI_I2SPR_ODD; }
    if (c.master_clock_out) { v |= SPI_I2SPR_MCKOE; }
    return v;
}

/**
 * I2s<n> - the same register block in its audio face, and `I2sExt<n>` the
 * FULL-DUPLEX EXTENSION block beside it (28.4.2): a second, always SLAVE,
 * cell that shares the instance's CK and WS and carries the other
 * direction on its own data pad. The part classes that have no extension
 * block do full duplex by pairing two whole instances instead (RM0390
 * 26.6.2), which is why the presence question is asked of the header.
 *
 * WHAT IS SHARED WITH THE SPI FACE AND WHAT IS NOT. The gate, the reset,
 * the vector, DR, SR and CR2's interrupt and DMA enables are one block's
 * and are reached here by the same names; CR1 is not used at all in I2S
 * mode, and I2SCFGR's I2SMOD is what decides which face answers. The CRC
 * unit does not exist here (28.4.10).
 *
 * THE CLOCK IS NOT THE APB'S. An I2S divides I2SxCLK - the audio PLL's R
 * output, an external clock on the I2S_CKIN pad, or on the parts with the
 * RCC_DCKCFGR pair the main PLL's R or the root itself - selected through
 * `Rcc::i2s_source()` and configured through `Rcc::plli2s_configure()`
 * (stm32f4/clock.hpp). The APB clock only has to be fast enough to serve
 * the data register.
 */
template <uint8_t n, bool extension = false>
struct I2s {
    static_assert(spi_present(n),
                  "brio I2s: this device has no SPI instance of that number");
    static_assert(spi_i2s_facts().known,
                  "brio I2s: which instances of this part wear the I2S face is a fact of "
                  "the reference manual and not of the device header, and no manual for "
                  "this part class has been read (stm32f4/device_tables.hpp's "
                  "spi_i2s_facts(): the F405 class, the F42x/F43x class, the F411 and the "
                  "F446 are the classes that are known)");
    static_assert(extension || spi_i2s_capable(n),
                  "brio I2s: this instance has no I2S face on this part class - the "
                  "manual's memory map does not name it SPIn/I2Sn");
    static_assert(!extension || i2s_ext_present(n),
                  "brio I2sExt: this part has no full-duplex extension block for that "
                  "instance (the header declares no I2Snext_BASE); on a part class without "
                  "them, full duplex is two whole instances paired");

    I2s() = delete;

    static constexpr uint8_t number = n;
    static constexpr bool is_extension = extension;
    static constexpr bool on_apb2 = spi_on_apb2(n);
    /// The extension block has no vector of its own: it shares the
    /// instance's (RM0090 table 61 lists SPIn and nothing else).
    static constexpr IRQn_Type irq = spi_irq(n);

    static SPI_TypeDef& regs() {
        return *reinterpret_cast<SPI_TypeDef*>(extension ? i2s_ext_base(n) : spi_base(n));
    }

    // The gate and the reset are the INSTANCE'S - the extension block has
    // neither of its own.
    static void bus_clock(bool on) { Spi<n>::bus_clock(on); }
    static bool bus_clock() { return Spi<n>::bus_clock(); }
    static void reset() { Spi<n>::reset(); }

    /**
     * Write I2SCFGR and I2SPR from a configuration, with I2SE clear on the
     * way in - "for correct operation, these bits should be configured
     * when the I2S is disabled" is written against every field of both
     * registers. Refused by i2s_config_valid()'s rules, and refused
     * outright when a MASTER mode is asked of the extension block, which
     * 28.4.2 says "operate always in slave mode".
     */
    static bool configure(const I2sConfig& c) {
        if (!i2s_config_valid(c)) {
            return false;
        }
        if constexpr (extension) {
            if (i2s_mode_is_host(c.mode)) {
                return false;
            }
        }
        SPI_TypeDef& r = regs();
        r.I2SCFGR &= ~SPI_I2SCFGR_I2SE;
        if constexpr (!extension) {
            // The extension block takes CK and WS from its instance and
            // has no generator: its I2SPR is not written.
            r.I2SPR = i2s_i2spr_of(c);
        }
        r.I2SCFGR = i2s_i2scfgr_of(c);
        r.CR2 = (r.CR2 & ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN)) |
                (c.dma_transmit ? SPI_CR2_TXDMAEN : 0u) | (c.dma_receive ? SPI_CR2_RXDMAEN : 0u);
        return true;
    }

    /// Back to the SPI face: I2SMOD cleared with the block disabled.
    static void select_spi_mode() {
        regs().I2SCFGR &= ~(SPI_I2SCFGR_I2SE | SPI_I2SCFGR_I2SMOD);
    }
    static bool i2s_mode_selected() { return (regs().I2SCFGR & SPI_I2SCFGR_I2SMOD) != 0u; }

    static void enable() { regs().I2SCFGR |= SPI_I2SCFGR_I2SE; }
    static bool enabled() { return (regs().I2SCFGR & SPI_I2SCFGR_I2SE) != 0u; }
    /// The transmitting configurations want the last frame out first
    /// (the SPI face's rule, and the same registers); a receiving one
    /// stops where it stands. Bounded; false says a wait ran out.
    static bool disable() {
        bool ok = true;
        if (enabled() && i2s_mode_is_transmit(mode())) {
            ok = wait_until([] { return tx_empty(); }, slot_spins) && wait_until([] { return !busy(); }, slot_spins);
        }
        regs().I2SCFGR &= ~SPI_I2SCFGR_I2SE;
        return ok;
    }

    static I2sMode mode() {
        return static_cast<I2sMode>((regs().I2SCFGR & SPI_I2SCFGR_I2SCFG_Msk) >> SPI_I2SCFGR_I2SCFG_Pos);
    }

    // ---- the generator ------------------------------------------------------------
    /// I2SDIV and ODD alone, with the block disabled: what a program that
    /// changes the sampling rate and nothing else writes.
    static bool prescaler(uint8_t div, bool odd) {
        if (div < 2u || enabled()) {
            return false;
        }
        regs().I2SPR = (regs().I2SPR & SPI_I2SPR_MCKOE) | div | (odd ? SPI_I2SPR_ODD : 0u);
        return true;
    }
    static uint8_t prescaler_div() { return static_cast<uint8_t>(regs().I2SPR & SPI_I2SPR_I2SDIV); }
    static bool prescaler_odd() { return (regs().I2SPR & SPI_I2SPR_ODD) != 0u; }
    static bool master_clock_out() { return (regs().I2SPR & SPI_I2SPR_MCKOE) != 0u; }

    // ---- data and flags ------------------------------------------------------------
    static void data(uint16_t v) { regs().DR = v; }
    static uint16_t data() { return static_cast<uint16_t>(regs().DR); }
    static volatile uint32_t* data_address() { return &regs().DR; }

    static bool tx_empty() { return (regs().SR & SPI_SR_TXE) != 0u; }
    static bool rx_ready() { return (regs().SR & SPI_SR_RXNE) != 0u; }
    static bool busy() { return (regs().SR & SPI_SR_BSY) != 0u; }
    static uint32_t status() { return regs().SR; }
    /// CHSIDE, refreshed when TXE rises on a transmitter and when a frame
    /// lands on a receiver: false = left, true = right. Meaningless in PCM
    /// and after an underrun or an overrun (28.4.7).
    static bool right_channel() { return (regs().SR & SPI_SR_CHSIDE) != 0u; }

    /// UDR: a client transmitter clocked before software loaded DR.
    /// Cleared by a read of SR.
    static bool underrun() { return (regs().SR & SPI_SR_UDR) != 0u; }
    static void clear_underrun() { (void)regs().SR; }
    /// OVR: a DR read then an SR read, as on the SPI face.
    static bool overrun() { return (regs().SR & SPI_SR_OVR) != 0u; }
    static void clear_overrun() {
        (void)regs().DR;
        (void)regs().SR;
    }
    /// FRE: a client whose master moved WS where it was not expected.
    /// Cleared by a read of SR; recovering means disabling the block and
    /// re-enabling it on the right WS level (28.4.8).
    static bool frame_error() { return (regs().SR & SPI_SR_FRE) != 0u; }
    static void clear_frame_error() { (void)regs().SR; }

    static void dma_requests(bool tx, bool rx) { Spi<n>::dma_requests(tx, rx); }
    static void rxne_interrupt(bool on) { Spi<n>::rxne_interrupt(on); }
    static void txe_interrupt(bool on) { Spi<n>::txe_interrupt(on); }
    static void error_interrupt(bool on) { Spi<n>::error_interrupt(on); }

    /// The raised-and-enabled sources (table 128), consuming nothing.
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t sr = regs().SR;
        const uint32_t cr2 = regs().CR2;
        uint32_t up = 0;
        if ((cr2 & SPI_CR2_RXNEIE) != 0u && (sr & SPI_SR_RXNE) != 0u) { up |= SpiFlag::rxne; }
        if ((cr2 & SPI_CR2_TXEIE) != 0u && (sr & SPI_SR_TXE) != 0u) { up |= SpiFlag::txe; }
        if ((cr2 & SPI_CR2_ERRIE) != 0u) {
            up |= sr & (SpiFlag::overrun | SpiFlag::underrun | SpiFlag::frame_error);
        }
        return up;
    }

private:
    template <typename Pred>
    static bool wait_until(Pred pred, uint32_t spins) {
        for (; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

public:
    /**
     * disable()'s budget for a transmitting configuration, derived from
     * what it waits for: TXE within the channel slot in flight, BSY at the
     * end of the next, each wait one slot at most. A frame (1 / fs) is at
     * most 256 x (2 x I2SDIV + ODD) = 256 x 511 kernel clock cycles (RM0390
     * 26.6.4, the master clock out), a slot half of it. The kernel clock
     * from a PLL is at least 100 MHz / 7 (the VCO's floor over R's ceiling,
     * 6.3.2 and 6.3.23; RM0090's and RM0383's PLLI2S the same), the HSI
     * 16 MHz, so at the stratum's top HCLK of
     * 180 MHz a kernel cycle is at most 13 core cycles; a turn of the
     * polling loop is never under 7 (Spi<n>::frame_spins). An I2S_CKIN
     * input, and the F446's HSE (from 1 MHz in bypass, DS10693 table 37),
     * have no floor this stratum can rely on: a slot past this budget on
     * one of them is the caller's to wait out before disable().
     */
    static constexpr uint32_t slot_spins = (128u * 511u * 13u + 7u - 1u) / 7u;
    static_assert(slot_spins == 121'472u, "the comment above states the arithmetic");
};

/// The full-duplex extension block of instance `n` - a slave-only second
/// cell on the instance's own CK and WS.
template <uint8_t n>
using I2sExt = I2s<n, true>;

// =============================================================================
// The pads
// =============================================================================

/**
 * The four pads an SPI link can claim, each with the alternate function
 * the DATASHEET gives that signal on that pad (AF5 for SPI1, SPI2, SPI4,
 * SPI5 and SPI6, AF6 for SPI3, with per-pad exceptions the tables settle;
 * the I2S signals ride the same pads under the same numbers). MISO and
 * NSS may be left null: a write-only bus needs neither, and the engine's
 * chip select is a GPIO the Request carries.
 */
struct SpiPins {
    PinSel sck{};
    PinSel miso{};
    PinSel mosi{};
    PinSel nss{};
};

/// A link needs SCK, and no two signals may name the same pad.
constexpr bool spi_pins_valid(const SpiPins& p) {
    if (!p.sck.valid()) {
        return false;
    }
    const PinSel all[] = {p.sck, p.miso, p.mosi, p.nss};
    for (uint8_t i = 0; i < 4u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 4u; ++j) {
            if (all[i].valid() && all[j].valid() && all[i].port == all[j].port &&
                all[i].pin == all[j].pin) {
                return false;
            }
        }
    }
    return true;
}

/**
 * The four pads an I2S link can claim: the bit clock, the word select, the
 * data line and the optional master clock output. They are the SPI's pads
 * under other names - CK is SCK's pad, WS is NSS's, SD is MOSI's on the
 * instance and MISO's on the extension block - but a program reads the
 * audio names, so the type spells them.
 */
struct I2sPins {
    PinSel ck{};
    PinSel ws{};
    PinSel sd{};
    PinSel mck{};
};

constexpr bool i2s_pins_valid(const I2sPins& p) {
    if (!p.ck.valid() || !p.ws.valid() || !p.sd.valid()) {
        return false;
    }
    const PinSel all[] = {p.ck, p.ws, p.sd, p.mck};
    for (uint8_t i = 0; i < 4u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 4u; ++j) {
            if (all[i].valid() && all[j].valid() && all[i].port == all[j].port &&
                all[i].pin == all[j].pin) {
                return false;
            }
        }
    }
    return true;
}

/// Two engines on one bus must not name the same STREAM: a stream moves
/// data one way and has one FIFO.
template <typename Tx, typename Rx>
constexpr bool spi_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
    } else {
        return true;
    }
}

/// Whether an engine sits on a cell of the request mapping that really
/// carries instance `n`'s transmit (or receive) request. True for an
/// absent engine, and FALSE on a part class whose request table was not
/// read - a refusal, never a guess.
template <uint8_t n, typename E, bool transmit>
constexpr bool spi_engine_placed() {
    if constexpr (!E::present) {
        return true;
    } else {
        return spi_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
}

// =============================================================================
// SpiHost: the bus engine
// =============================================================================

/// A DMA block the engines could not finish (a transfer error on either
/// stream): the engine's own status code, in the range util/bus_master.hpp
/// leaves to engines.
inline constexpr uint8_t spi_dma_fault = bus_engine_status;
// The other codes this host answers are the vocabulary's
// (util/spi_bus.hpp). spi_stalled: the polled loop's budget ran out - a
// flag it waited for never rose, a block whose clock does not run (the
// gate closed, SPE down, a mode fault that demoted it); the select is
// released, the block reset and reconfigured, and the transaction ends
// there - or the vector's wait for the wire's end ran out, the select
// released and the reset owed to the next start(). spi_rejected: a request
// naming the engines that they cannot carry, or on a host with none,
// refused before the wire; or one a stream refused at its launch.

/**
 * SpiHost<n, pins, TxEngine, RxEngine>
 *
 * The engine SpiBus (util/spi_bus.hpp = BusMaster) drives. Its Request
 * has the shared Request's fields by name (docs/design/spi-bus.md,
 * "Realizations"), the rate and frame size in this family's types and in
 * this family's declaration order: the engine asserts the request's
 * own chip select around the transaction, a COMMAND phase goes out with
 * D/C low and a DATA phase with it high, the data phase has an optional
 * out buffer (null = 0xFF dummies) and an optional in buffer (null = the
 * frames read back are discarded), and every buffer is LENT until the
 * reply lands. The mode, rate and frame size travel per request, so a
 * shared bus serves devices that disagree on them; the bit order is a
 * property of the WIRE and a bus-level verb.
 *
 * THE TWO WAYS (docs/design/spi-bus.md, "Two ways to run a request"):
 *
 * A REQUEST RUNS ON THE ENGINE IT NAMES, whatever its length; no cost
 * decides anything here (docs/stm32f4/spi.md gives the figures as
 * guidance for the program that names one).
 *
 *  - POLLED (`SpiEngine::polled`): the loops below inside start(), at every
 *    length and on every host, the engines never touched, so a polled
 *    request depends on no interrupt vector and runs with interrupts
 *    masked as it does with them enabled.
 *  - DMA (`SpiEngine::dma`): the engines, start() returning false and
 *    dma_isr() ending the transaction. In this order: on a host with no
 *    engines it is refused - start() answers true at once with
 *    spi_rejected in status(), before it touches the block, the select or
 *    the D/C, so nothing reaches the wire; `has_dma` says so at compile
 *    time. An empty request completes on the spot. What the engines cannot
 *    carry is refused the same way, before anything moves: 16-bit frames on
 *    byte engines, a 16-bit frame whose buffer is not half-word aligned,
 *    and a buffer in 0x1000 0000 to 0x1FFF FFFF, the region that opens
 *    with the CCM (engines_carry()). A command phase
 *    followed by a data phase runs in the transmit-only loop inside
 *    start(), then the data phase on the engines - one fixed rule: a
 *    command is short by nature, and a block of its own would cost a
 *    second launch and a second interrupt; a stall there ends the request
 *    as a polled one's does. A command with no data phase is the block.
 *    ONE BUSY CHECK, first of all: a request while this host's own block
 *    is still on the streams is refused spi_rejected (in start()'s returned
 *    SpiStart alone, util/spi_bus.hpp) before the select,
 *    the D/C or the block moves, polled or not - the only check there is,
 *    no other owner holding the streams (docs/design/dma.md, "The
 *    ownership rule"). A block on the engines arms the instance's error
 *    interrupt for its whole tenure (ERRIE, raised and dropped with the
 *    two DMA requests in one store), the instance's line enabled at
 *    init(): a frame the receive stream lost to OVR - a receive stream
 *    starved past two frames' time, measured beside copies of its level
 *    on lower DMA2 streams and beside copies at low - leaves its count
 *    short for ever, and error_isr(), the body the program binds to the
 *    instance's vector, ends the block with spi_dma_fault. A polled
 *    request arms none of the block's interrupts. AT ITS END, OK OR FAILED, A
 *    REQUEST LEAVES THE SELECT AND THE D/C HIGH - a stall in a command
 *    phase and a transfer error included.
 *
 * WHEN A REQUEST ENDS THE WIRE HAS ENDED. The select rises, and start()
 * or dma_isr() answers true, after the last SCK edge, also for a caller
 * that frames the select itself. RXNE rises on the last sampling edge
 * (26.3.9), which in the CPHA = 0 modes is half a bit before the frame's
 * last edge, and BSY falls with it (measured), so neither flag marks the
 * end and no interrupt does; the SCK pad's input does, sampled into IDR
 * every AHB1 cycle in its alternate function (RM0390 7.3.11). Each polled
 * phase's tail and the receive block's completion wait for it to read the
 * mode's idle level - once a phase, never a frame - the loops on the
 * transaction's budget, the vector on a count of polls, one for each core
 * cycle of half a bit at the applied rate plus a margin (wire_ended()); a
 * wait that runs out ends the request spi_stalled, the select released and
 * a reset owed. The wait in the vector holds every other interrupt off for
 * at most half a bit when the edge comes (longer, the whole count, when it
 * does not), and the vector's own entry covers that half bit at /64 and
 * faster on APB1 and at /128 and faster on APB2 (docs/stm32f4/spi.md has
 * the table).
 *
 * THE REQUEST IS LENT FOR THE CALL (util/bus_master.hpp's contract): it
 * lies in a slot of the arbiter's that stays as it is until the dispatch
 * ends. It is read through the reference and copied nowhere, but for the
 * select and the D/C of a request on the engines, the two pads its
 * completion moves. The Request has no padding: 40 bytes on this family.
 *
 * ONE TRANSMIT BUFFER, ONE SHIFTER, ONE RECEIVE BUFFER (26.3.9): TXE
 * rises when the buffer moved into the shifter "during the first bit
 * transmission", RXNE "on the last sampling clock edge" when a frame has
 * been shifted both ways, and "a continuous transmit stream can be
 * achieved if the next data to be transmitted are stored in the Tx
 * buffer while previous frame transmission is still ongoing". THE
 * TRANSMIT-ONLY LOOP USES THAT WRITE-AHEAD: it reads nothing, so nothing
 * of it can be lost, and it keeps the wire's pace (loop_write() below).
 * THE POLLED RECEIVE LOOP DECLINES IT and keeps ONE frame in flight at
 * every rate: a second frame queued behind the one shifting overruns the
 * receive buffer if anything holds the loop from reading frame k longer
 * than one frame time after its RXNE (26.3.13), and every handler and
 * every preemption can. With one in flight the clock waits for the read,
 * so this host, which owns the clock, cannot lose a frame: a handler or a
 * preemption is a gap on the bus. What that costs is the turn between two
 * frames, bench_stm32f4 letter e's spi.frame lines on the STM32F446RE at
 * 180 MHz, in HCLK cycles a frame over the wire at /4 to /256, modes 0 and 1
 * being the two run: in the CPHA = 0 modes 18
 * to 38 on APB2 and 20 to 56 on APB1 from /4 to /16, nothing at /64 and
 * slower on APB2 or at /32 and slower on APB1, the half bit before the
 * frame's end hiding the turn (RXNE rises on the last sampling edge,
 * 26.3.9); in the CPHA = 1 modes 38 to 44 on APB2 and 56 to 68 on APB1 at
 * every rate, the figures moving with the image's layout. The D/C boundary needs nothing more: the first data frame is
 * written only after the last command frame came back, because a frame
 * preloaded into the Tx buffer goes out the moment the one before it ends,
 * before D/C could move.
 *
 * `apply()` IS ONE COMPARE. CR1's CPOL and CPHA ARE the mode's two bits
 * in the mode's own order, BR the rate's three at bit 3 and DFF the
 * width's at bit 11, so a request's three fields fold into the CR1 word
 * with two shifts and two ors, and the word is compared with the one
 * applied; on a change the block pays 26.3.10's disable (TXE, then BSY)
 * and an enable, because DFF "should be written only when SPE is 0" and
 * BR, CPOL and CPHA "should not be changed when communication is
 * ongoing" (26.7.1).
 *
 * THE RECEIVE BUFFER IS NOT FLUSHED PER REQUEST. The receive loop and the
 * receive stream read every frame they clock and the transmit-only loop
 * clears what stands at its tail, so nothing stands in the buffer when a
 * transaction ends well; a stall, a spi_dma_fault and recover() reset the
 * block, which empties it, and init() flushes it once.
 *
 * AFTER A STALL OR A TRANSFER ERROR THE NEXT REQUEST STARTS ON A CLEAN BLOCK,
 * whoever calls it, and the program calls nothing: the host does it, because
 * it is the one type there is both in direct use and under the arbiter, and
 * the arbiter goes on to the next waiting request before the requester has
 * run. A stall resets the block inside start(), main context, the select
 * released FIRST: this block drives SCK only while SPE is set, so the RCC's
 * pulse leaves the pad to whatever else holds the wire and the enable after it
 * drives it again, an edge a device still selected would count (measured with a
 * pull on the wire, docs/stm32f4/spi.md). A transfer
 * error is met in the streams' vector, which decides and does not work: the
 * requests dropped, the streams put away, the select released, a flag saying
 * a reset is owed; the next start() tests that flag first - one load and one
 * branch a request, no call - and pays the reset out of line. The flag is
 * written in the vector only while a transaction is in flight and read and
 * cleared in main context only when none is, so it needs no critical section;
 * prime() pays it too, for a caller that frames the select itself and must
 * have the pad settled before it selects. With a null select the program's own
 * select stands through the stall's reset: the host cannot release what it does
 * not hold. reset_block() is the one sequence, called by the stall, by the
 * owed reset and by recover(), and it waits for nothing: 26.3.10's disable lets
 * a last frame out, and behind a released select nobody wants it. What it
 * cannot do: the pulse does not open a closed clock gate, so there the next
 * request stalls too, on its own budget, and the first one after the gate
 * reopens finds the registers at their reset values and stalls as well, unless
 * recover() ran first (docs/stm32f4/spi.md has both figures).
 *
 * THE ENGINE SLOTS, both or neither (a block is full duplex and its
 * completion is the RECEIVE block's), on cells the request mapping really
 * gives this instance. THE BEAT IS THE FRAME: with engines whose element
 * is uint16_t (DR's width) a request in 16-bit frames runs on them too, a
 * half-word a beat, and a byte request a byte a beat on the same streams;
 * a 16-bit request whose buffer is not half-word aligned - the Request
 * carries bytes - or any 16-bit request over byte engines is refused, as
 * the list above says. ONE INTERRUPT A REQUEST: the transmit stream is
 * armed for its errors alone, because every frame the receive stream took
 * was clocked out first - the receive block's completion proves the
 * transmit block's.
 *
 * FRAMES IN A BYTE BUFFER: one byte per 8-bit frame, two bytes low-first
 * per 16-bit frame, as frame() and store() below read and write it.
 *
 * THE PADS GO OUT AT `medium` where the Config names no class, and SCK
 * at `high` where the instance's APB clock is above 75 MHz. Two facts
 * decide. A fast edge on a bus of wires is an aggressor at the far client:
 * an SCK edge seen twice, a MOSI edge coupled into the clock beside it.
 * And SCK's pad has a floor of its own: its feedback delay decides whether
 * the last received bit is captured, and ES0206 2.12.4's table gives the
 * highest APB rate each class allows. The choice is made when the program
 * compiles, from the Clock type (spi_default_sck_speed_for()); a class the
 * Config names is taken as it is (docs/stm32f4/spi.md, "The pads"). init()
 * writes both pads, once; `sck_speed()` and `mosi_speed()` move them
 * between transactions for a program that weighs the effect.
 */
template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
class SpiHost {
    using S = Spi<n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from stm32f4/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio SpiHost: name both DMA engines or neither - the data phase is "
                  "full-duplex and its completion is the RECEIVE block's");
    static_assert(spi_engines_distinct<TxEngine, RxEngine>(),
                  "brio SpiHost: the transmit and receive engines must use DIFFERENT DMA "
                  "streams - a stream carries one direction and has one FIFO");
    static_assert(spi_engine_placed<n, TxEngine, true>(),
                  "brio SpiHost: the transmit engine's (controller, stream, channel) is not "
                  "a cell this instance's transmit request is wired to - RM0090 tables 43 "
                  "and 44 and their RM0390 / RM0383 twins, keyed per part class in "
                  "stm32f4/device_tables.hpp (a part class whose manual was not read has no "
                  "table, and an engine is refused there rather than guessed)");
    static_assert(spi_engine_placed<n, RxEngine, false>(),
                  "brio SpiHost: the receive engine's (controller, stream, channel) is not a "
                  "cell this instance's receive request is wired to - see the transmit "
                  "engine's message");
    // Each engine's stream is this instance's request's, for the whole
    // image (docs/design/dma.md, "The ownership rule"): another owner on
    // either stream, or this request on another stream, does not compile.
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::rx>>());
    static_assert(spi_pins_valid(pins),
                  "brio SpiHost: these SPI pads are not a link - SCK is required, every pad "
                  "named must be a real pin of a present port, and no two signals may name "
                  "the same pad");
    static_assert(pins.mosi.valid(),
                  "brio SpiHost: a host needs SCK and MOSI; MISO is optional only for a "
                  "write-only bus, and every path reads whatever comes back either way");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<pins.miso.valid() ? pins.miso.port : pins.sck.port,
                        pins.miso.valid() ? pins.miso.pin : pins.sck.pin>;
    using NssPin = Pin<pins.nss.valid() ? pins.nss.port : pins.sck.port,
                       pins.nss.valid() ? pins.nss.pin : pins.sck.pin>;

public:
    SpiHost() = delete;

    using Resource = S;
    static constexpr SpiPins pin_sel = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// Can this host run a request on the engines? The contract's name for
    /// has_engines (docs/design/spi-bus.md): false refuses every request
    /// naming SpiEngine::dma, so a program that posts one asserts it -
    /// `static_assert(Bus::has_dma)`.
    static constexpr bool has_dma = has_engines;

    /// The transaction descriptor, laid out with no padding; a request on the
    /// engines keeps its first two fields to its end, and the rest is spent
    /// inside start().
    struct Request {
        PinRef cs;   ///< asserted low around the transaction: an output
                     ///< the program parks high before the first request
        PinRef dc;   ///< display D/C line; null = no such pin
        /// Phase 1, sent with DC low; LENT until the reply lands.
        Borrowed<const uint8_t, Lease::reply> cmd;
        /// Phase 2 out, null = 0xFF dummies; LENT until the reply lands.
        Borrowed<const uint8_t, Lease::reply> tx;
        /// Phase 2 in, null = discard; LENT until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint16_t len;      ///< phase 2 length, in FRAMES
        uint8_t cmd_len;   ///< in FRAMES (see the class comment)
        SpiDataSize bits = SpiDataSize::bits8;
        /// The engine to run it on (SpiEngine, util/spi_bus.hpp), at any
        /// length: polled, the loop inside start(); dma, the DMA engines,
        /// refused (spi_rejected) on a host with none (has_dma) and where
        /// they cannot carry it (the class comment).
        SpiEngine engine = SpiEngine::polled;
        /// Microseconds between the CS assertion and the first clock -
        /// what a device's datasheet calls CS setup. Spent spinning in
        /// start(), main context; 0 = none.
        uint8_t cs_setup_us = 0;
        /// Per-transaction bus configuration: a shared bus's devices each
        /// name their own, and the engine reprograms the peripheral only
        /// when something CHANGED.
        SpiClock clock = SpiClock::div16;
        SpiMode mode = SpiMode::mode0;
        ReplyTo<SpiDone> reply;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 40u, "brio SpiHost: the Request is laid out without padding");

    // ---- lifecycle ------------------------------------------------------------------

    /// What the bus is, beyond the clock it runs from: the SCK ceiling and
    /// the slew classes of the two pads this end drives (MISO and the
    /// select are inputs here, and an input has no output speed). The
    /// classes are a property of the WIRE - written once by init(), never
    /// per transaction. SCK's, left empty, is chosen from the clock
    /// (spi_default_sck_speed_for()): `medium` up to 75 MHz of APB, `high`
    /// above, where ES0298 2.14.5 and the same item of each part's errata
    /// sheet stop allowing medium. MOSI's is `medium`: no erratum names the
    /// data pad. Medium reaches 25 MHz at 50 pF (DS10693 table 58) and
    /// nothing checks a rate against a class: a bus faster than that, or one
    /// that needs the figures of DS10693 table 63, characterized at high and
    /// above, names its classes here (docs/stm32f4/spi.md, "The pads").
    struct Config {
        uint32_t max_sck_hz = 0;   ///< the ceiling; 0 = none
        std::optional<PinSpeed> sck_speed{};   ///< empty: chosen from the clock
        PinSpeed mosi_speed = PinSpeed::medium;
    };

    /**
     * Bring the instance up as a host: gate, reset, configuration, the
     * engines' binding, pads. A setup verb: main context, after the clock
     * task's init (the rates below are read from the Clock type, not from
     * the hardware) and before the first request. `clock` is the app's
     * Clock tag and the rate the BR field divides is THE INSTANCE'S OWN APB
     * CLOCK, never SYSCLK. `cfg.max_sck_hz` is an optional CEILING for the
     * whole bus, re-resolved on commit(); the two pads go out at the
     * classes `cfg` names, or the defaults its comment gives, whatever a verb
     * set before, and stay there when a dynamic clock changes its rate. A
     * class named below the erratum's for this APB clock is accepted, as
     * sck_speed() accepts it:
     * within_errata_ceiling() answers. A host with engines enables the
     * instance's NVIC line for error_isr() (each instance has a line of its
     * own on this family) and raises the block's error interrupt for each
     * block on the engines; an engineless host leaves the line as it is and
     * arms no interrupt of the block. False when the
     * ceiling cannot be produced at this clock, or the boot configuration
     * is refused.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(clock_follows<Clock, SpiHost>(),
                      "this SpiHost is initialized with a DynamicClock that does not list "
                      "it among its Users: its SCK ceiling would go stale on a clock change");
        wait_ = &delay_bound<Clock>;   // the select's setup, on this clock's own record
        State& s = st_;
        s.ceiling_hz = cfg.max_sck_hz;
        s.sck_speed = cfg.sck_speed.value_or(spi_default_sck_speed_for<Clock>(S::on_apb2));
        s.mosi_speed = cfg.mosi_speed;
        solve_pclk(apb_hz(clock, S::on_apb2), clock_hz(clock));
        if (cfg.max_sck_hz != 0u && !s.ceiling) {
            return false;   // not even PCLK/256 honours it
        }
        S::bus_clock(true);
        S::reset();
        s.applied = boot_config();
        if (!S::configure(s.applied)) {
            return false;
        }
        note_applied();
        s.status = spi_ok;
        s.dma_active = false;
        if constexpr (has_engines) {
            s.reset_owed = false;   // the reset above covers it
            TxEngine::arm(S::data_address(), DmaPriority::high, DmaInterrupts::errors_only);
            arm_rx_engine();
            // The line error_isr() is bound on: nothing of the block's is
            // enabled under it until a block's ERRIE (launch_dma()). The
            // program binds the instance's vector beside the two streams'.
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq)>
                vector_need{};   // util/vector_need.hpp
            Nvic::enable(S::irq);
        }
        // The pads go to the peripheral only now, with the registers
        // already holding the idle polarity: a pad handed over first would
        // park undriven on the bus, and a client watching SCK cannot tell
        // a glitch from an edge. SPE is raised last.
        apply_sck_pad();
        apply_mosi_pad();
        if constexpr (pins.miso.valid()) {
            MisoPin::function(pins.miso.function, {.pull = PinPull::up});
        }
        // THE NSS PAD IS NOT CLAIMED: the boot configuration is
        // SpiNss::software and the pad is free under it - which is what
        // this engine's chip select is, an ordinary GPIO the Request
        // carries. claim_nss_pad() is for a program that moves the
        // resource to a hardware arrangement.
        S::enable();
        S::flush_rx();
        return true;
    }
    /// The shared SpiHost surface: a ceiling alone, both pads at their
    /// default classes (Config).
    template <typename Clock>
    static bool init(Clock clock, uint32_t max_sck_hz = 0) {
        return init(clock, Config{.max_sck_hz = max_sck_hz});
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock
    /// lists. A Request's `clock` is a DIVISION of the instance's APB clock
    /// and scales by itself; what follows the rate is the ceiling's
    /// division and the ratio the vector's wait for the wire's end counts
    /// in (the select's setup reads the clock when it runs: init() bound
    /// it). `hz` is SYSCLK, as every user's verbs take it,
    /// and the APB rate is DERIVED from it (`apb_hz_at`), never read back
    /// from the RCC (the I2C hosts measured what reading it back costs).
    ///
    /// serves() is true for every rate: the ceiling is a run-time figure of
    /// init(), so whether a rate can honour it is prepare()'s question.
    /// prepare(hz) answers, in this order: `busy` while a transfer of this
    /// host is in flight on its engines (its own flag, whatever the block
    /// reads); `ready` for a host that does not hold the block
    /// (holds_block(): never initialized, released, or the instance's
    /// configuration not this host's); `cannot` when `max_sck_hz` was
    /// given and not even the slowest division (APB / 256) stays under it
    /// at `hz` - the one solver init() refuses on, spi_rate_for(); `ready`
    /// otherwise. A `busy` lasts while a request is on the engines: one
    /// that never ends makes the round fail at its deadline. It never waits
    /// and writes nothing, so a commit() that follows a ready prepare()
    /// finds the bus idle. Main context.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t hz) {
        if (st_.dma_active) {
            return ClockReady::busy;   // this host's own transfer, whatever the block reads
        }
        if (!holds_block()) {
            return ClockReady::ready;
        }
        return ceiling_made_at(hz) ? ClockReady::ready : ClockReady::cannot;
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed
    /// its requester the answer clock_lost_status, told once by
    /// clock_lost(); then commit(), which now finds the bus idle. False
    /// when the ceiling cannot be honoured at `hz` (prepare()'s `cannot`):
    /// commit() has then clamped every request to the slowest division,
    /// and the clock's follow_failure() answers failed. Main context;
    /// recover()'s own bounded waits.
    static bool fail_over(uint32_t hz) {
        bool cut = false;
        {
            // The decision under the mask, the work after it: a completion
            // that lands once the engine's state reads idle is no completion
            // (the vector tests that state before it ends a transfer), so
            // the transfer gets one answer, clock_lost_status, never two.
            InterruptGuard guard;
            cut = st_.dma_active;
            if (cut) {
                st_.dma_active = false;
            }
        }
        if (cut) {
            (void)recover();
            clock_lost_ = true;
        }
        const bool made = !holds_block() || ceiling_made_at(hz);
        commit(hz);
        return made;
    }
    /// True once after fail_over() ended a transfer: the program then posts
    /// TransferDone{clock_lost_status} to the bus object that waits for it.
    static bool clock_lost() {
        const bool lost = clock_lost_;
        clock_lost_ = false;
        return lost;
    }
    static inline bool clock_lost_ = false;
    /// The clock has reached `hz`: the APB rate, the ceiling's division
    /// and the wire's-end ratio re-derived for it - three figures and no
    /// register, so a host that was brought up once has them
    /// told the truth whether it holds the block or not (a host never
    /// brought up has none). THE BUS MUST BE IDLE (prepare()'s ready).
    /// Never waits, masks nothing. Two callers reach it with no
    /// prepare() before - the forced commit through fail_over(), and the
    /// landing on the internal oscillator after a switch that failed
    /// (stm32f4/clock.hpp) - so a rate at which no division honours the
    /// ceiling can arrive here: the clamp then holds the SLOWEST division,
    /// APB / 256, the closest to the ceiling this rate has. Never the old
    /// division, which is too fast once the clock has risen, and never no
    /// ceiling at all. Main context.
    static void commit(uint32_t hz) {
        if (st_.pclk_hz == 0u) {
            return;
        }
        const uint32_t pclk = apb_hz_at(hz, S::on_apb2);
        solve_pclk(pclk, hz);
        State& s = st_;
        if (s.ceiling_hz != 0u && !s.ceiling) {
            s.ceiling = SpiClock::div256;
            s.ceiling_code = static_cast<uint8_t>(SpiClock::div256);
        }
    }

    /// The BR code that produces at most `hz` of SCK at the APB clock last
    /// seen - the chooser a device's datasheet limit is spoken to.
    static std::optional<SpiClock> clock_for(uint32_t hz) { return spi_rate_for(st_.pclk_hz, hz); }
    /// What a request at this code really runs at, ceiling included.
    static uint32_t sck_hz(SpiClock c) { return spi_sck_hz(st_.pclk_hz, clamp(c)); }
    static uint32_t max_sck_hz() { return st_.ceiling_hz; }
    static std::optional<SpiClock> ceiling_clock() { return st_.ceiling; }
    /// The rate the BR field divides: this instance's APB clock.
    static uint32_t reference_hz() { return st_.pclk_hz; }
    /// Put the peripheral at this mode, rate and frame size NOW, moving no
    /// data - for callers that frame the select window themselves (Request
    /// .cs null). A mode change is a CPOL FLIP ON THE WIRE and a selected
    /// client counts it as an edge: prime FIRST, then select.
    static void prime(SpiMode m, SpiClock c, SpiDataSize bits = SpiDataSize::bits8) {
        pay_owed_reset();
        apply(m, clamp(c), bits);
    }

    /// The bus's bit order (LSBFIRST): a property of the WIRE, applied
    /// once, not a per-request field. The bus must be idle.
    static bool bit_order(bool lsb_first) {
        State& s = st_;
        if (s.applied.lsb_first == lsb_first) {
            return true;
        }
        s.applied.lsb_first = lsb_first;
        (void)S::disable();
        const bool ok = S::configure(s.applied);
        note_applied();
        S::enable();
        return ok;
    }
    static bool lsb_first() { return st_.applied.lsb_first; }

    /// The SCK pad's slew class, as init() set it (Config::sck_speed, or the
    /// class chosen from the clock); the verb moves it between transactions,
    /// so a program can weigh ES0206 2.12.4's table rather than take it on
    /// trust. The bus must be idle. The next init() sets it again.
    static void sck_speed(PinSpeed sp) {
        st_.sck_speed = sp;
        apply_sck_pad();
    }
    static PinSpeed sck_speed() { return st_.sck_speed; }
    /// The MOSI pad's slew class, Config::mosi_speed from init(). No
    /// erratum names it; a bus of long wires does (the class comment).
    static void mosi_speed(PinSpeed sp) {
        st_.mosi_speed = sp;
        apply_mosi_pad();
    }
    static PinSpeed mosi_speed() { return st_.mosi_speed; }
    /// The APB ceiling this pad speed buys, from the errata's table - and
    /// whether the bus is running under it right now.
    static uint32_t errata_apb_ceiling_hz() { return spi_errata_apb_ceiling_hz(st_.sck_speed); }
    static bool within_errata_ceiling() { return st_.pclk_hz <= errata_apb_ceiling_hz(); }

    // ---- the transfer -----------------------------------------------------------------

    /// Begin a transaction (SpiBus calls it from main context). The request
    /// runs on the engine it names and on no other. True when it ended inside
    /// the call: a polled request, the empty one, a refused one (spi_rejected,
    /// nothing on the wire: a host with no engines, what the engines cannot
    /// carry, the class comment's list, or a select setup the bound wait would
    /// not serve, judged before the select moves or refused once it fell) and
    /// one whose command loop stalled.
    /// False when the engines have it and dma_isr() will end it, a TransferDone
    /// following - exactly util/bus_master.hpp's engine contract. True is
    /// "ended", not "succeeded": a polled request whose budget ran out returns
    /// true with the select released, the block reset and status() =
    /// spi_stalled, so a caller driving the engine without the arbiter reads
    /// status() and calls nothing else. WHEN IT ENDS THE WIRE HAS ENDED: an
    /// answer, true here or true from dma_isr(), comes after the last SCK edge
    /// (the class comment). A reset a transfer error left owed is paid here,
    /// first.
    static SpiStart start(const Request& r) {
        // THE ONE BUSY CHECK (docs/design/spi-bus.md, "One busy check, before
        // anything moves"): this host's own transfer still on the engines refuses
        // the request, whichever engine it names, before the block, the select or
        // the D/C moves - one load and a branch, on a host with engines. The
        // refusal is the returned value alone: status() is the word the running
        // transfer's interrupt writes, and a refusal stored there could be
        // overwritten before the caller read it (util/spi_bus.hpp's SpiStart).
        if constexpr (has_engines) {
            if (st_.dma_active) [[unlikely]] {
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
        State& s = st_;
        // THE ONE BUSY CHECK is start()'s, ahead of this body (it stores nothing:
        // util/spi_bus.hpp's SpiStart).
        pay_owed_reset();
        if constexpr (!has_dma) {
            if (r.engine == SpiEngine::dma) {
                // This host has no engines: refused before the block, the
                // select or the D/C is touched, so nothing reaches the wire.
                s.status = spi_rejected;
                return true;
            }
        }
        s.status = spi_ok;
        // cmd_len is a byte and len sixteen bits: the sum needs seventeen, or
        // a request of 65536 frames would read as a request of none.
        const uint32_t total = static_cast<uint32_t>(r.cmd_len) + r.len;
        if (total == 0u) {
            return true;
        }
        // A setup the bound wait would refuse refuses the request, before
        // anything moves (the class comment's paragraph on cs_setup_us).
        if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, false)) [[unlikely]] {
            s.status = spi_rejected;
            return true;
        }
        if constexpr (has_dma) {
            if (r.engine == SpiEngine::dma) {
                return start_engines(r);   // false: dma_isr() is the completion edge
            }
        }

        // Polled. The SPI's own interrupts are never armed by this host, so no
        // handler steals a frame; global interrupts STAY ENABLED. One budget
        // bounds the whole transaction.
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        const bool wide = spi_frame_is_halfword(r.bits);
        uint32_t budget = budget_for(total);
        bool ok = true;
        if (r.cmd_len != 0u) {
            ok = loop_write(r.cmd.get(), r.cmd_len, wide, budget);
            r.dc.set();
        }
        if (ok && r.len != 0u) {
            if (r.rx.get() == nullptr) {
                ok = loop_write(r.tx.get(), r.len, wide, budget);
            } else {
                ok = loop_read(r.tx.get(), r.rx.get(), r.len, wide, budget);
            }
        }
        if (!ok) [[unlikely]] {
            stalled(r.cs, r.dc);
            return true;
        }
        r.cs.set();
        return true;
    }

    /// The DMA streams' interrupt body - call from BOTH streams' vectors
    /// (one vector per stream on this family, shared with nothing), and
    /// from nowhere else. The transmit stream interrupts for an error
    /// alone; a transfer error on either ends the transaction with
    /// spi_dma_fault, the requests dropped, the streams put away and the
    /// select released here, and the block's reset left to the next start()
    /// (the class comment). The receive block's completion ends the
    /// transaction: this body waits in the vector for the SCK pad's idle
    /// level, the wire's end, every other interrupt held off for half a bit
    /// at most when the edge comes and for the bound's polls when it does not
    /// (wire_ended(); docs/stm32f4/spi.md has the table by rate), then raises
    /// D/C and the select. spi_ok; spi_stalled, a reset owed, if the pad did
    /// not reach its idle level within that bound.
    /// Compiles away on an engineless host. True when the transaction just
    /// completed: the edge the program's glue posts TransferDone{status()} on,
    /// after the wire's last edge.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            if ((tx & TxEngine::flag_error) != 0u && st_.dma_active) {
                (void)TxEngine::abandon();
                finish_dma(spi_dma_fault);
                return true;
            }
            const uint8_t rx = RxEngine::service();
            if (rx != 0u && st_.dma_active) {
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
    /// that vector (SPI1_IRQHandler ... SPI6_IRQHandler), the program's
    /// binding, and from nowhere else. A receive stream starved past two
    /// frames' time - by a stream of its own level on a lower number of its
    /// controller, such as a copy armed above the rule's low, or by the
    /// arbitration's latency under copies (measured on the STM32F411CE at
    /// PCLK2/2, docs/stm32f4/spi.md) - finds the one-frame receive buffer
    /// full: OVR (RM0383 20.3.10), that frame lost, and the block's count can
    /// then never reach zero, so its completion never comes. So a block on
    /// the engines raises ERRIE with the two requests for its whole tenure,
    /// init() enables the instance's line, and this body ends such a block
    /// with spi_dma_fault: requests and ERRIE down, the streams put away, the
    /// select released and the reset owed to the next start(), as a transfer
    /// error leaves it. A mode fault ends the block the same way: MODF takes
    /// SPE and MSTR away, and no frame comes for the receive count. A CRCERR
    /// a program left standing from its own use of the resource is cleared
    /// (the host's blocks run with CRCEN off and raise none) and ERRIE kept;
    /// an entry with no block on the engines drops ERRIE, there being nothing
    /// to guard. Masks nothing; one load of SR and at most one store. True
    /// when the transaction just ended: the edge the glue posts
    /// TransferDone{status()} on. Compiles away on an engineless host.
    [[gnu::always_inline]] static bool error_isr() {
        if constexpr (has_engines) {
            const uint32_t sr = S::status();
            if (st_.dma_active) {
                if ((sr & (SPI_SR_OVR | SPI_SR_MODF)) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((sr & SPI_SR_CRCERR) != 0u) {
                    S::clear_crc_error();   // rc_w0: the one write that clears it
                }
            } else {
                S::error_interrupt(false);   // no block on the engines: nothing to guard
            }
        }
        return false;
    }

    /// The engine's status, for the TransferDone payload: read in the
    /// vector right after dma_isr() or error_isr() answered true, or after a
    /// start() that answered true.
    static uint8_t status() { return st_.status; }

    /// Put the ENGINE back where start() is legal: the select of the last
    /// transaction on the engines released FIRST, the engines put away and
    /// re-claimed, the peripheral reset and reconfigured to the applied state.
    /// The verb a timed SpiBus calls on a transaction that never answered; a
    /// program may call it with the bus idle, and owes it after nothing: a
    /// stall and a transfer error need no call (the class comment). Waits for
    /// nothing. False when the block did not come back, its enable reading
    /// clear after the reset: a closed clock gate, which the pulse cannot open.
    static bool recover() {
        State& s = st_;
        // The block in flight dropped before its streams stop (DmaStream::
        // stop()'s order): a completion that raced the stop then finds no
        // block on the engines and ends nothing.
        s.dma_active = false;
        s.t.cs.set();
        s.t.dc.set();   // the end of a request, however it ended: both high
        if constexpr (has_engines) {
            S::engine_requests(false, false);
            (void)TxEngine::abandon();
            arm_rx_engine();
            s.reset_owed = false;   // paid below
        }
        return reset_block();
    }

    /// Give the instance back: the streams stopped, the block disabled,
    /// its clock closed, the pads to analog - no reset pulse. A request
    /// TXDMAEN or RXDMAEN raised is held through the gated clock while the
    /// bit stands (an abandoned block leaves it so), and a stream on its
    /// cell would take a stray item (docs/stm32f4/dma.md, "A released
    /// requester"): init() starts from the reset line, which takes it away
    /// before the streams are armed again (docs/design/dma.md, the release
    /// contract). For an idle bus, from setup or the arbiter's dispatch; a
    /// block still on the engines is dropped before the streams stop - no
    /// completion is reported for it, and its select and D/C go high.
    static void release() {
        if constexpr (has_engines) {
            if (st_.dma_active) {
                // Dropped first (DmaStream::stop()'s order): a completion that
                // raced the stop finds no block on the engines and ends nothing.
                st_.dma_active = false;
                st_.t.cs.set();
                st_.t.dc.set();
            }
            st_.reset_owed = false;   // init()'s reset covers it
            Nvic::disable(S::irq);    // error_isr()'s line, enabled again by init()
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
    }

    /// Hand the NSS pad to the peripheral - only for a program that has
    /// moved the resource to a hardware arrangement. The task's own
    /// transactions never use it. The pad goes out at `medium`, the default
    /// of the data pads: no erratum names it.
    static void claim_nss_pad(bool on) {
        if constexpr (pins.nss.valid()) {
            if (on) {
                NssPin::function(pins.nss.function, {.speed = PinSpeed::medium});
            } else {
                NssPin::release();
            }
        } else {
            (void)on;
        }
    }

private:
    static_assert([] {
        if constexpr (TxEngine::present) {
            using E = typename TxEngine::element;
            return std::is_same_v<E, typename RxEngine::element> &&
                   (std::is_same_v<E, uint8_t> || std::is_same_v<E, uint16_t>);
        } else {
            return true;
        }
    }(), "brio SpiHost: the two DMA engines carry the same element, uint8_t or uint16_t - "
         "DR is sixteen bits wide, and the element is the widest frame the engines serve");

    /// Whether the engines carry blocks of half-word frames.
    static constexpr bool wide_engines = [] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) >= 2u;
        } else {
            return false;
        }
    }();

    /// What a tenure on the engines keeps of a Request: the two pads the
    /// completion moves.
    struct Tenure {
        PinRef cs{};
        PinRef dc{};
    };

    /// The engine's whole state in ONE object, so a path loads one base
    /// address (with -fdata-sections every separate static is a
    /// literal-pool load from the flash at every use).
    struct State {
        Tenure t{};
        volatile uint8_t status = spi_ok;   ///< written by the stream vectors and start(), read by status()
        volatile bool dma_active = false;
        volatile bool reset_owed = false;   ///< a transfer error's reset, for the next start()
        uint8_t ceiling_code = 0;   ///< the ceiling as a BR code; 0 (div2) is none
        uint8_t apb_shift = 0;      ///< log2(HCLK / PCLK): wire_ended()'s bound in core cycles
        uint8_t frame_shift = 0;    ///< log2 of a frame's core cycles: note_frame_shift()
        uint32_t cr1 = 0;           ///< CR1 as applied, SPE clear: the word apply() compares
        uint32_t cr1_base = 0;      ///< cr1 without the mode, the rate and the width
        SpiConfig applied{};
        uint32_t pclk_hz = 0;
        uint32_t ceiling_hz = 0;
        std::optional<SpiClock> ceiling{};
        PinSpeed sck_speed = PinSpeed::medium;
        PinSpeed mosi_speed = PinSpeed::medium;
        uint8_t rx_sink = 0;
        uint16_t rx_sink16 = 0;
    };
    static inline State st_{};
    /// The select's setup wait, bound by init() to its clock (cortexm/delay.hpp's
    /// DelayBound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
    static constexpr uint8_t tx_dummy_ = 0xFF;
    static constexpr uint16_t tx_dummy16_ = 0xFFFF;
    /// What wire_ended() polls beyond half a bit: the pad's climb through its
    /// input threshold (docs/stm32f4/spi.md, "When a request ends").
    static constexpr uint32_t end_margin_polls = 16u;

    // ---- the configuration word -------------------------------------------------------

    /// CR1's CPHA and CPOL are a mode's two bits in the mode's own order
    /// (26.7.1: bit 0 CPHA, bit 1 CPOL; SpiMode = CPOL << 1 | CPHA), BR the
    /// code at bit 3, DFF bit 11.
    static_assert(static_cast<uint32_t>(SpiMode::mode1) == SPI_CR1_CPHA &&
                  static_cast<uint32_t>(SpiMode::mode2) == SPI_CR1_CPOL);
    static constexpr uint32_t cr1_request_mask = SPI_CR1_CPHA | SPI_CR1_CPOL | SPI_CR1_BR_Msk | SPI_CR1_DFF;
    [[gnu::always_inline]] static constexpr uint32_t cr1_request_bits(SpiMode m, SpiClock c,
                                                                      SpiDataSize bits) {
        return static_cast<uint32_t>(m) | (static_cast<uint32_t>(c) << SPI_CR1_BR_Pos) |
               (bits == SpiDataSize::bits16 ? SPI_CR1_DFF : 0u);
    }

    /// Put the peripheral where this request wants it: the three fields
    /// folded into the CR1 word and compared with the one applied - on
    /// the unchanged path three byte loads, two shifts, two ors and a
    /// compare - and the disable/enable pair paid only on a change.
    [[gnu::always_inline]] static void apply(SpiMode m, SpiClock c, SpiDataSize bits) {
        const uint32_t cr1 = st_.cr1_base | cr1_request_bits(m, c, bits);
        if (cr1 != st_.cr1) [[unlikely]] {
            reapply(cr1, m, c, bits);
        }
    }

    /// The change: 26.3.10's disable (TXE, then BSY, erratum 2.12.1
    /// inside S::disable), the word with SPE clear, then with SPE set.
    [[gnu::noinline]] static void reapply(uint32_t cr1, SpiMode m, SpiClock c, SpiDataSize bits) {
        State& s = st_;
        s.applied.mode = m;
        s.applied.clock = c;
        s.applied.bits = bits;
        (void)S::disable();
        S::regs().CR1 = cr1;
        S::regs().CR1 = cr1 | SPI_CR1_SPE;
        s.cr1 = cr1;
        note_frame_shift();
    }

    /// After a configure() of the applied configuration: the words
    /// apply() compares against, read off the same arithmetic.
    static void note_applied() {
        State& s = st_;
        s.cr1 = spi_cr1_of(s.applied);
        s.cr1_base = s.cr1 & ~cr1_request_mask;
        note_frame_shift();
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
            r.dc.clear();   // low for a command phase
        } else {
            r.dc.set();     // high for data alone
        }
        r.cs.clear();   // assert, active low
        return r.cs_setup_us == 0u || wait_(r.cs_setup_us, true);
    }

    /// A setup the bound wait refused once the select had fallen: the select
    /// and the D/C released, nothing clocked and nothing on the streams, and
    /// the request answered as one refused before it moved (spi_rejected).
    [[gnu::noinline, gnu::cold]] static bool setup_refused(const Request& r) {
        r.cs.set();
        r.dc.set();
        st_.status = spi_rejected;
        return true;
    }

    /// A slower rate is a LARGER code, so the ceiling clamps from below;
    /// no ceiling is the code of PCLK/2, which clamps nothing.
    [[gnu::always_inline]] static SpiClock clamp(SpiClock c) {
        const uint8_t code = static_cast<uint8_t>(c);
        const uint8_t floor = st_.ceiling_code;
        return code < floor ? static_cast<SpiClock>(floor) : c;
    }

    static SpiConfig boot_config() {
        SpiConfig c{};
        c.role = SpiRole::host;
        c.mode = SpiMode::mode0;
        c.bits = SpiDataSize::bits8;
        c.clock = st_.ceiling ? *st_.ceiling : SpiClock::div16;
        c.nss = SpiNss::software;
        // The DMA requests are NOT part of the applied configuration:
        // launch_dma() raises them around the engines (see there).
        return c;
    }

    /// The receive engine bound to DR again - at init(), and wherever a
    /// block it was running is thrown away.
    ///
    /// THE RECEIVE SIDE AT VERY_HIGH, THE TRANSMIT AT HIGH (DmaPriority's
    /// rule). The host clocks a frame out whenever the transmit stream
    /// fills DR, and the receive buffer holds ONE frame: a receive stream
    /// the transmit one outran finds it full - OVR, and "all other
    /// subsequently transmitted bytes are lost" (RM0090 28.3.10). A
    /// transmit stream that waits only stops the clock between two frames,
    /// which the host owns.
    static void arm_rx_engine() {
        if constexpr (has_engines) {
            RxEngine::arm(S::data_address(), DmaPriority::very_high);
        }
    }

    /// The block holds THIS host's configuration, up: a rate solved by
    /// init(), the instance's bus clock open (release() closes it), CR1 the
    /// word this host last applied with SPE set (every path of this host
    /// that stores CR1 notes the word in `cr1`) and, on a host with
    /// engines, its error line enabled at the NVIC (init() enables it,
    /// release() disables it, a host without engines never touches it). A
    /// sibling host type on the same instance - another set of statics -
    /// is told apart by that word unless both last applied the same one
    /// (docs/stm32f4/spi.md, "Not covered yet").
    static bool holds_block() {
        if (st_.pclk_hz == 0u || !S::bus_clock() || S::regs().CR1 != (st_.cr1 | SPI_CR1_SPE)) {
            return false;
        }
        if constexpr (has_engines) {
            return Nvic::enabled(S::irq);
        } else {
            return true;
        }
    }

    /// Whether some division honours the ceiling at SYSCLK `hz` (always,
    /// with no ceiling): spi_rate_for(), the solver init() refuses on.
    static bool ceiling_made_at(uint32_t hz) {
        const uint32_t ceiling = st_.ceiling_hz;
        return ceiling == 0u || spi_rate_for(apb_hz_at(hz, S::on_apb2), ceiling).has_value();
    }

    static void solve_pclk(uint32_t pclk, uint32_t sysclk) {
        State& s = st_;
        s.pclk_hz = pclk;
        s.ceiling = s.ceiling_hz != 0u ? spi_rate_for(pclk, s.ceiling_hz) : std::optional<SpiClock>{};
        s.ceiling_code = s.ceiling ? static_cast<uint8_t>(*s.ceiling) : 0u;
        // The APB prescalers are powers of two (6.3.3), so the ratio is one
        // of 1, 2, 4, 8, 16 and a shift says it.
        const uint32_t ratio = pclk == 0u ? 1u : sysclk / pclk;
        s.apb_shift = static_cast<uint8_t>(std::countr_zero(ratio == 0u ? 1u : ratio));
        note_frame_shift();
    }

    static void apply_sck_pad() {
        SckPin::function(pins.sck.function, {.speed = st_.sck_speed});
    }
    static void apply_mosi_pad() {
        MosiPin::function(pins.mosi.function, {.speed = st_.mosi_speed});
    }

    // ---- the frames ---------------------------------------------------------------------

    /// A frame out of a byte buffer: one byte per 8-bit frame, two bytes
    /// low-first per 16-bit one; a null buffer clocks ones.
    [[gnu::always_inline]] static uint16_t frame(const uint8_t* p, uint16_t i, bool wide) {
        if (p == nullptr) {
            return 0xFFFFu;
        }
        if (wide) {
            const uint32_t k = 2u * i;
            return static_cast<uint16_t>(p[k] | (static_cast<uint16_t>(p[k + 1u]) << 8));
        }
        return p[i];
    }
    [[gnu::always_inline]] static void store(uint8_t* p, uint16_t i, uint16_t v, bool wide) {
        if (wide) {
            const uint32_t k = 2u * i;
            p[k] = static_cast<uint8_t>(v);
            p[k + 1u] = static_cast<uint8_t>(v >> 8);
        } else {
            p[i] = static_cast<uint8_t>(v);
        }
    }

    /// THE TRANSMIT-ONLY SHAPE (a null `rx`: every command phase, a
    /// display's pixels), the one that writes ahead: paced on TXE -
    /// 26.3.9's Tx buffer takes the next frame while the previous one
    /// shifts - and the answers never read. At the tail the last frame is let out of the shifter
    /// (26.3.10: TXE, then BSY - which falls with the last sampling edge, half a
    /// bit before the last edge in the CPHA = 0 modes, so the SCK pad's idle
    /// level is waited for after it, wire_ended()), and what the receive side holds - the
    /// last answer, and the overrun the unread ones raised - is cleared
    /// by DR then SR (26.3.13), the transmit side being untouched by an
    /// overrun. Nothing is ever waited for on the receive side, so a
    /// handler landing on the loop delays it and loses nothing. At the wire
    /// at SCK 22.5 MHz and slower, its own turn of 38 cycles the bound at 45
    /// MHz on APB2 at 180 MHz. False when the budget ran out.
    [[gnu::always_inline]] static bool loop_write(const uint8_t* out, uint16_t count, bool wide,
                                                  uint32_t& budget) {
        SPI_TypeDef& r = S::regs();
        for (uint16_t k = 0; k < count; ++k) {
            const uint16_t v = frame(out, k, wide);
            while ((r.SR & SPI_SR_TXE) == 0u) {
                if (--budget == 0u) {
                    return false;
                }
            }
            r.DR = v;
        }
        while ((r.SR & SPI_SR_TXE) == 0u) {
            if (--budget == 0u) {
                return false;
            }
        }
        while ((r.SR & SPI_SR_BSY) != 0u) {
            if (--budget == 0u) {
                return false;
            }
        }
        (void)r.DR;
        (void)r.SR;
        return loop_wire_ended(budget);
    }

    /// THE RECEIVE SHAPE, one frame in flight at every rate: nothing is
    /// queued behind the frame shifting, so a handler or a preemption that
    /// lands on the loop leaves a gap on the bus and loses nothing (the
    /// class comment). The turnaround is the chapter's minimum - the next
    /// frame fetched INSIDE the wire time and pinned there (the compiler
    /// would sink a plain load past the volatile poll), then the read and
    /// the write adjacent. THE LAST FRAME'S RXNE IS NOT THE WIRE'S END: in the
    /// CPHA = 0 modes it rises half a bit before the frame's last edge (26.3.9),
    /// so the tail waits for the SCK pad to come back to its idle level
    /// (wire_ended()), once a phase. False when the budget ran out.
    [[gnu::always_inline]] static bool loop_read(const uint8_t* out, uint8_t* in, uint16_t count, bool wide,
                                                 uint32_t& budget) {
        SPI_TypeDef& r = S::regs();
        uint16_t k = 0;
        r.DR = frame(out, 0, wide);
        for (;;) {
            const uint16_t after = static_cast<uint16_t>(k + 1u);
            const bool more = after < count;
            const uint16_t next = frame(out, more ? after : k, wide);
            asm volatile("" : : "r"(next));
            while ((r.SR & SPI_SR_RXNE) == 0u) {
                if (--budget == 0u) {
                    return false;
                }
            }
            const uint16_t got = static_cast<uint16_t>(r.DR);
            if (more) {
                r.DR = next;
            }
            store(in, k, got, wide);
            if (!more) {
                break;
            }
            k = after;
        }
        return loop_wire_ended(budget);
    }

    /// THE ONE RESET SEQUENCE (the class comment), cold and out of line: the
    /// RCC's pulse (SPIxRST, RM0390 6.3.8 and 6.3.9), what stood in the
    /// buffers and the shifter going with the registers' values, the applied
    /// configuration written back and the block enabled. The caller has
    /// released the select. True when the block came back.
    [[gnu::noinline, gnu::cold]] static bool reset_block() {
        S::reset();
        const bool cfg = S::configure(st_.applied);
        note_applied();
        S::enable();
        return cfg && S::enabled();
    }

    /// The polled loop's budget ran out: the select released first, because the
    /// reset can move SCK (the class comment), the D/C with it - the end of a
    /// request, however it ended, leaves both high (docs/design/spi-bus.md) -
    /// then the block that does not clock reset, and the transaction ends with
    /// spi_stalled. Out of line with its release, so that the good path's exit
    /// stays the one store and the return.
    [[gnu::noinline, gnu::cold]] static void stalled(const PinRef& cs, const PinRef& dc) {
        cs.set();
        dc.set();
        st_.status = spi_stalled;
        (void)reset_block();
    }

    /// THE BOUNDED WAIT of a polled transaction, a count of polls derived from the
    /// clocks and not one chosen by hand (docs/design/spi-bus.md, "Every bound is a
    /// time"): `frames` and two more at the applied rate, in polls of at least a
    /// cycle each, so a wait ends no sooner than the wire could have; how much
    /// later is the poll's own length (docs/stm32f4/spi.md, the stall's wall).
    /// One load, an add and a shift a request; the shift is note_frame_shift()'s.
    [[gnu::always_inline]] static uint32_t budget_for(uint32_t frames) {
        return (frames + 2u) << st_.frame_shift;
    }

    /// log2 of one frame's wire time in core cycles at the rate and width
    /// applied: the division (2 << BR) times the frame's bits in PCLK cycles,
    /// apb_shift more in core cycles. Set wherever those change, never in a
    /// request. Held to 15 so that 65535 frames and a command fit the budget's
    /// 32 bits: only 16-bit frames at /256 under an APB divided by 16 reach the
    /// cap, the budget then half the wire's cycles in polls, each of which
    /// takes more than two cycles (a load of SR, a test, a count and a branch).
    static void note_frame_shift() {
        State& s = st_;
        const uint32_t shift = ((s.cr1 >> SPI_CR1_BR_Pos) & 7u) + s.apb_shift +
                               ((s.cr1 & SPI_CR1_DFF) != 0u ? 5u : 4u);
        s.frame_shift = static_cast<uint8_t>(shift > 15u ? 15u : shift);
    }

    /// The reset a transfer error left owed: one load and one branch on a host
    /// with engines, nothing on a host without them.
    [[gnu::always_inline]] static void pay_owed_reset() {
        if constexpr (has_engines) {
            if (st_.reset_owed) [[unlikely]] {
                st_.reset_owed = false;
                (void)reset_block();
            }
        }
    }

    // ---- the engines --------------------------------------------------------------------

    /// Whether the engines can carry a block of frames of this width out of
    /// `out` and into `in` - the refusals a request's own fields decide, tested
    /// before anything moves. A buffer anywhere in 0x1000 0000 to 0x1FFF FFFF is
    /// refused, one compare of an address's top four bits: the region opens with
    /// the CCM, 64 KB at 0x1000 0000 on the parts that have one, which sits on the
    /// CPU's D-bus alone so no stream reaches it (RM0090 2.3.1) - on a part
    /// without one nothing answers there and a block would die on its first beat
    /// in a bus error; the same compare also refuses the region's top, the system
    /// memory, the OTP area and the option bytes, where that reason does not hold
    /// (whether a stream reads them is not measured). 8-bit frames
    /// otherwise always; 16-bit ones when the engines' element is a half-word and
    /// both buffers sit on a half-word (RM0390 9.3.7: a half-word memory address
    /// is aligned on a half-word). A null buffer
    /// is the engine's own cell, which passes both tests.
    [[gnu::always_inline]] static bool engines_carry(SpiDataSize bits, const uint8_t* out, const uint8_t* in) {
        const uint32_t a = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(out));
        const uint32_t b = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(in));
        if ((a >> 28) == 1u || (b >> 28) == 1u) {
            return false;
        }
        if (!spi_frame_is_halfword(bits)) {
            return true;
        }
        if constexpr (wide_engines) {
            return ((a | b) & 1u) == 0u;
        } else {
            return false;
        }
    }

    /// A request naming the engines - once a transaction, kept out of start()'s
    /// polled path. Refused first, if they cannot carry it, nothing moved. The
    /// window opened; a command alone is the block; a command before data runs
    /// in the transmit-only loop, one fixed rule (the class comment), and the
    /// data phase is the block. False: dma_isr() ends it. True when the command
    /// loop stalled, the select and the D/C released and the block reset. The
    /// streams cannot refuse the block: start()'s busy check leaves none of this
    /// host's running, the refusals above cover the run, and no other owner
    /// holds them (docs/design/dma.md, "The ownership rule").
    [[gnu::noinline]] static bool start_engines(const Request& r) {
        State& s = st_;
        const bool alone = r.len == 0u;
        if (!engines_carry(r.bits, alone ? r.cmd.get() : r.tx.get(), alone ? nullptr : r.rx.get())) {
            s.status = spi_rejected;
            return true;
        }
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        s.t.cs = r.cs;
        s.t.dc = r.dc;
        const bool wide = spi_frame_is_halfword(r.bits);
        if (alone) {
            // The echoes discarded; the completion raises D/C.
            launch_dma(r.cmd.get(), nullptr, r.cmd_len, wide);
            return false;
        }
        if (r.cmd_len != 0u) {
            uint32_t budget = budget_for(r.cmd_len);
            if (!loop_write(r.cmd.get(), r.cmd_len, wide, budget)) {
                stalled(r.cs, r.dc);
                return true;
            }
            r.dc.set();
        }
        launch_dma(r.tx.get(), r.rx.get(), r.len, wide);
        return false;
    }

    /// The block on the two streams, then the two requests raised. The starts'
    /// answers are not read: start_engines() says why neither can refuse.
    static void launch_dma(const uint8_t* tx, uint8_t* rx, uint16_t len, bool wide) {
        State& s = st_;
        s.dma_active = true;
        // THE REQUESTS ARE ARMED AROUND THE ENGINES AND NOWHERE ELSE. The
        // handshake of 9.3.2 is level-driven: a request that stands while
        // its stream is disabled is served the moment the stream is
        // enabled, so RXDMAEN raised before the receive stream is running
        // would hand the block the echo of a command frame as its first
        // datum. So both streams are enabled first and both requests
        // raised after them, in ONE store of CR2 with ERRIE, the overrun's
        // way to error_isr(); finish_dma() drops all three.
        // The receive stream is started first all the same: its request
        // rises only when a frame has come back, and the transmit request
        // is what starts the clock.
        if (wide) {
            if constexpr (wide_engines) {
                // A half-word a beat out of the Request's bytes, low byte
                // first - the frame frame() builds, read by the stream
                // straight from the buffer (engines_carry() checked the
                // alignment).
                (void)(rx != nullptr ? RxEngine::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(rx), len))
                                     : RxEngine::start_discard(&s.rx_sink16, len));
                (void)(tx != nullptr ? TxEngine::start(std::span<const uint16_t>(
                                           reinterpret_cast<const uint16_t*>(tx), len))
                                     : TxEngine::start_fixed(&tx_dummy16_, len));
            }
        } else {
            (void)(rx != nullptr ? RxEngine::start(std::span<uint8_t>(rx, len))
                                 : RxEngine::start_discard(&s.rx_sink, len));
            (void)(tx != nullptr ? TxEngine::start(std::span<const uint8_t>(tx, len))
                                 : TxEngine::start_fixed(&tx_dummy_, len));
        }
        S::engine_requests(true, true);
    }

    /// The wire's end, in the vector: the receive block's completion is the
    /// last RXNE, which rises on the last sampling edge (26.3.9) - half a bit
    /// before the frame's last edge in the CPHA = 0 modes - and BSY falls with
    /// it (measured: the two are never apart, docs/stm32f4/spi.md), so no flag
    /// of the block marks the edge and no interrupt does. The SCK pad's own
    /// input does: in its alternate function the pad is sampled into IDR every
    /// AHB1 cycle (RM0390 7.3.11), and the edge that ends the frame is the one
    /// that brings it back to the mode's idle level. THE BOUND: half a bit is
    /// 2^code PCLK cycles, 2^(code + apb_shift) core cycles, a read of IDR takes
    /// at least one, and end_margin_polls more cover the pad's own climb; false
    /// when it ran out.
    [[gnu::always_inline]] static bool wire_ended() {
        const State& s = st_;
        const uint32_t idle = (s.cr1 & SPI_CR1_CPOL) != 0u ? SckPin::mask : 0u;
        uint32_t polls = (1u << (((s.cr1 >> SPI_CR1_BR_Pos) & 7u) + s.apb_shift)) + end_margin_polls;
        const volatile uint32_t& idr = SckPin::port().IDR;
        while ((idr & SckPin::mask) != idle) {
            if (--polls == 0u) {
                return false;
            }
        }
        return true;
    }

    /// The same end in the polled loops' tails, on the transaction's budget.
    [[gnu::always_inline]] static bool loop_wire_ended(uint32_t& budget) {
        const uint32_t idle = (st_.cr1 & SPI_CR1_CPOL) != 0u ? SckPin::mask : 0u;
        const volatile uint32_t& idr = SckPin::port().IDR;
        while ((idr & SckPin::mask) != idle) {
            if (--budget == 0u) {
                return false;
            }
        }
        return true;
    }

    /// One exit for a block that ends a transaction: the requests dropped,
    /// the streams settled, the wire's end awaited on a good block, D/C and
    /// the select released. Interrupt context; the vector's caller posts
    /// completion. On a transfer error this decides and does not work: no
    /// wait, no disable, no reset, no configuration - a frame may still be on
    /// the wire and another stand in the receive buffer, and the flag makes
    /// the next start() reset them away. A wait that ran out ends the same way
    /// with spi_stalled.
    static void finish_dma(uint8_t st) {
        State& s = st_;
        S::engine_requests(false, false);
        // Written on every end, spi_ok too: a request the busy check refused
        // while this block was in flight has left its own answer there since.
        s.status = st;
        if (st != spi_ok) {
            (void)TxEngine::abandon();
            arm_rx_engine();
            s.reset_owed = true;
        } else {
            if (TxEngine::busy()) {
                // The receive block completing is proof the transmit one did:
                // every frame that came back was clocked out first.
                (void)TxEngine::complete();
            }
            if (!wire_ended()) [[unlikely]] {
                s.status = spi_stalled;
                s.reset_owed = true;
            }
        }
        s.t.dc.set();   // on a fault as on a completion: the end of a request
        s.dma_active = false;
        s.t.cs.set();
    }
};

// =============================================================================
// SpiClient: the other end of the wire
// =============================================================================

/**
 * SpiClient<n, pins>
 *
 * SCK, MOSI and NSS are inputs, the host sets the pace, and the only
 * thing this side controls is WHAT it has ready to shift out when the
 * next clock arrives.
 *
 * ONE FRAME AHEAD. With no FIFO the transmit buffer holds exactly the
 * next answer: the first frame moves from the buffer into the shifter on
 * the first sampling edge and TXE rises then - the moment to write the
 * NEXT one. So load the first answer before the host selects
 * (`enable(first)`), then write frame k + 1 on TXE while frame k shifts.
 * A client that falls behind does not stall the bus: what the host reads
 * is whatever the shifter held, a wrong answer and never a missing one.
 *
 * THE NSS PAD IS THE TRANSACTION: read directly (`selected()`), since the
 * peripheral publishes no select status. `drive_output` makes this client
 * a DARK LISTENER - MISO is handed to the peripheral only for the window
 * it answers in, so a shared harness stays uncontested.
 *
 * ES0206 2.12.5: a client's BSY may stay high at the end of a transfer
 * when the core clock and the host's SCK synchronize badly, so nothing
 * here uses BSY to decide that a transaction ended - RXNE is the witness
 * on the receiving side and the NSS pad on both.
 */
template <uint8_t n, SpiPins pins>
class SpiClient {
    using S = Spi<n>;

    static_assert(spi_pins_valid(pins),
                  "brio SpiClient: these SPI pads are not a link - SCK is required and no "
                  "two signals may name the same pad");
    static_assert(pins.mosi.valid(), "brio SpiClient: a client listens on MOSI");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<pins.miso.valid() ? pins.miso.port : pins.sck.port,
                        pins.miso.valid() ? pins.miso.pin : pins.sck.pin>;
    using NssPin = Pin<pins.nss.valid() ? pins.nss.port : pins.sck.port,
                       pins.nss.valid() ? pins.nss.pin : pins.sck.pin>;

public:
    SpiClient() = delete;

    using Resource = S;
    static constexpr SpiPins pin_sel = pins;
    static constexpr bool has_nss_pad = pins.nss.valid();

    struct Config {
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        bool lsb_first = false;
        /// software: the pad is free and select() drives SSI.
        /// hardware_input: the NSS pad IS the chip select (the default).
        SpiNss nss = SpiNss::hardware_input;
        SpiDirection direction = SpiDirection::full_duplex;
        SpiFrameFormat frame_format = SpiFrameFormat::motorola;
        bool crc = false;
        uint16_t crc_polynomial = 0x0007u;
        /// Whether the MISO pad is handed to the peripheral at all.
        bool drive_output = true;
        /// The answer line's slew class, written wherever drive_output()
        /// hands the pad over - the one pad a client drives (SCK, MOSI
        /// and NSS are its inputs, and an input has no output speed).
        /// `medium` by default, at every clock: on a bus of wires the
        /// answer edge is an aggressor on the clock beside it, and the
        /// erratum that asks a host's SCK for a faster class names no
        /// client's pad. DS10693 table 63's tv(SO) is characterized at high
        /// and above: a bus that needs that figure names the class
        /// (docs/stm32f4/spi.md, "The pads").
        PinSpeed miso_speed = PinSpeed::medium;
    };

    /// How many answers must be queued ahead of the frame the host is
    /// about to clock: ONE here - no FIFO, one buffer.
    static constexpr uint8_t frames_ahead = 1;

    /// Bring the instance up as a client. The bus clock is required even
    /// though the shifter runs on the host's SCK. False when the
    /// configuration is refused.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        (void)clock;
        Nvic::disable(S::irq);
        S::bus_clock(true);
        S::reset();
        if (!S::configure(config_of(cfg))) {
            return false;
        }
        // Inputs first, the output last.
        SckPin::function(pins.sck.function);
        MosiPin::function(pins.mosi.function);
        if constexpr (has_nss_pad) {
            if (cfg.nss != SpiNss::software) {
                NssPin::function(pins.nss.function, {.pull = PinPull::up});
            }
        }
        miso_speed_ = cfg.miso_speed;
        drive_output(cfg.drive_output);
        S::flush_rx();
        Nvic::enable(S::irq);
        return true;
    }

    /// Hand the answer line to the peripheral at the Config's class, or
    /// take it back (parked in analog, driving nothing).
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

    /// SPE up and the FIRST ANSWER in the buffer before the host's clock
    /// can arrive. Call it with NSS still high.
    static void enable(uint16_t first) {
        S::enable();
        write(first);
    }
    /// SPE up with the transmit buffer left EMPTY: the opening of a run
    /// (below), which writes its own first answer.
    static void enable() { S::enable(); }
    static bool disable() { return S::disable(); }

    /// Load the next frame to shift out; on TXE, for the one-ahead rule.
    static void write(uint16_t v) { S::data(v); }
    static bool writable() { return S::tx_empty(); }

    /// One received frame, or nothing. Reading DR clears RXNE.
    static std::optional<uint16_t> poll() {
        if (!S::rx_ready()) {
            return {};
        }
        return S::data(bits_);
    }

    /// Is the host holding NSS low right now? A live pad read - and the
    /// pad must be an input of this port for it to mean anything. Always
    /// false without an NSS pad.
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
    static bool frame_error() { return S::frame_error(); }
    static uint32_t status() { return S::status(); }

    // ---- the polled runs ---------------------------------------------------------
    //
    // A client's unit is the RUN: the answers to a transaction, or what it
    // brings, served polled in one call - the per-frame verbs above being
    // its degenerate case. What bounds a run on this block is 26.3.9's one
    // transmit buffer in front of one shifter: "the data frame is loaded
    // from the Tx buffer into the shift register during the first bit
    // transmission" and TXE rises then (ES0298 2.14.6: "once the second
    // bit transaction is ongoing"), so the NEXT answer may be written at
    // any moment from that TXE to the first bit of the next frame - SEVEN
    // BITS of window, where an answer written at the RXNE of the frame
    // before has half a bit. The runs therefore write on TXE: the buffer
    // is refilled as soon as the shifter takes it, the answer for frame
    // k + 1 waiting while frame k shifts. RXNE rises on the last sampling
    // edge (26.3.9) and the receive buffer is ONE frame deep, so a run
    // that reads must read each frame inside the next one.
    //
    // THE SELECT PAD IS THE WINDOW. The block has no flag for the end of a
    // slave transaction (ES0298 2.14.6 makes BSY no witness either), so a
    // run reads the NSS pad - the pad of `pins.nss`, under the hardware
    // input arrangement - once for every four polls of the flag: it waits
    // for the select to FALL before it takes a high pad for the close, and
    // a run without an NSS pad (a software select) ends on its count or
    // its budget alone. A host that opens a window shorter than the run's
    // look at the pad is a window the run does not see.
    //
    // THEY ARE ALWAYS INLINE, and the program places the function that
    // calls them: in this stratum's flash behind the ART accelerator, which
    // serves a loop at zero wait states, so no image here moves one to
    // SRAM. Counted in the release listing and measured against the wire
    // in docs/stm32f4/spi.md.

    /// How a run ended.
    enum class RunEnd : uint8_t {
        complete,   ///< every frame of the run moved (exchange, receive; answer
                    ///< without an NSS pad, its answers all written)
        closed,     ///< the host raised the select (the NSS pad read high)
        stalled,    ///< the spin budget ran out first
    };

    /// What a run did: `count` frames - answers written into the buffer for
    /// answer(), frames received for exchange() and receive() - and how it
    /// ended.
    struct Run {
        uint16_t count;
        RunEnd end;
    };

    /**
     * ANSWER a transaction with `out`, polled on TXE alone, reading
     * nothing. Call it with SPE up (`enable()`), the transmit buffer EMPTY
     * and the select still HIGH: the first answer goes into the buffer at
     * once and is on the shifter at the first bit (26.3.9), and every
     * later one is written on the TXE that marks a frame's start, inside
     * the seven-bit window above.
     *
     * The run ENDS WHEN THE HOST RAISES THE SELECT, however many frames it
     * clocked: fewer than the run, and `count` says how many answers were
     * written (the last of them may still sit in the buffer - the next
     * transaction would start with it, so a program re-initialises between
     * windows); more, and the frames past the run carry whatever the
     * shifter is left with, the chapter's "no underflow" (26.3.9) - a
     * caller that wants a fill pads its run.
     *
     * NOTHING IS READ while it runs: the one-frame receive buffer overruns
     * from the second frame (26.3.10, OVR) - what the host sent is LOST,
     * the price of a one-flag turn. The tail runs the overrun's own
     * clearing sequence (a DR read, then an SR read), so the next run or
     * poll starts clean.
     *
     * `spins` bounds the whole run, counted down once per four idle polls:
     * a host that never selects, or never closes, ends it `stalled`.
     */
    template <typename T>
    [[gnu::always_inline]] static Run answer(std::span<const T> out, uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen "
                                    "(CR1.DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        auto& regs = S::regs();
        const T* const first = out.data();
        const T* const end = first + out.size();
        const T* p = first;
        RunEnd how = RunEnd::closed;
        if (p != end) {
            regs.DR = *p++;
        }
        if (!await_select(spins)) {
            how = RunEnd::stalled;
            goto tail;
        }
        for (; p != end; ++p) {
            const T next = *p;
            if (!await<SpiFlag::txe>(spins, how)) {
                goto tail;
            }
            regs.DR = next;
        }
        // Every answer is written, the last one or two still to be
        // clocked: the host's close is the end - and without a pad to
        // close, the run is complete here.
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
     * EXCHANGE: answer with `out` and keep what the host sends in `in`,
     * the run's length the shorter of the two. The answers go exactly as
     * answer()'s - the first into the empty buffer with the select high,
     * the rest each on its frame's TXE - and each turn then reads the
     * frame the TXE belonged to, on its RXNE: a turn is two polls, a store
     * and a read, and it must stay inside the next frame, the receive
     * buffer being one frame deep.
     *
     * Ends `complete` when the last frame is in; `closed` when the host
     * raised the select first, what arrived before it read into `in`
     * (`count` says how far); `stalled` on the budget. The receive buffer
     * and a standing OVR are cleared at the start, with the select high,
     * so `in` holds this transaction alone.
     */
    template <typename T>
    [[gnu::always_inline]] static Run exchange(std::span<const T> out, std::span<T> in,
                                               uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen "
                                    "(CR1.DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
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
        regs.DR = *p++;
        if (!await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        // The steady state: the next answer on its frame's TXE, then that
        // frame read on its RXNE - the answer one frame ahead of the read.
        for (; p != p_end; ++p, ++q) {
            const T next = *p;
            if (!await<SpiFlag::txe>(spins, how)) {
                goto drain;
            }
            regs.DR = next;
            if (!await<SpiFlag::rxne>(spins, how)) {
                goto drain;
            }
            *q = static_cast<T>(regs.DR);
        }
        // The last frame, nothing left to write.
        if (!await<SpiFlag::rxne>(spins, how)) {
            goto drain;
        }
        *q++ = static_cast<T>(regs.DR);
        return {static_cast<uint16_t>(q - first), RunEnd::complete};
    drain:
        // A frame that completed before the close is still in the buffer:
        // it belongs to the run.
        if (q != q_end && (regs.SR & SpiFlag::rxne) != 0u) {
            *q++ = static_cast<T>(regs.DR);
        }
        return {static_cast<uint16_t>(q - first), how};
    }

    /**
     * RECEIVE a run into `in`, polled on RXNE alone, writing nothing - what
     * the host reads meanwhile is whatever the buffer and the shifter are
     * left with, the chapter's "no underflow" (26.3.9). The seven-bit
     * window does not bind here (no write is timed); the one-frame receive
     * buffer does: a turn must stay inside a frame. Ends as exchange()
     * does; the receive buffer is NOT flushed at the start, so a frame
     * standing in it when the run began is the run's first.
     */
    template <typename T>
    [[gnu::always_inline]] static Run receive(std::span<T> in, uint32_t spins) {
        static_assert(run_frame<T>, "a frame of this block is eight bits or sixteen "
                                    "(CR1.DFF): uint8_t or uint16_t");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        auto& regs = S::regs();
        T* const first = in.data();
        T* const q_end = first + in.size();
        T* q = first;
        RunEnd how = RunEnd::complete;
        if ((regs.SR & SpiFlag::rxne) == 0u && !await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        for (; q != q_end; ++q) {
            if (!await<SpiFlag::rxne>(spins, how)) {
                // A frame that landed beside the close is the run's.
                if ((regs.SR & SpiFlag::rxne) != 0u) {
                    *q++ = static_cast<T>(regs.DR);
                }
                break;
            }
            *q = static_cast<T>(regs.DR);
        }
        return {static_cast<uint16_t>(q - first), how};
    }

    /// The ISR body: the raised-and-enabled sources, for the app's glue.
    [[gnu::always_inline]] static uint32_t isr() { return S::isr(); }

    static void rxne_interrupt(bool on) { S::rxne_interrupt(on); }
    static void txe_interrupt(bool on) { S::txe_interrupt(on); }
    static void error_interrupt(bool on) { S::error_interrupt(on); }

    static SpiDataSize bits() { return bits_; }

    /// The vector off, the block disabled, its clock closed, the pads to
    /// analog - no reset pulse: init() starts from one (the release
    /// contract, as SpiHost::release()).
    static void release() {
        Nvic::disable(S::irq);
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
        s.bits = c.bits;
        s.lsb_first = c.lsb_first;
        s.nss = c.nss;
        s.direction = c.direction;
        s.frame_format = c.frame_format;
        s.crc = c.crc;
        s.crc_polynomial = c.crc_polynomial;
        return s;
    }

    /// The two frame types a run may carry: the beat is the element.
    template <typename T>
    static constexpr bool run_frame = std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>;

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
    /// flag is a load, a test and a branch from the one before it, and the
    /// branch out of the poll is the whole path to the store.
    template <uint32_t flag>
    [[gnu::always_inline]] static bool await(uint32_t& spins, RunEnd& how) {
        auto& regs = S::regs();
        for (;;) {
            if ((regs.SR & flag) != 0u) {
                return true;
            }
            if ((regs.SR & flag) != 0u) {
                return true;
            }
            if ((regs.SR & flag) != 0u) {
                return true;
            }
            if ((regs.SR & flag) != 0u) {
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
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// 28.5.1's BR table at the two APB rates a 180 MHz part runs.
static_assert(spi_sck_hz(90'000'000UL, SpiClock::div2) == 45'000'000UL);
static_assert(spi_sck_hz(90'000'000UL, SpiClock::div256) == 351'562UL);
static_assert(spi_sck_hz(45'000'000UL, SpiClock::div16) == 2'812'500UL);
static_assert(spi_rate_for(90'000'000UL, 10'000'000UL) == SpiClock::div16);
static_assert(spi_rate_for(90'000'000UL, 45'000'000UL) == SpiClock::div2);
static_assert(spi_rate_for(90'000'000UL, 44'999'999UL) == SpiClock::div4);
// A ceiling below PCLK/256 is REFUSED, never rounded up.
static_assert(!spi_rate_for(90'000'000UL, 351'561UL).has_value());
static_assert(!spi_rate_for(0, 1'000'000UL).has_value());

static_assert(!spi_frame_is_halfword(SpiDataSize::bits8) && spi_frame_is_halfword(SpiDataSize::bits16));
static_assert(spi_frame_mask(SpiDataSize::bits8) == 0xFFu && spi_data_bits(SpiDataSize::bits16) == 16u);

// The four modes.
static_assert(!spi_mode_cpol(SpiMode::mode1) && spi_mode_cpha(SpiMode::mode1));
static_assert(spi_mode_cpol(SpiMode::mode2) && !spi_mode_cpha(SpiMode::mode2));
static_assert(spi_mode_cpol(SpiMode::mode3) && spi_mode_cpha(SpiMode::mode3));

// The refusals spi_config_valid() owes the chapter and the errata.
static_assert(spi_config_valid(SpiConfig{}));
static_assert(!spi_config_valid(SpiConfig{.crc = true, .crc_polynomial = 0x1000u}));
static_assert(!spi_config_valid(SpiConfig{.crc = true, .crc_polynomial = 0}));
static_assert(spi_config_valid(SpiConfig{.crc = true, .crc_polynomial = 0x1021u | 1u}));
static_assert(!spi_config_valid(SpiConfig{.role = SpiRole::client, .nss = SpiNss::hardware_output}));
static_assert(!spi_config_valid(SpiConfig{.nss = SpiNss::software,
                                          .frame_format = SpiFrameFormat::ti}));
static_assert(!spi_config_valid(SpiConfig{.lsb_first = true, .nss = SpiNss::hardware_output,
                                          .frame_format = SpiFrameFormat::ti}));

// The control words: a mode 3 host at /16 under software select.
static_assert(spi_cr1_of(SpiConfig{.mode = SpiMode::mode3, .clock = SpiClock::div16}) ==
              (SPI_CR1_CPHA | SPI_CR1_CPOL | SPI_CR1_MSTR | (3u << SPI_CR1_BR_Pos) | SPI_CR1_SSM |
               SPI_CR1_SSI));
// A client under software management keeps SSI LOW: that is "selected".
static_assert((spi_cr1_of(SpiConfig{.role = SpiRole::client}) & (SPI_CR1_SSM | SPI_CR1_SSI)) == SPI_CR1_SSM);
static_assert(spi_cr1_of(SpiConfig{.direction = SpiDirection::half_duplex_out}) &
              (SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE));
static_assert((spi_cr1_of(SpiConfig{.direction = SpiDirection::receive_only}) & SPI_CR1_RXONLY) != 0u);
static_assert(spi_cr2_of(SpiConfig{.nss = SpiNss::hardware_output, .dma_receive = true}) ==
              (SPI_CR2_SSOE | SPI_CR2_RXDMAEN));
static_assert(spi_master_receive_only(SpiConfig{.direction = SpiDirection::receive_only}));
static_assert(!spi_master_receive_only(SpiConfig{.role = SpiRole::client,
                                                 .direction = SpiDirection::receive_only}));

// The errata's table (ES0206 2.12.4).
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::very_high) == 84'000'000UL);
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::low) == 25'000'000UL);
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::very_high, true) == 42'000'000UL);
// The default read off it: medium up to its own ceiling, high above, at every
// APB rate this family reaches (100 MHz at most, the STM32F411's APB2).
static_assert(spi_default_sck_speed(75'000'000UL) == PinSpeed::medium);
static_assert(spi_default_sck_speed(75'000'001UL) == PinSpeed::high);
static_assert(spi_default_sck_speed(100'000'000UL) == PinSpeed::high);

// 28.4.4's clock generator, against the chapter's own table 127. With the
// master clock out the divisor is 256 x (2 x I2SDIV + ODD) whatever the
// channel width, which is the MCK = 256 x FS rule.
static_assert(i2s_frame_factor(false, false) == 32u && i2s_frame_factor(true, false) == 64u);
static_assert(i2s_frame_factor(false, true) == 256u && i2s_frame_factor(true, true) == 256u);
static_assert(i2s_fs_hz(12'288'000UL, 12, false, false, false) == 16'000UL);
static_assert(i2s_fs_hz(1'536'000UL, 2, false, false, false) == 12'000UL);
static_assert(i2s_prescaler_for(12'288'000UL, 48'000UL, false, false)->div == 4u);
static_assert(!i2s_prescaler_for(12'288'000UL, 48'000UL, false, false)->odd);
// Table 127's 16-bit 48 kHz row: PLLI2S at 192/5 of a 1 MHz VCO input is
// 38.4 MHz, I2SDIV 12 with ODD - and the result is exact.
static_assert(i2s_fs_hz(38'400'000UL, 12, true, false, false) == 48'000UL);
// Out of range at both ends: a divisor below 4 and one above 511.
static_assert(!i2s_prescaler_for(1'000'000UL, 48'000UL, false, false).has_value());
static_assert(!i2s_prescaler_for(200'000'000UL, 8'000UL, false, false).has_value());
static_assert(i2s_config_valid(I2sConfig{}));
static_assert(!i2s_config_valid(I2sConfig{.div = 1}));
static_assert(!i2s_config_valid(I2sConfig{.pcm_long_frame = true}));
static_assert(i2s_config_valid(I2sConfig{.standard = I2sStandard::pcm, .pcm_long_frame = true}));
// A 24-bit datum forces a 32-bit channel whatever CHLEN says (28.5.8).
static_assert(i2s_channel_is_32(I2sConfig{.data = I2sDataLength::bits24}));
static_assert(!i2s_channel_is_32(I2sConfig{}));
static_assert((i2s_i2scfgr_of(I2sConfig{.mode = I2sMode::host_transmit}) &
               (SPI_I2SCFGR_I2SMOD | SPI_I2SCFGR_I2SCFG_Msk)) ==
              (SPI_I2SCFGR_I2SMOD | (2u << SPI_I2SCFGR_I2SCFG_Pos)));
static_assert(i2s_i2spr_of(I2sConfig{.master_clock_out = true, .div = 3, .odd = true}) ==
              (SPI_I2SPR_MCKOE | SPI_I2SPR_ODD | 3u));

// The pads.
static_assert(!spi_pins_valid(SpiPins{}));
static_assert(!i2s_pins_valid(I2sPins{}));

} // namespace brio
