/*
 * spi.hpp
 *
 * The STM32H5's SPI (RM0481 ch. 58) for a program that talks to devices
 * on an SPI bus - a display, a flash chip, a converter, several of them
 * sharing the wires - or that answers on such a bus as a client. It holds
 * the three layers every brio bus driver has (docs/design/spi-bus.md):
 *
 *   Spi<n>          the resource: SPIn, n = 1..6 where the part has it -
 *                   its registers, gate, reset, kernel-clock field, NVIC
 *                   line and GPDMA requests, one verb per register fact,
 *                   under the chapter's one discipline: configuration only
 *                   with SPE clear (58.11.1, SPE);
 *   SpiHost<...>    the task util/spi_bus.hpp's arbiter runs transactions
 *                   on: the Request every family's SpiHost carries, a
 *                   polled loop, the GPDMA engines;
 *   SpiClient<...>  the other end of the wire: the hardware select input,
 *                   the RDY output, the underrun pattern, polled runs.
 *
 * The block is a new generation, not the STM32G0's or the STM32F4's (a
 * transfer counter, packet thresholds, eight registers of another layout),
 * so it is written here and no IP stratum is shared with those families.
 *
 * The smallest use, a device behind the arbiter, its select an ordinary
 * GPIO the host drives around the transaction (an excerpt: `P` is the
 * platform, `clock` the board's clock after its init(), `Device` the
 * requesting active object, `rx` its buffer; docs/stm32h5/spi.md opens
 * with a fuller one, a command and data on the GPDMA's engines):
 *
 *     constexpr brio::SpiPins bus_pins{.sck = {'A', 5, brio::PinFunction::af5},
 *                                      .miso = {'A', 6, brio::PinFunction::af5},
 *                                      .mosi = {'A', 7, brio::PinFunction::af5}};
 *     using Bus = brio::SpiHost<1, bus_pins>;          // polled only, the HSI as kernel clock
 *     using Arb = brio::SpiBus<Bus, P>;
 *     using Cs = brio::Pin<'A', 4>;
 *     Cs::output(true);                                // the select parked high
 *     if (!Bus::init(clock, 8'000'000)) { ... }        // after the clock task; an 8 MHz ceiling
 *     Bus::Request r{};
 *     r.cs = Cs::ref();
 *     r.rx = brio::lend<brio::Lease::reply>(rx);       // tx left null: all-ones sent
 *     r.len = 8;
 *     r.reply = brio::reply_to<Device, brio::SpiDone>();
 *     brio::post<Arb>(r);
 *
 * Who calls what. SpiHost::init() and SpiClient::init() are main-context
 * setup verbs, called after the clock task's init() and before interrupts
 * are enabled globally. start() is called by the arbiter in its dispatch
 * (or by a program that owns the bus alone); a polled request runs to its
 * end inside it with interrupts enabled, a request on the engines returns
 * at once and dma_isr(), the body the program binds to the two channels'
 * vectors, ends it. The verbs that reshape the bus (prime(), bit_order(),
 * recover(), release()) want an idle bus. Spi<n>'s verbs are plain
 * register accesses with no guard of their own. Every wait is bounded and
 * answers false (or spi_stalled) when its bound runs out. A request's
 * buffers are lent until its SpiDone (kernel/borrowed.hpp, Lease::reply).
 *
 * The facts of the silicon that shape the code, each with its section:
 *
 *  - CONFIGURATION ONLY WITH SPE CLEAR. CFG1, CFG2, CRCPOLY, UDRDR and
 *    IOLOCK are write-protected while SPE is set (58.11.1), and TSIZE is
 *    written "when the SPI must be disabled" (58.11.2). Disabling flushes
 *    both FIFOs, resets the state machine and initializes the CRC
 *    (58.11.1, SPE), which 58.4.12 recommends before every transfer
 *    "even if the SPI configuration is not changed". So the host disables
 *    and enables the block at every phase - the count of a phase cannot be
 *    written otherwise - and writes CFG1 and CFG2 in the same window only
 *    when the request's mode, rate or frame size differ from the last.
 *  - THE RUN IS THE HARDWARE'S (TSIZE, 58.4.12 "Hardware data counter"):
 *    the master clocks exactly TSIZE frames and raises EOT, so the loop
 *    counts nothing to stop the clock and a write past the run is
 *    discarded. EOT comes when the last bit is sampled (ES0565 2.18.2),
 *    half an SCK period before the frame's last edge in the CPHA = 0
 *    modes, so the host waits for the SCK pad's idle level there.
 *  - AFCNTR KEEPS A DISABLED HOST'S OUTPUTS DRIVEN (58.11.4): set on every
 *    host, so SCK sits at the polarity CFG2 holds while the block is off
 *    between phases and between requests, and a mode change moves the pad
 *    at once, before the select falls. It "must not be set" in slave mode:
 *    the client's configuration refuses it.
 *  - THE FIFOS ARE THE WRITE-AHEAD: sixteen bytes each way on SPI1..3,
 *    eight on SPI4..6 (table 645). The polled loop keeps as many frames in
 *    flight as the receive FIFO holds, so no frame can be lost to an
 *    overrun however late the loop is, and the clock runs back to back
 *    while it keeps up.
 *  - THE SELECT IS A GPIO. A hardware NSS output follows CSTART and EOT
 *    (58.4.7), and a request has two phases with two counts, so the
 *    hardware select would rise between a command and its data. SSOE,
 *    SSOM, MSSI and MIDI stay the resource's (Spi<n>::configure()).
 *  - THE KERNEL CLOCK (11.8.42, DS14258 table 21): the SPI's rate divides
 *    a kernel clock that must stay at or below 125 MHz at VOS0 and 50 MHz
 *    at VOS3. SPI1..3 take PLL1's Q output, PLL2's or PLL3's P outputs,
 *    AUDIOCLK (a pad, not offered) or per_ck; SPI4..6 take their bus clock
 *    (above the ceiling at 250 MHz), PLL2/PLL3's Q outputs, the HSI, the
 *    CSI or the HSE. The HSI, which the clock task always keeps running, is
 *    every instance's default: per_ck at its reset selection on SPI1..3, the
 *    HSI's own code on SPI4..6. A PLL output is a kernel clock only where
 *    the program's Clock type asks for it (PllOutputs, stm32h5/clock.hpp):
 *    a host or client naming one the type does not run does not compile,
 *    and one above the ceiling does not either. A clock task that runs the
 *    HSI undivided (64 MHz) at VOS3, whose ceiling is 50 MHz, makes the
 *    HSI default a compile error; a PLL output is SPI1..3's other way.
 *  - ES0565 2.18.1 (no workaround on revision X): a client's RDY fails
 *    when SCK exceeds twice its APB clock with 8..15-bit frames, six times
 *    it with 16..23, fourteen times it with 24..32 - a client's program
 *    keeps its APB clock above that (docs/stm32h5/spi.md). 2.18.2:
 *    disabling right after EOT truncates the outputs. At a request's end
 *    the host does not disable: it leaves the block enabled and disables
 *    it at the next start, with the select already high. Between a
 *    command phase and its data phase it does disable with the select
 *    low: in the CPHA = 0 modes after the SCK pad reads its idle level
 *    (the last pulse whole), in the CPHA = 1 modes right after EOT, which
 *    there follows the last sampling edge; RM0481 58.4.13 ("Controlling
 *    the I/Os") warns that MOSI may then change at once, so the last
 *    bit's hold after its sampling edge is the time from EOT to the
 *    disable's store (docs/stm32h5/spi.md, "Where the request ends").
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <bit>
#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "stm32h5xx.h"

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "util/clock.hpp"
#include "util/spi_bus.hpp"

namespace brio {

// =============================================================================
// The vocabulary (58.11.3, 58.11.4)
// =============================================================================

/// Which end of the bus this instance is (CFG2.MASTER). A host whose
/// select input goes active raises MODF and the silicon clears MASTER and
/// SPE (58.5.2); the host task never arms that input (SSM with SSI high).
enum class SpiRole : uint8_t { host = 1, client = 0 };

/// The four clock phase/polarity combinations, spelled as every target
/// spells them: bit 1 CPOL, bit 0 CPHA.
enum class SpiMode : uint8_t {
    mode0 = 0,   ///< SCK idle low,  first edge captures
    mode1 = 1,   ///< SCK idle low,  second edge captures
    mode2 = 2,   ///< SCK idle high, first edge captures
    mode3 = 3,   ///< SCK idle high, second edge captures
};

constexpr bool spi_cpol(SpiMode m) { return (static_cast<uint8_t>(m) & 0x02u) != 0; }
constexpr bool spi_cpha(SpiMode m) { return (static_cast<uint8_t>(m) & 0x01u) != 0; }

/// The master's rate: CFG1.MBR's eight divisions of the kernel clock and
/// BPASS, the kernel clock undivided (58.11.3). The name is the division.
enum class SpiClock : uint8_t {
    div2 = 0, div4 = 1, div8 = 2, div16 = 3,
    div32 = 4, div64 = 5, div128 = 6, div256 = 7,
    bypass = 8,
};

constexpr uint16_t spi_division(SpiClock c) {
    return c == SpiClock::bypass ? uint16_t{1} : static_cast<uint16_t>(2u << static_cast<uint8_t>(c));
}

/// What SCK a code produces from a kernel clock of `ker_hz`.
constexpr uint32_t spi_sck_hz(uint32_t ker_hz, SpiClock c) { return ker_hz / spi_division(c); }

/// The FASTEST code at or below `max_sck_hz`: the bypass first, then /2 to
/// /256. Nullopt when even /256 is faster - a ceiling is never rounded up.
constexpr std::optional<SpiClock> spi_rate_for(uint32_t ker_hz, uint32_t max_sck_hz) {
    if (ker_hz == 0u || max_sck_hz == 0u) {
        return {};
    }
    if (ker_hz <= max_sck_hz) {
        return SpiClock::bypass;
    }
    for (uint8_t i = 0; i <= static_cast<uint8_t>(SpiClock::div256); ++i) {
        const SpiClock c = static_cast<SpiClock>(i);
        if (spi_sck_hz(ker_hz, c) <= max_sck_hz) {
            return c;
        }
    }
    return {};
}

/// CFG1.DSIZE, the frame in bits, 4..32 (the code is bits - 1; codes 0..2
/// are "not used"). SPI4..6 stop at 16 (table 645).
enum class SpiDataSize : uint8_t {
    bits4 = 3, bits5, bits6, bits7, bits8, bits9, bits10, bits11, bits12,
    bits13, bits14, bits15, bits16, bits17, bits18, bits19, bits20, bits21,
    bits22, bits23, bits24, bits25, bits26, bits27, bits28, bits29, bits30,
    bits31, bits32,
};

constexpr uint8_t spi_data_bits(SpiDataSize d) { return static_cast<uint8_t>(static_cast<uint8_t>(d) + 1u); }
constexpr std::optional<SpiDataSize> spi_data_size_of(uint8_t bits) {
    if (bits < 4u || bits > 32u) {
        return {};
    }
    return static_cast<SpiDataSize>(bits - 1u);
}
/// The bytes a frame occupies in a FIFO (58.4.12, "Data packet control"):
/// 1 up to 8 bits, 2 up to 16, 3 up to 24, 4 above.
constexpr uint8_t spi_fifo_frame_bytes(uint8_t bits) { return static_cast<uint8_t>((bits + 7u) / 8u); }
/// The access a frame takes at the data registers and in a buffer: a byte
/// up to 8 bits, a half-word up to 16, a word above (58.4.9: the data is
/// right-aligned on 8, 16 or 32 bits).
[[gnu::always_inline]] constexpr uint8_t spi_access_bytes(uint8_t bits) {
    return bits <= 8u ? uint8_t{1} : (bits <= 16u ? uint8_t{2} : uint8_t{4});
}

/// CFG2.COMM (58.4.4).
enum class SpiCommunication : uint8_t { full_duplex = 0, transmit_only = 1, receive_only = 2, half_duplex = 3 };

/// CFG2.SP: Motorola or TI (58.5.1).
enum class SpiFrameFormat : uint8_t { motorola = 0, ti = 1 };

/// The select's arrangement (58.4.7): `software` is SSM with SSI driving
/// the internal input; `hardware_input` the NSS pad as the select input (a
/// client's, or a host's multimaster guard); `hardware_output` a host's
/// NSS pad driven from CSTART to EOT (SSOE); `hardware_pulse` that pad
/// pulsed inactive between frames (SSOE and SSOM, with a frame gap of two
/// SCK periods or more).
enum class SpiNss : uint8_t { software, hardware_input, hardware_output, hardware_pulse };

/// CFG1.UDRCFG: what a client sends once its transmit FIFO is empty
/// (58.5.2, figure 827) - the UDRDR pattern, or the frames it received.
enum class SpiUnderrun : uint8_t { pattern = 0, repeat = 1 };

/// The kernel clock a task selects (the file header): `hsi` on every
/// instance; `csi`, `hse` and `pclk` on SPI4..6 alone, SPI1..3 reaching
/// them only through per_ck, a selector shared with other blocks that this
/// driver never writes; PLL1's Q output and PLL2's and PLL3's P outputs on
/// SPI1..3, PLL2's and PLL3's Q outputs on SPI4..6 (11.8.42), each running
/// only where the program's Clock type asks for it (PllOutputs).
enum class SpiKernel : uint8_t { hsi, csi, hse, pclk, pll1_q, pll2_p, pll3_p, pll2_q, pll3_q };

/// SPI_SR (58.11.6); the clearable ones share their bit with SPI_IFCR.
struct SpiFlag {
    static constexpr uint32_t rxp = SPI_SR_RXP;
    static constexpr uint32_t txp = SPI_SR_TXP;
    static constexpr uint32_t dxp = SPI_SR_DXP;
    static constexpr uint32_t eot = SPI_SR_EOT;
    static constexpr uint32_t txtf = SPI_SR_TXTF;
    static constexpr uint32_t underrun = SPI_SR_UDR;
    static constexpr uint32_t overrun = SPI_SR_OVR;
    static constexpr uint32_t crc_error = SPI_SR_CRCE;
    static constexpr uint32_t ti_frame_error = SPI_SR_TIFRE;
    static constexpr uint32_t mode_fault = SPI_SR_MODF;
    static constexpr uint32_t suspended = SPI_SR_SUSP;
    static constexpr uint32_t txc = SPI_SR_TXC;
    static constexpr uint32_t rx_word = SPI_SR_RXWNE;
    static constexpr uint32_t rx_level = SPI_SR_RXPLVL;
    /// Every flag SPI_IFCR clears (58.11.7).
    static constexpr uint32_t clearable = eot | txtf | underrun | overrun | crc_error | ti_frame_error |
                                          mode_fault | suspended;
    static constexpr uint32_t errors = underrun | overrun | crc_error | ti_frame_error | mode_fault;
};
static_assert(SPI_IFCR_EOTC == SPI_SR_EOT && SPI_IFCR_TXTFC == SPI_SR_TXTF && SPI_IFCR_UDRC == SPI_SR_UDR &&
                  SPI_IFCR_OVRC == SPI_SR_OVR && SPI_IFCR_CRCEC == SPI_SR_CRCE &&
                  SPI_IFCR_TIFREC == SPI_SR_TIFRE && SPI_IFCR_MODFC == SPI_SR_MODF &&
                  SPI_IFCR_SUSPC == SPI_SR_SUSP,
              "58.11.7: each clear bit sits on its flag's bit");

/// SPI_IER (58.11.5).
struct SpiInterrupt {
    static constexpr uint32_t rxp = SPI_IER_RXPIE;
    static constexpr uint32_t txp = SPI_IER_TXPIE;
    static constexpr uint32_t dxp = SPI_IER_DXPIE;
    static constexpr uint32_t eot = SPI_IER_EOTIE;
    static constexpr uint32_t txtf = SPI_IER_TXTFIE;
    static constexpr uint32_t underrun = SPI_IER_UDRIE;
    static constexpr uint32_t overrun = SPI_IER_OVRIE;
    static constexpr uint32_t crc_error = SPI_IER_CRCEIE;
    static constexpr uint32_t ti_frame_error = SPI_IER_TIFREIE;
    static constexpr uint32_t mode_fault = SPI_IER_MODFIE;
    static constexpr uint32_t all = rxp | txp | dxp | eot | txtf | underrun | overrun | crc_error |
                                    ti_frame_error | mode_fault;
};

// =============================================================================
// The pads
// =============================================================================

/// The pads of a link, each with the AF the part's data sheet gives the
/// signal there (DS14258 tables 15 and 16, DS14540 tables 14 and 15); a
/// pad left default-constructed is not named. `rdy` is the optional RDY
/// pad (58.4.8): named on a host, the host reads it and waits
/// for a client that is not ready; named on a client, the client drives it.
/// `speed` is the slew class (OSPEEDR) of every pad this end drives - a
/// property of the connection: medium by default, the class for flying
/// wires (docs/stm32h5/spi.md, "The pads").
struct SpiPins {
    PinSel sck{};
    PinSel miso{};
    PinSel mosi{};
    PinSel nss{};
    PinSel rdy{};
    PinSpeed speed = PinSpeed::medium;
};

constexpr bool spi_pin_named(const PinSel& p) { return p.port != 0; }

/// One named pad of SPIn for signal `s`: bonded by the build's package, and
/// where the pad map was read, carrying that signal at that AF.
constexpr bool spi_pin_ok(uint8_t n, SpiSignal s, const PinSel& p) {
    if (!p.valid()) {
        return false;
    }
    if (!spi_pad_map_read) {
        return true;
    }
    return spi_pad_function(n, s, p.port, p.pin) == static_cast<uint8_t>(p.function);
}

constexpr bool spi_pins_collide(const PinSel& a, const PinSel& b) {
    return spi_pin_named(a) && spi_pin_named(b) && a.port == b.port && a.pin == b.pin;
}

/// Whether `p` is a link of SPIn: SCK named and right, every other named
/// pad right, no pad named twice.
constexpr bool spi_pins_valid(uint8_t n, const SpiPins& p) {
    if (!spi_pin_ok(n, SpiSignal::sck, p.sck)) {
        return false;
    }
    if (spi_pin_named(p.miso) && !spi_pin_ok(n, SpiSignal::miso, p.miso)) {
        return false;
    }
    if (spi_pin_named(p.mosi) && !spi_pin_ok(n, SpiSignal::mosi, p.mosi)) {
        return false;
    }
    if (spi_pin_named(p.nss) && !spi_pin_ok(n, SpiSignal::nss, p.nss)) {
        return false;
    }
    if (spi_pin_named(p.rdy) && !spi_pin_ok(n, SpiSignal::rdy, p.rdy)) {
        return false;
    }
    const PinSel* all[5] = {&p.sck, &p.miso, &p.mosi, &p.nss, &p.rdy};
    for (uint8_t i = 0; i < 5u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 5u; ++j) {
            if (spi_pins_collide(*all[i], *all[j])) {
                return false;
            }
        }
    }
    return true;
}

/// DS14258 table 115's master ceiling for the SCK pad: 3 MHz on PB13 (its
/// note 2), elsewhere 135 MHz with VDD from 2.7 V to 3.6 V and 120 MHz from
/// 1.71 V. The driver does not know VDD, so it takes the lower row: 120 MHz,
/// below the 125 MHz a kernel clock may reach at VOS0 (table 21).
constexpr uint32_t spi_sck_pad_ceiling_hz(const PinSel& sck) {
    return (sck.port == 'B' && sck.pin == 13u) ? 3'000'000u : 120'000'000u;
}

// =============================================================================
// The kernel clock (11.8.42; DS14258 table 21)
// =============================================================================

/// SPIxSEL's code for kernel `k` on SPIn, 0xFF for a source the instance
/// has not got (or that this driver does not select: the file header).
/// PLL3's codes are reserved where the part has no PLL3 (the H543/H553,
/// 11.8.42), and refused there.
constexpr uint8_t spi_kernel_code(uint8_t n, SpiKernel k) {
    if (n <= 3u) {
        switch (k) {
            case SpiKernel::hsi: return 4;   // per_ck, CKPERSEL at its reset value
            case SpiKernel::pll1_q: return 0;
            case SpiKernel::pll2_p: return 1;
            case SpiKernel::pll3_p: return pll3_present ? uint8_t{2} : uint8_t{0xFF};
            default: return 0xFF;
        }
    }
    switch (k) {
        case SpiKernel::pclk: return 0;
        case SpiKernel::hsi: return 3;
        case SpiKernel::csi: return 4;
        case SpiKernel::hse: return 5;
        case SpiKernel::pll2_q: return 1;
        case SpiKernel::pll3_q: return pll3_present ? uint8_t{2} : uint8_t{0xFF};
        default: return 0xFF;
    }
}

/// The PLL output behind a PLL kernel, or nullopt for the others.
constexpr std::optional<PllOutput> spi_kernel_pll(SpiKernel k) {
    switch (k) {
        case SpiKernel::pll1_q: return PllOutput::pll1_q;
        case SpiKernel::pll2_p: return PllOutput::pll2_p;
        case SpiKernel::pll3_p: return PllOutput::pll3_p;
        case SpiKernel::pll2_q: return PllOutput::pll2_q;
        case SpiKernel::pll3_q: return PllOutput::pll3_q;
        default: return std::nullopt;
    }
}

/// Whether the clock task of type C keeps kernel `k` running: the HSI and
/// the bus clock always, the CSI and the HSE where the task keeps them on,
/// a PLL output where the type asks for it.
template <typename C>
constexpr bool spi_kernel_runs(SpiKernel k) {
    switch (k) {
        case SpiKernel::hsi: return true;
        case SpiKernel::csi: return C::csi_runs;
        case SpiKernel::hse: return C::hse_runs;
        case SpiKernel::pclk: return true;
        default: return pll_output_hz<C>(*spi_kernel_pll(k)) != 0u;
    }
}

/// The kernel clock's rate on SPIn under the clock task of type C. The bus
/// clock (SPIxSEL code 000, 11.8.42) is SPI4's and SPI6's PCLK2 and SPI5's
/// PCLK3; SPI1..3 never take it here. A PLL output is the rate the type
/// states for it (0 where it does not run). Under a DynamicClock the bus
/// clock is no constant (0 here): a check on it is asked of each rate of
/// the pack (clock_every_rate(), stm32h5/clock.hpp).
template <typename C>
constexpr uint32_t spi_kernel_hz(uint8_t n, SpiKernel k) {
    switch (k) {
        case SpiKernel::hsi: return hsi_undivided_hz >> C::hsidiv;
        case SpiKernel::csi: return csi_hz;
        case SpiKernel::hse: return C::hse_clock_hz;
        case SpiKernel::pclk:
            if constexpr (C::is_static) {
                return n == 5u ? C::pclk3_hz : C::pclk2_hz;
            } else {
                return 0u;   // moves with the rate: the host's commit() learns it
            }
        default: return pll_output_hz<C>(*spi_kernel_pll(k));
    }
}

/// DS14258 table 21's ceiling for fspi_ker_ck at each voltage scale.
constexpr uint32_t spi_kernel_ceiling_hz(VoltageScale s) {
    switch (s) {
        case VoltageScale::vos0: return 125'000'000u;
        case VoltageScale::vos1: return 100'000'000u;
        case VoltageScale::vos2: return 75'000'000u;
        default: return 50'000'000u;
    }
}

// =============================================================================
// The resource's configuration (58.4.10)
// =============================================================================

/// Everything CFG1, CFG2, CRCPOLY, UDRDR and the configuring bits of CR1
/// hold: what Spi<n>::configure() writes with SPE clear.
struct SpiConfig {
    SpiRole role = SpiRole::host;
    SpiMode mode = SpiMode::mode0;
    SpiDataSize bits = SpiDataSize::bits8;
    SpiClock clock = SpiClock::div16;
    bool lsb_first = false;
    SpiNss nss = SpiNss::software;
    bool nss_active_high = false;     ///< SSIOP
    bool software_select = false;     ///< SSI's level under SpiNss::software: true = selected
    SpiCommunication communication = SpiCommunication::full_duplex;
    bool half_duplex_transmit = false;   ///< HDDIR
    SpiFrameFormat format = SpiFrameFormat::motorola;
    uint8_t fifo_threshold = 1;       ///< frames a packet, 1..16 (FTHLV + 1)
    bool dma_transmit = false;
    bool dma_receive = false;
    bool crc = false;
    uint8_t crc_bits = 8;             ///< CRCSIZE + 1: the CRC frame's length
    uint32_t crc_polynomial = 0x107u; ///< CRCPOLY, its top bit the polynomial's length
    bool crc_full = false;            ///< CRC33_17: a 33- or 17-bit polynomial
    bool crc_tx_ones = false;         ///< TCRCINI
    bool crc_rx_ones = false;         ///< RCRCINI
    SpiUnderrun underrun = SpiUnderrun::pattern;
    uint32_t underrun_pattern = 0;    ///< UDRDR
    bool ready = false;               ///< RDIOM: the RDY pad is read (host) or driven (client)
    bool ready_active_low = false;    ///< RDIOP
    bool keep_outputs = false;        ///< AFCNTR: a disabled host keeps driving its outputs
    bool swap_data_pads = false;      ///< IOSWP
    uint8_t frame_gap = 0;            ///< MIDI: idle SCK periods between frames, 0..15
    uint8_t select_lead = 0;          ///< MSSI: SCK periods from NSS to the first edge, 0..15
    bool receive_suspend = false;     ///< MASRX
    bool sample_late = false;         ///< DRDS, where it exists
};

/// The polynomial's length in bits: its highest set bit's position plus
/// one, or 17/33 with CRC33_17 (58.5.3).
constexpr uint8_t spi_crc_polynomial_bits(uint32_t poly, bool full, uint8_t max_bits) {
    if (full) {
        return static_cast<uint8_t>(max_bits + 1u);
    }
    return poly == 0u ? uint8_t{0} : static_cast<uint8_t>(32u - static_cast<uint32_t>(std::countl_zero(poly)));
}

/// The chapter's rules for SPIn, refused rather than written.
constexpr bool spi_config_valid(uint8_t n, const SpiConfig& c) {
    const uint8_t bits = spi_data_bits(c.bits);
    const uint8_t max = spi_max_bits(n);
    if (bits < 4u || bits > max) {
        return false;   // table 645's sizes
    }
    if (c.fifo_threshold < 1u || c.fifo_threshold > 16u ||
        static_cast<uint32_t>(c.fifo_threshold) * spi_fifo_frame_bytes(bits) > spi_fifo_bytes(n) / 2u) {
        return false;   // 58.4.12: a packet no larger than half the FIFO
    }
    if (c.crc) {
        if (c.crc_bits < 4u || c.crc_bits > max || c.crc_bits % bits != 0u) {
            return false;   // CRCSIZE: the frame's length or a multiple of it, no wider than the class
        }
        const uint8_t poly_bits = spi_crc_polynomial_bits(c.crc_polynomial, c.crc_full, max);
        if (poly_bits <= bits || (!c.crc_full && poly_bits > max)) {
            return false;   // 58.5.3: the polynomial longer than the frame
        }
    }
    if (c.frame_gap > 15u || c.select_lead > 15u) {
        return false;
    }
    if (c.format == SpiFrameFormat::ti && (c.frame_gap != 0u || c.select_lead != 0u)) {
        return false;   // MIDI and MSSI: "not supported in TI mode"
    }
    if (c.role == SpiRole::client) {
        if (c.keep_outputs) {
            return false;   // 58.11.4: AFCNTR "must not be set, when the block is in slave mode"
        }
        if (c.nss == SpiNss::hardware_output || c.nss == SpiNss::hardware_pulse) {
            return false;   // SSOE is a master's
        }
        if (c.receive_suspend) {
            return false;   // MASRX is a master's
        }
    }
    if (c.nss == SpiNss::hardware_pulse && c.frame_gap < 2u) {
        return false;   // 58.4.7 c): the pulse needs MIDI > 1
    }
    if (c.select_lead != 0u && c.nss != SpiNss::hardware_output && c.nss != SpiNss::hardware_pulse) {
        return false;   // MSSI takes effect with SSOE alone (58.11.4)
    }
    if (c.ready && bits < 8u) {
        return false;   // 58.11.4, RDIOM: kept at zero below 8-bit frames
    }
    if (c.sample_late && !spi_has_sampling_delay) {
        return false;   // table 645's note
    }
    return true;
}

/// CFG1's word for `c`.
constexpr uint32_t spi_cfg1(const SpiConfig& c) {
    uint32_t v = static_cast<uint32_t>(static_cast<uint8_t>(c.bits)) << SPI_CFG1_DSIZE_Pos;
    v |= static_cast<uint32_t>(c.fifo_threshold - 1u) << SPI_CFG1_FTHLV_Pos;
    if (c.clock == SpiClock::bypass) {
        v |= SPI_CFG1_BPASS;
    } else {
        v |= static_cast<uint32_t>(c.clock) << SPI_CFG1_MBR_Pos;
    }
    if (c.underrun == SpiUnderrun::repeat) {
        v |= SPI_CFG1_UDRCFG;
    }
    if (c.dma_receive) {
        v |= SPI_CFG1_RXDMAEN;
    }
    if (c.dma_transmit) {
        v |= SPI_CFG1_TXDMAEN;
    }
    if (c.crc) {
        v |= SPI_CFG1_CRCEN | (static_cast<uint32_t>(c.crc_bits - 1u) << SPI_CFG1_CRCSIZE_Pos);
    }
#if defined(SPI_CFG1_DRDS)
    if (c.sample_late) {
        v |= SPI_CFG1_DRDS;
    }
#endif
    return v;
}

/// CFG2's word for `c`.
constexpr uint32_t spi_cfg2(const SpiConfig& c) {
    uint32_t v = static_cast<uint32_t>(c.communication) << SPI_CFG2_COMM_Pos;
    v |= static_cast<uint32_t>(c.format) << SPI_CFG2_SP_Pos;
    v |= static_cast<uint32_t>(c.frame_gap) << SPI_CFG2_MIDI_Pos;
    v |= static_cast<uint32_t>(c.select_lead) << SPI_CFG2_MSSI_Pos;
    if (c.role == SpiRole::host) {
        v |= SPI_CFG2_MASTER;
    }
    if (spi_cpol(c.mode)) {
        v |= SPI_CFG2_CPOL;
    }
    if (spi_cpha(c.mode)) {
        v |= SPI_CFG2_CPHA;
    }
    if (c.lsb_first) {
        v |= SPI_CFG2_LSBFRST;
    }
    if (c.nss == SpiNss::software) {
        v |= SPI_CFG2_SSM;
    }
    if (c.nss == SpiNss::hardware_output || c.nss == SpiNss::hardware_pulse) {
        v |= SPI_CFG2_SSOE;
    }
    if (c.nss == SpiNss::hardware_pulse) {
        v |= SPI_CFG2_SSOM;
    }
    if (c.nss_active_high) {
        v |= SPI_CFG2_SSIOP;
    }
    if (c.ready) {
        v |= SPI_CFG2_RDIOM;
    }
    if (c.ready_active_low) {
        v |= SPI_CFG2_RDIOP;
    }
    if (c.keep_outputs) {
        v |= SPI_CFG2_AFCNTR;
    }
    if (c.swap_data_pads) {
        v |= SPI_CFG2_IOSWP;
    }
    return v;
}

/// CR1's configuring bits for `c` (SPE clear): SSI, HDDIR, MASRX and the
/// CRC's initial patterns and full-size bit. Under SpiNss::software a host
/// keeps SSI at the inactive level (SSIOP's opposite), or MODF demotes it.
constexpr uint32_t spi_cr1(const SpiConfig& c) {
    uint32_t v = 0;
    const bool ssi_active =
        c.nss == SpiNss::software && (c.role == SpiRole::client ? c.software_select : false);
    // The internal select is active when SSI equals SSIOP (58.4.7).
    if (ssi_active == c.nss_active_high) {
        v |= SPI_CR1_SSI;
    }
    if (c.half_duplex_transmit) {
        v |= SPI_CR1_HDDIR;
    }
    if (c.receive_suspend) {
        v |= SPI_CR1_MASRX;
    }
    if (c.crc_full) {
        v |= SPI_CR1_CRC33_17;
    }
    if (c.crc_tx_ones) {
        v |= SPI_CR1_TCRCINI;
    }
    if (c.crc_rx_ones) {
        v |= SPI_CR1_RCRCINI;
    }
    return v;
}

// =============================================================================
// The resource
// =============================================================================

/**
 * Spi<n> - SPIn's register file and its identity, no policy. Every verb
 * that writes a protected register refuses (false) while SPE is set, so no
 * caller has to remember which field 58.11 protects.
 */
template <uint8_t n>
struct Spi {
    static_assert(spi_known,
                  "brio Spi: this part's reference manual was not read (the H503's RM0492, the "
                  "H5Ex/H5Fx classes'): the SPI is refused by name (stm32h5/device_tables.hpp)");
    static_assert(spi_present(n), "brio Spi: the device header declares no such SPI instance");

    Spi() = delete;

    static constexpr uint8_t index = n;
    static constexpr uint8_t max_bits = spi_max_bits(n);
    static constexpr uint8_t fifo_bytes = spi_fifo_bytes(n);
    /// Table 645: the I2S is on SPI1..3 (not driven by this file).
    static constexpr bool has_i2s = n <= 3u;

    static SPI_TypeDef& regs() { return *reinterpret_cast<SPI_TypeDef*>(spi_base(n)); }
    static constexpr IRQn_Type irq() { return spi_irq(n); }
    static constexpr uint8_t dma_rx_request() { return gpdma_spi_rx_request(n); }
    static constexpr uint8_t dma_tx_request() { return gpdma_spi_tx_request(n); }
    static volatile void* tx_address() { return &regs().TXDR; }
    static volatile void* rx_address() { return &regs().RXDR; }

    // ---- the gate, the reset, the kernel clock ---------------------------------
    static void bus_clock(bool on) {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            Rcc::apb2_clock(g.mask, on);
        } else if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_clock(g.mask, on);
        } else {
            Rcc::apb1l_clock(g.mask, on);
        }
    }
    static bool bus_clock() {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            return Rcc::apb2_clock(g.mask);
        } else if constexpr (g.bus == UsartBus::apb3) {
            return Rcc::apb3_clock(g.mask);
        } else {
            return Rcc::apb1l_clock(g.mask);
        }
    }
    /// The RCC's pulse (RSTR): every register back at its reset value.
    static void reset() {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            Rcc::apb2_reset(g.mask);
        } else if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_reset(g.mask);
        } else {
            Rcc::apb1l_reset(g.mask);
        }
    }
    /// SPIxSEL (11.8.42) by its raw code. A setup verb.
    static void kernel_clock(uint8_t code) { (void)Rcc::kernel_clock(3, spi_clock_select_pos(n), 3, code); }
    static uint8_t kernel_clock() {
        return static_cast<uint8_t>(Rcc::kernel_clock(3, spi_clock_select_pos(n), 3));
    }
    /// per_ck's selection, RCC_CCIPR5.CKPERSEL (11.8.44; the header spells
    /// it CKERPSEL): 0 the HSI (the reset value), 1 the CSI, 2 the HSE.
    static uint8_t per_ck() { return static_cast<uint8_t>(Rcc::kernel_clock(5, 30, 2)); }

    // ---- the enable ---------------------------------------------------------------
    static bool enabled() { return (regs().CR1 & SPI_CR1_SPE) != 0u; }
    /// SPE set over CR1's configuring bits. Refused (false) while MODF stands
    /// (58.11.6): the silicon would not take it.
    static bool enable() {
        if ((regs().SR & SPI_SR_MODF) != 0u) {
            return false;
        }
        regs().CR1 = regs().CR1 | SPI_CR1_SPE;
        return true;
    }
    /// SPE cleared AT ONCE: both FIFOs flushed, the state machine and the CRC
    /// reset, a frame on the wire cut where it stands (58.4.12's caution).
    /// The chapter's disable procedures (58.4.13) wait for EOT or TXC and
    /// read the receive FIFO first; `finish()` is that procedure.
    static void disable() { regs().CR1 = regs().CR1 & ~SPI_CR1_SPE; }
    /// 58.4.13's procedure for a master that is not receive-only: wait for
    /// TXC (EOT and TXC are one flag when TSIZE > 0), at most `spins` reads,
    /// then empty the receive FIFO and clear SPE. False when the wait ran out
    /// (the block is disabled either way).
    static bool finish(uint32_t spins) {
        bool ok = false;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().SR & SPI_SR_TXC) != 0u) {
                ok = true;
                break;
            }
        }
        // The receive FIFO read at the frame's access width (58.4.9): a
        // narrower read of a wider frame would take it in pieces.
        const uint8_t w = spi_access_bytes(static_cast<uint8_t>(((regs().CFG1 & SPI_CFG1_DSIZE_Msk) >> SPI_CFG1_DSIZE_Pos) + 1u));
        for (uint8_t k = 0; k < 16u && (regs().SR & (SPI_SR_RXWNE | SPI_SR_RXPLVL)) != 0u; ++k) {
            if (w == 1u) {
                (void)*rxdr8();
            } else if (w == 2u) {
                (void)*rxdr16();
            } else {
                (void)*rxdr32();
            }
        }
        disable();
        return ok;
    }

    // ---- configuration (SPE clear) ----------------------------------------------
    /// Write the whole configuration. False, nothing written, when SPE is set
    /// or the configuration breaks one of the chapter's rules
    /// (spi_config_valid()); configure<c>() refuses the second at compile time.
    static bool configure(const SpiConfig& c) {
        if (enabled() || !spi_config_valid(n, c)) {
            return false;
        }
        SPI_TypeDef& r = regs();
        r.CR1 = spi_cr1(c);
        r.CFG1 = spi_cfg1(c);
        r.CFG2 = spi_cfg2(c);
        r.CRCPOLY = c.crc_polynomial;
        r.UDRDR = c.underrun_pattern;
        return true;
    }
    template <SpiConfig c>
    static bool configure() {
        static_assert(spi_config_valid(n, c),
                      "brio Spi: this configuration breaks a rule of RM0481 ch. 58 for this instance "
                      "(a frame or CRC the class has not got, AFCNTR or SSOE on a client, RDY below "
                      "8-bit frames, a packet past half the FIFO: spi_config_valid())");
        return configure(c);
    }
    /// TSIZE, the frames of the next transfer (0: endless). False, nothing
    /// written, while SPE is set, and for 0xFFFF frames with the CRC on
    /// (58.5.3, 58.11.2: TSIZE "cannot be set to 0xFFFF" then).
    static bool size(uint16_t frames) {
        if (enabled() || (frames == 0xFFFFu && (regs().CFG1 & SPI_CFG1_CRCEN) != 0u)) {
            return false;
        }
        regs().CR2 = frames;
        return true;
    }
    static uint16_t size() { return static_cast<uint16_t>(regs().CR2 & SPI_CR2_TSIZE); }
    /// IOLOCK: CFG2 frozen until the next reset or MODF (58.11.1). SPE clear.
    static bool lock() {
        if (enabled()) {
            return false;
        }
        regs().CR1 = regs().CR1 | SPI_CR1_IOLOCK;
        return true;
    }
    /// The software select's level (SSI), the one CR1 bit meant to move under
    /// a running block (58.4.7).
    static void software_select_level(bool high) {
        regs().CR1 = high ? (regs().CR1 | SPI_CR1_SSI) : (regs().CR1 & ~SPI_CR1_SSI);
    }

    // ---- the transfer -------------------------------------------------------------
    /// CSTART: a master starts (58.11.1). A client ignores it.
    static void start() { regs().CR1 = regs().CR1 | SPI_CR1_CSTART; }
    static bool started() { return (regs().CR1 & SPI_CR1_CSTART) != 0u; }
    /// CSUSP: the master stops at the end of the frame on the wire and raises
    /// SUSP (58.11.1); the block must then be disabled and enabled again.
    static void suspend() { regs().CR1 = regs().CR1 | SPI_CR1_CSUSP; }

    static uint32_t status() { return regs().SR; }
    static void clear(uint32_t flags) { regs().IFCR = flags & SpiFlag::clearable; }
    /// CTSIZE: frames still to go in the current TSIZE run (58.11.6).
    static uint16_t remaining() { return static_cast<uint16_t>(regs().SR >> SPI_SR_CTSIZE_Pos); }
    /// Frames standing in the receive FIFO for frames of up to 16 bits:
    /// RXPLVL, or four and more with RXWNE (58.11.6).
    static uint8_t rx_frames_hint() {
        const uint32_t sr = regs().SR;
        return (sr & SPI_SR_RXWNE) != 0u ? uint8_t{4}
                                         : static_cast<uint8_t>((sr & SPI_SR_RXPLVL) >> SPI_SR_RXPLVL_Pos);
    }

    // ---- the data registers (58.11.8, 58.11.9): one access per frame width --------
    static volatile uint8_t* txdr8() { return reinterpret_cast<volatile uint8_t*>(&regs().TXDR); }
    static volatile uint16_t* txdr16() { return reinterpret_cast<volatile uint16_t*>(&regs().TXDR); }
    static volatile uint32_t* txdr32() { return &regs().TXDR; }
    static volatile uint8_t* rxdr8() { return reinterpret_cast<volatile uint8_t*>(&regs().RXDR); }
    static volatile uint16_t* rxdr16() { return reinterpret_cast<volatile uint16_t*>(&regs().RXDR); }
    static volatile uint32_t* rxdr32() { return &regs().RXDR; }

    // ---- the CRC (58.5.3) ----------------------------------------------------------
    static uint32_t tx_crc() { return regs().TXCRC; }
    static uint32_t rx_crc() { return regs().RXCRC; }

    // ---- interrupts ------------------------------------------------------------------
    static void interrupts(uint32_t mask, bool on) {
        regs().IER = on ? (regs().IER | (mask & SpiInterrupt::all)) : (regs().IER & ~(mask & SpiInterrupt::all));
    }
    static uint32_t interrupts() { return regs().IER; }
    /// The ISR body's question: the flags raised AND enabled.
    [[gnu::always_inline]] static uint32_t pending() { return regs().SR & regs().IER; }
};

// =============================================================================
// The host task
// =============================================================================

/// Both engines or neither, never one channel twice.
template <typename Tx, typename Rx>
constexpr bool spi_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

/// A transfer error on the engines as a BusDone status: the first code
/// util/bus_master.hpp leaves to engines, as on every family with engines.
inline constexpr uint8_t spi_dma_fault = bus_engine_status;

/**
 * SpiHost<n, pins, TxEngine, RxEngine, kernel>
 *
 * The transfer engine util/spi_bus.hpp drives. It owns the wire: the
 * select and the D/C line a Request names, the polled loop and the two
 * optional GPDMA engines.
 *
 * THE REQUEST, the shape every family's host carries (docs/design/
 * spi-bus.md): a command phase of `cmd_len` frames with D/C low, then a
 * data phase of `len` frames with D/C high, full duplex (tx null sends
 * all-ones, rx null discards), in ONE select window; the select a GPIO,
 * active low; `bits` 4..32 on SPI1..3 and 4..16 on SPI4..6, a frame
 * occupying one byte of a buffer up to 8 bits, two (low byte first) up to
 * 16, four above; `len` and `cmd_len` count frames.
 *
 * ONE PHASE, the sequence: SPE cleared (the FIFOs flushed, the state
 * machine reset, AFCNTR holding SCK at the polarity), CFG1 and CFG2 only
 * when the request's mode, rate or frame size changed, TSIZE = the
 * phase's frames, SPE set, the flags cleared, the first frames written
 * into the FIFO, the select (first phase) and its setup time, CSTART. The
 * loop then writes one frame for every frame it reads, so as many frames
 * are in flight as the receive FIFO holds; a phase with nothing to read
 * (every command, a display's pixels) writes on TXP and reads nothing,
 * the echoes flushed by the next disable. The phase ends on EOT; in the
 * CPHA = 0 modes the loop then waits for the SCK pad to read its idle
 * level, the last edge half a bit after EOT.
 *
 * THE SELECT'S SETUP TIME (Request::cs_setup_us) is delay_us(clock, us)
 * for the clock init() was given: init() binds that wait (cortexm/delay.hpp's
 * DelayBound) and the phase calls it through the one pointer, so it reads
 * the clock's record when it runs - the watched form under the dynamic
 * clock, which starts again when a crystal's failure moves the rate under
 * it - and nothing of it is stored at a commit. A SETUP THE WAIT WOULD
 * REFUSE IS A REQUEST REFUSED: start() asks the bound judgement
 * (delay_admits()) before anything moves, and a setup it would not serve -
 * SysTick not running (no Ticker and no SysTickCounter started yet), the
 * rate not settled (a switch in progress, a Stop's wake before restore())
 * - is answered spi_rejected, neither the select nor the D/C moved: the
 * refusal a program can meet. A WAIT REFUSED AFTER THE SELECT FELL IS A
 * PATH NO CORRECT PROGRAM REACHES TODAY, kept because a wait's answer is read wherever a wait is made (a
 * few instructions, out of line): the wait refuses only at its entry, and
 * a switch that begins after the judgement runs to its end before this
 * context resumes (a handler, or a preempting dispatch, runs to
 * completion: docs/design/kernel.md section 1), so the wait finds the
 * rate settled and its count moved, and starts again - served. Were it
 * reached, it would release the select and the D/C, reset the block (the
 * frames already in its FIFO, the channels already armed, put away) and
 * answer spi_rejected the same way, no edge clocked.
 * The cap below one SysTick period is judged too and is not reachable: a
 * uint8_t of microseconds against a period of a millisecond at this
 * family's rates (HCLK undivided, a megahertz or more: 255 x 2 cycles
 * against 1000).
 *
 * THE POLLED BOUNDS ARE COUNTED IN CORE CYCLES (a frame's wire time, the
 * idle pad's half bit, the RDY wait), at the faster of the core rate the
 * last commit recorded and the rate a crystal's failure drops the core to
 * (cortexm/delay.hpp's delay_fall_per_us(): the pack's HSI rate, 11.4.10's
 * fall, under a dynamic clock; none under a static one, whose failure is a
 * panic). On a kernel the fall does not stop (the HSI, the CSI) SCK keeps
 * its rate while the core runs faster than a rate under the HSI's recorded,
 * so a bound counted at the recorded rate alone would run out before the
 * wire and answer a sound transfer spi_stalled; at the larger of the two it
 * cannot. The price is a longer bound at a rate under the HSI's.
 *
 * THE ENGINES (SpiEngine::dma): the receive channel on RXDR at `high`,
 * the transmit channel on TXDR at `low_weight_high` armed for its errors
 * alone; one interrupt a request, the receive block's completion, after
 * which the vector waits for the idle pad in the CPHA = 0 modes as the
 * loop does. A command before the data runs in the loop inside start().
 * Each engine's element type is the widest frame access it carries; a
 * frame moves at its own access (a byte up to 8 bits, a half-word up to
 * 16, a word above). They refuse, before anything moves, a frame whose
 * access is wider than their element, a buffer not aligned on the frame's
 * access, and a block longer than BNDT's 65535 bytes (16.8.12: 32768
 * frames of 9..16 bits, 16384 of 17..32). TXDMAEN and RXDMAEN are set once
 * at init(), with the channels idle: that departs from 58.4.14's order
 * (RXDMAEN, the channels, TXDMAEN, SPE), whose point is that no request
 * reaches a channel not yet armed - with SPE clear the block raises none,
 * and every block here is launched with SPE clear (letters k, q, j and v
 * of the suite run it).
 *
 * A STARVED RECEIVE CHANNEL. On the engines nothing bounds the frames in
 * flight: the transmit channel keeps the clock running whether or not the
 * receive channel empties the FIFO, and a FIFO left full overruns (58.5.2:
 * "the newly received value is discarded"). Measured, the receive block
 * still completes after such a loss, with frames that are not the wire's
 * (letter o: the receive channel suspended for 100 us at the bypass rate).
 * So the completion reads OVR and answers spi_overrun when it rose, at
 * every frame width; the cost is one load of SR in the vector. MASRX,
 * which would stop the clock on a full receive FIFO instead, is declined:
 * measured on the same stage, the master suspended (SUSP) and stayed
 * suspended when the channel read the FIFO again, so every starved
 * request never ended - 58.11.1's "after software clearing of the SUSP
 * bit" is what the silicon does, and a request on the engines takes no
 * interrupt before its completion in which SUSP could be cleared.
 *
 * RDY (pins.rdy named): the host reads the pad (RDIOM) and suspends
 * mid-transfer while the client is not ready (58.4.8), so a polled
 * request's bound adds Config::ready_wait_min_us; a request of frames
 * under 8 bits is refused there (58.11.4). On the engines the host has no
 * bound of its own: a client that never says ready holds the request
 * until the arbiter's timeout, and for ever on a bus without one.
 *
 * AFTER A STALL, A TRANSFER ERROR OR AN OVERRUN the next request starts
 * on a clean block, as on every family: a stall resets the block inside
 * start(), the select released first; a transfer error or an overrun marks
 * a reset the next start() or prime() pays.
 */
template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          SpiKernel kernel = SpiKernel::hsi>
class SpiHost {
    using S = Spi<n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots name a DmaTxEngine / DmaRxEngine of stm32h5/dma.hpp, or NoDmaEngine");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio SpiHost: name both DMA engines or neither - the data phase is full duplex and "
                  "its completion is the receive block's");
    static_assert(spi_engines_distinct<TxEngine, RxEngine>(),
                  "brio SpiHost: the two engines must ride two different GPDMA channels");
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::rx>>());
    static_assert(spi_pins_valid(n, pins),
                  "brio SpiHost: these pads are not a link of this SPI - SCK named, each pad bonded "
                  "by the package and carrying its signal at that AF in the data sheet's tables (DS14258 15 and 16, DS14540 14 and 15), "
                  "no pad named twice");
    static_assert(spi_pin_named(pins.mosi) && spi_pin_named(pins.miso),
                  "brio SpiHost: a host needs MOSI and MISO - every phase is full duplex");
    static_assert(!spi_pin_named(pins.rdy) || spi_has_bonded_rdy(n),
                  "brio SpiHost: this instance has no RDY pad on the build's package");
    static_assert(spi_kernel_code(n, kernel) != 0xFFu,
                  "brio SpiHost: this kernel clock is not one of this instance's - SPI1..3 take the HSI "
                  "(per_ck at its reset selection), PLL1's Q and PLL2's and PLL3's P outputs; SPI4..6 the HSI, "
                  "the CSI, the HSE, the bus clock and PLL2's and PLL3's Q outputs (RM0481 11.8.42; no PLL3 "
                  "on the H543/H553)");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<pins.miso.port, pins.miso.pin>;
    using RdyPin = Pin<spi_pin_named(pins.rdy) ? pins.rdy.port : pins.sck.port,
                       spi_pin_named(pins.rdy) ? pins.rdy.pin : pins.sck.pin>;

public:
    SpiHost() = delete;

    using Resource = S;
    static constexpr SpiPins pin_pads = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// Whether this host can run a request on the engines (has_engines under
    /// the contract's name, docs/design/spi-bus.md).
    static constexpr bool has_dma = has_engines;
    /// Whether the host reads a RDY pad (58.4.8).
    static constexpr bool has_ready = spi_pin_named(pins.rdy);

    struct Request {
        PinRef cs;   ///< asserted low around the transaction; null: the caller frames it
        PinRef dc;   ///< D/C, low for the command phase; null: no such pin
        Borrowed<const uint8_t, Lease::reply> cmd;   ///< phase 1, lent until the reply
        Borrowed<const uint8_t, Lease::reply> tx;    ///< phase 2 out, null = all-ones
        Borrowed<uint8_t, Lease::reply> rx;          ///< phase 2 in, null = discarded
        ReplyTo<SpiDone> reply;
        uint16_t len = 0;       ///< phase 2, in frames
        uint8_t cmd_len = 0;    ///< phase 1, in frames
        uint8_t cs_setup_us = 0;   ///< microseconds from the select to the first clock
        SpiClock clock = SpiClock::div16;
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        /// polled (the default): the loop inside start(); dma: the engines,
        /// refused (spi_rejected) on a host with none or where they cannot
        /// carry the request.
        SpiEngine engine = SpiEngine::polled;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 40u, "the Request is forty bytes with no padding");

    /// What the bus is beyond its clock: the SCK ceiling, MIDI (the idle SCK
    /// periods between frames, the hardware's other way of giving a client
    /// time), and for a host with RDY its wait for a not-ready client and
    /// the pad's polarity.
    struct Config {
        /// 0: no ceiling of the program's; the pad's own (DS14258 table 115,
        /// spi_sck_pad_ceiling_hz()) always stands.
        uint32_t max_sck_hz = 0;
        uint8_t frame_gap = 0;        ///< MIDI, 0..15
        /// The LEAST a polled request waits for a not-ready client beyond
        /// its wire time before it ends spi_stalled. The bound is a count
        /// of polls, this figure times the core's rate in MHz, and a poll
        /// is a read of SR that takes more than one cycle (some 17 at
        /// 250 MHz, measured by the suite's letter l), so a client that
        /// never says ready holds the request about that many times
        /// longer - plus any interrupt that lands in it. The count is at
        /// most 0x7FFF'FFFF (init() refuses more).
        uint32_t ready_wait_min_us = 10'000;
        bool ready_active_low = false;   ///< RDIOP: the pad's ready level is low
    };

    /// Bring the instance up as a host: gate, reset, kernel clock, the
    /// configuration, the engines' binding (each channel's NVIC line
    /// enabled), then the pads. False when the ceiling cannot be made, a
    /// gap is past 15, the RDY wait is past 0x7FFF'FFFF cycles, or, on the HSI
    /// kernel, SPI1..3's per_ck is not on the HSI. Main context, after the
    /// clock task.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(clock_follows<Clock, SpiHost>(),
                      "this SpiHost is fed by a DynamicClock that does not list it among its Users");
        wait_ = &delay_bound<Clock>;   // the select's setup, on this clock's own record
        fall_hz_ = delay_fall_per_us<Clock>() * 1'000'000u;   // the polled bounds' floor through a fall
        static_assert(spi_kernel_runs<Clock>(kernel),
                      "brio SpiHost: the clock task does not run this kernel clock - the CSI or the HSE while "
                      "nothing in the Clock type uses it, or a PLL output the Clock type does not ask for "
                      "(name its rate in the Clock's PllOutputs, stm32h5/clock.hpp)");
        static_assert(clock_every_rate<Clock>([]<typename R>() {
                          return spi_kernel_hz<R>(n, kernel) <= spi_kernel_ceiling_hz(R::regime.scale);
                      }),
                      "brio SpiHost: the kernel clock is above DS14258 table 21's ceiling at this voltage "
                      "scale (125 MHz at VOS0, 50 MHz at VOS3) - under a DynamicClock, at the scale of "
                      "some rate of the pack");
        if (cfg.frame_gap > 15u) {
            return false;
        }
        kernel_hz_ = spi_kernel_hz<Clock>(n, kernel);
        gap_ = cfg.frame_gap;
        uint32_t ceiling = spi_sck_pad_ceiling_hz(pins.sck);
        if (cfg.max_sck_hz != 0u && cfg.max_sck_hz < ceiling) {
            ceiling = cfg.max_sck_hz;
        }
        ceiling_hz_ = ceiling;
        retune(clock_hz(clock));
        if (!ceiling_) {
            return false;
        }
        ready_extra_ = 0;
        if constexpr (has_ready) {
            if constexpr (Clock::is_static) {
                const uint64_t polls = static_cast<uint64_t>(cfg.ready_wait_min_us) * (core_hz_ / 1'000'000u);
                if (polls > 0x7FFF'FFFFu) {
                    return false;
                }
                ready_extra_ = static_cast<uint32_t>(polls);
            } else {
                // The wait is a time: kept in microseconds, its poll count
                // re-derived by every commit(), refused here at the pack's
                // fastest rate, where it is the largest.
                const uint64_t top = static_cast<uint64_t>(cfg.ready_wait_min_us) *
                                     (clock_fastest_hz<Clock>() / 1'000'000u);
                if (top > 0x7FFF'FFFFu) {
                    return false;
                }
                ready_us_ = cfg.ready_wait_min_us;
                ready_extra_ = ready_polls(core_hz_);
            }
        }

        S::bus_clock(true);
        S::reset();
        S::kernel_clock(spi_kernel_code(n, kernel));
        if constexpr (n <= 3u && kernel == SpiKernel::hsi) {
            if (S::per_ck() != 0u) {
                return false;   // per_ck moved off the HSI by another driver
            }
        }
        SpiConfig base{};
        base.role = SpiRole::host;
        base.nss = SpiNss::software;
        base.keep_outputs = true;
        base.frame_gap = cfg.frame_gap;
        base.ready = has_ready;
        base.ready_active_low = cfg.ready_active_low;
        base.dma_transmit = has_engines;
        base.dma_receive = has_engines;
        base.clock = *ceiling_;
        cr1_ = spi_cr1(base);
        base1_ = spi_cfg1(base) & ~(SPI_CFG1_DSIZE_Msk | SPI_CFG1_MBR_Msk | SPI_CFG1_BPASS);
        base2_ = spi_cfg2(base) & ~(SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_LSBFRST);
        lsb_ = false;
        status_ = spi_ok;
        dma_active_ = false;
        reset_owed_ = false;
        // The configuration first, so the pads come up driven at mode 0's idle
        // level (AFCNTR), never floating onto a bus a client watches.
        write_setting(setting_key(SpiMode::mode0, *ceiling_, SpiDataSize::bits8));
        if constexpr (has_engines) {
            arm_engines();
        }
        SckPin::function(pins.sck.function, {.speed = pins.speed});
        MosiPin::function(pins.mosi.function, {.speed = pins.speed});
        MisoPin::function(pins.miso.function);
        if constexpr (has_ready) {
            // A pad nobody drives reads NOT ready: a host never runs on a
            // floating RDY by accident.
            RdyPin::function(pins.rdy.function,
                             {.pull = cfg.ready_active_low ? PinPull::up : PinPull::down});
        }
        return true;
    }
    /// The shared surface: a ceiling alone.
    template <typename Clock>
    static bool init(Clock clock, uint32_t max_sck_hz = 0) {
        return init(clock, Config{.max_sck_hz = max_sck_hz});
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock
    /// lists. A Request's `clock` is a DIVISION of the kernel clock; what
    /// follows the core's rate is the polled bounds (counted in core
    /// cycles) and the RDY wait's poll count - and,
    /// on the bus-clock kernel (SpiKernel::pclk) alone, the kernel rate and
    /// with it the ceiling's division. On any other kernel SCK does not
    /// move: the HSI, the CSI, the HSE and PLL2 or PLL3 run through every
    /// switch (stm32h5/clock.hpp, the pack's rules).
    ///
    /// serves() is true for every rate: the ceiling is a run-time figure of
    /// init(), so whether a rate can honour it is prepare()'s question.
    /// prepare(hz) answers, in this order: `busy` while a transfer of this
    /// host is in flight on its engines; `ready` for a host that does not
    /// hold the block (holds_block(): never initialized, released, or the
    /// instance in a client's hands); `cannot` on the bus-clock kernel when
    /// not even the slowest division (kernel / 256) stays under the
    /// ceiling at `hz` - the one solver init() refuses on, spi_rate_for();
    /// `ready` otherwise. A `busy` lasts while a request is on the engines:
    /// one that never ends makes the round fail at its deadline. It never
    /// waits and writes nothing, so a commit() that follows a ready
    /// prepare() finds the bus idle. Main context.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t hz) {
        if (dma_active_) {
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
            cut = dma_active_;
            if (cut) {
                dma_active_ = false;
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
    /// The clock has reached `hz`: the figures above re-derived for it,
    /// no register written (the next request's apply writes the division),
    /// so a host brought up once has them told the truth whether it holds
    /// the block or not; a host never brought up has none and is skipped.
    /// THE BUS MUST BE IDLE (prepare()'s ready). Never waits, masks
    /// nothing. Two callers reach it with no prepare() before - the forced
    /// commit through fail_over(), and the landing on the HSI after a
    /// switch that failed (stm32h5/clock.hpp) - so a rate at which no
    /// division honours the ceiling can arrive here: the clamp then holds
    /// the SLOWEST division, kernel / 256, the closest to the ceiling this
    /// rate has - never the old division, too fast once the clock has
    /// risen, and never no ceiling at all. Main context.
    static void commit(uint32_t hz) {
        if (core_hz_ == 0u) {
            return;
        }
        retune(hz);
        if (!ceiling_) {
            ceiling_ = SpiClock::div256;
        }
        if constexpr (has_ready) {
            ready_extra_ = ready_polls(hz);
        }
    }

    /// The fastest code at or below `hz` from this host's kernel clock.
    static std::optional<SpiClock> clock_for(uint32_t hz) { return spi_rate_for(kernel_hz_, hz); }
    /// What a request at code `c` runs at, the ceiling applied: a request
    /// naming a code faster than the ceiling runs at the ceiling, no error.
    static uint32_t sck_hz(SpiClock c) { return spi_sck_hz(kernel_hz_, clamp(c)); }
    static uint32_t max_sck_hz() { return ceiling_hz_; }
    static std::optional<SpiClock> ceiling_clock() { return ceiling_; }
    /// The kernel clock the rates divide.
    static uint32_t reference_hz() { return kernel_hz_; }
    /// The core rate the polled bounds and the select's delays count in:
    /// init()'s, then each commit()'s under a DynamicClock. 0 before init().
    static uint32_t core_hz() { return core_hz_; }

    /// Put the block at this mode, rate and frame size now, moving no data -
    /// for a caller that frames the select itself (a null `cs`): prime FIRST,
    /// then lower the select, so SCK already sits at the new polarity. A
    /// reset a transfer error left owed is paid here too. Idle bus: never
    /// while a request is on the engines (nothing checks it).
    static void prime(SpiMode m, SpiClock c, SpiDataSize bits = SpiDataSize::bits8) {
        pay_owed_reset();
        S::regs().CR1 = cr1_;
        apply(setting_key(m, clamp(c), bits));
    }

    /// The bus's bit order (CFG2.LSBFRST): a property of the wire, not a
    /// request field. The bus must be idle.
    static void bit_order(bool lsb_first) {
        lsb_ = lsb_first;
        applied_key_ = invalid_key;
    }
    static bool lsb_first() { return lsb_; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a transaction (the arbiter's call, main context). True when it
    /// ended inside the call - polled, empty, refused (spi_rejected, nothing
    /// on the wire, neither the select nor the D/C moved), stalled
    /// (spi_stalled, the select released, the block reset); false when the
    /// engines have it and dma_isr() will end it. status() is the answer.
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
                status_ = spi_rejected;
                return true;
            }
        }
        if constexpr (n > 3u) {
            if (static_cast<uint8_t>(r.bits) > static_cast<uint8_t>(SpiDataSize::bits16)) {
                status_ = spi_rejected;   // table 645: SPI4..6 stop at 16 bits
                return true;
            }
        }
        if constexpr (has_ready) {
            if (static_cast<uint8_t>(r.bits) < static_cast<uint8_t>(SpiDataSize::bits8)) {
                status_ = spi_rejected;   // 58.11.4: RDY is not reliable below 8 bits
                return true;
            }
        }
        status_ = spi_ok;
        if (r.cmd_len == 0u && r.len == 0u) {
            return true;
        }
        // A setup the bound wait would refuse refuses the request, before
        // anything moves (the class comment's paragraph on the select).
        if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, false)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        if constexpr (has_dma) {
            if (r.engine == SpiEngine::dma) {
                return start_engines(r);
            }
        }
        const bool ok = polled_transaction(r);
        r.cs.set();   // the select after the last edge, and before any reset
        r.dc.set();
        if (!ok) {
            stalled();
        }
        return true;
    }

    /// The two channels' interrupt body - bound to each channel's vector, and
    /// nowhere else. True when the request just ended: the edge the program's
    /// glue posts TransferDone{status()} on. In the CPHA = 0 modes it first
    /// waits, inside the interrupt, for the SCK pad's idle level: up to half
    /// an SCK period and 16 pad reads (4 us at /256 from the HSI's 32 MHz).
    /// A transfer error on either channel ends the request spi_dma_fault,
    /// and a receive FIFO that overran during the request (OVR, read once
    /// here) spi_overrun - each with the select and the D/C raised and the
    /// block's reset owed to the next start().
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            if ((tx & TxEngine::flag_error) != 0u && dma_active_) {
                (void)TxEngine::abandon();
                finish_dma(spi_dma_fault);
                return true;
            }
            const uint8_t rx = RxEngine::service();
            if (rx != 0u && dma_active_) {
                if ((rx & RxEngine::flag_error) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((rx & RxEngine::flag_complete) != 0u) {
                    // One load of SR: a FIFO that overran lost frames, and
                    // the receive block still completes after them (letter
                    // o of the suite), so a count run out is not the wire.
                    const bool overran = (S::regs().SR & SPI_SR_OVR) != 0u;
                    finish_dma(overran ? spi_overrun : wire_ended_isr() ? spi_ok : spi_stalled);
                    return true;
                }
            }
        }
        return false;
    }

    static uint8_t status() { return status_; }

    /// Put the engine back where start() is legal: the select and the D/C of
    /// a request on the engines raised, the engines put away and bound again,
    /// the block reset and configured. The arbiter's verb after a timeout.
    /// False when the configuration does not read back after the reset
    /// (CFG2.MASTER clear: the gate closed or the instance held in reset).
    static bool recover() {
        // The request on the engines dropped before its channels stop: a
        // completion that raced the stop then finds none and ends nothing.
        dma_active_ = false;
        tenure_cs_.set();
        tenure_dc_.set();
        if constexpr (has_engines) {
            (void)TxEngine::abandon();
            (void)RxEngine::abandon();
            arm_engines();
        }
        reset_owed_ = false;
        return reset_block();
    }

    /// Give the instance back: the engines stopped, SPE cleared, the gate
    /// closed, the pads to analog, no reset (the next init() starts from the
    /// RCC's pulse: docs/design/dma.md, the release contract). Idle bus; a
    /// request still on the engines is dropped before the channels stop -
    /// no completion is reported for it, and its select and D/C go high.
    static void release() {
        if constexpr (has_engines) {
            if (dma_active_) {
                // Dropped first: a completion that raced the stop finds no
                // request on the engines and ends nothing.
                dma_active_ = false;
                tenure_cs_.set();
                tenure_dc_.set();
            }
            TxEngine::stop();
            RxEngine::stop();
        }
        reset_owed_ = false;
        S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        MisoPin::release();
        if constexpr (has_ready) {
            RdyPin::release();
        }
    }

private:
    /// init()'s and commit()'s common part: the core and (on the bus-clock
    /// kernel) the kernel rate and the ceiling's division; the bounds follow
    /// at the next apply.
    static void retune(uint32_t hz) {
        core_hz_ = hz;
        if constexpr (kernel == SpiKernel::pclk) {
            kernel_hz_ = hz;
        }
        ceiling_ = spi_rate_for(kernel_hz_, ceiling_hz_);
        applied_key_ = invalid_key;   // the bounds follow at the next apply
    }

    /// The core rate the polled bounds count at: the rate the last commit
    /// recorded, or the rate a crystal's failure drops the core to where that
    /// is faster (the class comment's paragraph on the polled bounds).
    static uint32_t bound_hz(uint32_t hz) { return hz > fall_hz_ ? hz : fall_hz_; }

    /// Whether this host holds the instance now: brought up (a core rate
    /// recorded), its bus clock gated on, and CFG2.MASTER set - what a
    /// release() (gate closed) and a client brought up on the same
    /// instance (MASTER clear) both take away.
    static bool holds_block() {
        return core_hz_ != 0u && S::bus_clock() && (S::regs().CFG2 & SPI_CFG2_MASTER) != 0u;
    }

    /// Whether some division honours the ceiling at core rate `hz`: on the
    /// bus-clock kernel spi_rate_for(), the solver init() refuses on; on any
    /// other kernel always, the kernel not moving with the rate.
    static bool ceiling_made_at(uint32_t hz) {
        if constexpr (kernel == SpiKernel::pclk) {
            return spi_rate_for(hz, ceiling_hz_).has_value();
        } else {
            (void)hz;
            return true;
        }
    }

    /// The RDY wait's extra polls at core rate `hz`, from the microseconds
    /// init() kept (a DynamicClock only; init() refused a wait whose count
    /// passes 0x7FFF'FFFF at the pack's fastest rate).
    static uint32_t ready_polls(uint32_t hz) {
        return static_cast<uint32_t>(static_cast<uint64_t>(ready_us_) * (bound_hz(hz) / 1'000'000u));
    }
    static inline uint32_t ready_us_ = 0;

    static_assert([] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) <= 4u && sizeof(typename RxEngine::element) <= 4u;
        } else {
            return true;
        }
    }(), "brio SpiHost: the engines carry uint8_t, uint16_t or uint32_t - the frame's access");

    // ---- the data registers, one access per frame -----------------------------

    template <unsigned W>
    [[gnu::always_inline]] static void put(uint32_t v) {
        if constexpr (W == 1u) {
            *S::txdr8() = static_cast<uint8_t>(v);
        } else if constexpr (W == 2u) {
            *S::txdr16() = static_cast<uint16_t>(v);
        } else {
            *S::txdr32() = v;
        }
    }
    template <unsigned W>
    [[gnu::always_inline]] static uint32_t get() {
        if constexpr (W == 1u) {
            return *S::rxdr8();
        } else if constexpr (W == 2u) {
            return *S::rxdr16();
        } else {
            return *S::rxdr32();
        }
    }
    /// A frame out of the caller's buffer, low byte first, byte loads (the
    /// buffer owes no alignment on the loop's path).
    template <unsigned W>
    [[gnu::always_inline]] static uint32_t load(const uint8_t* p) {
        if constexpr (W == 1u) {
            return p[0];
        } else if constexpr (W == 2u) {
            return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8);
        } else {
            return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                   (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
        }
    }
    template <unsigned W>
    [[gnu::always_inline]] static void store(uint8_t* p, uint32_t v) {
        p[0] = static_cast<uint8_t>(v);
        if constexpr (W >= 2u) {
            p[1] = static_cast<uint8_t>(v >> 8);
        }
        if constexpr (W == 4u) {
            p[2] = static_cast<uint8_t>(v >> 16);
            p[3] = static_cast<uint8_t>(v >> 24);
        }
    }

    // ---- one phase ------------------------------------------------------------

    /// SPE cleared, TSIZE, SPE set, the flags cleared: the FIFOs empty and
    /// the count armed (the class comment). The setting is the request's
    /// already (apply(), before the bound is derived from it).
    [[gnu::always_inline]] static void open_phase(uint16_t frames) {
        SPI_TypeDef& reg = S::regs();
        reg.CR1 = cr1_;
        reg.CR2 = frames;
        reg.CR1 = cr1_ | SPI_CR1_SPE;
        reg.IFCR = SpiFlag::clearable;
    }

    /// The first frames into the empty FIFO, before CSTART: as many as the
    /// receive FIFO holds (the transmit FIFO holds as many), so the clock
    /// finds its next frame and nothing it brings back can overflow.
    template <unsigned W, bool has_tx>
    [[gnu::always_inline]] static uint16_t prefill(const uint8_t*& tx, uint16_t count) {
        const uint16_t first = count < cap_ ? count : cap_;
        for (uint16_t i = 0; i < first; ++i) {
            if constexpr (has_tx) {
                put<W>(load<W>(tx));
                tx += W;
            } else {
                put<W>(0xFFFF'FFFFu);
            }
        }
        return first;
    }

    /// A phase that reads: one frame read on RXP, one written behind it while
    /// frames are left, so `cap_` stay in flight; EOT means every frame of the
    /// run is in, and the rest stand in the receive FIFO. False when the bound
    /// ran out.
    template <unsigned W, bool has_tx, bool has_rx>
    [[gnu::always_inline]] static bool drain(const uint8_t* tx, uint8_t* rx, uint32_t count, uint32_t sent,
                                             uint32_t& budget) {
        SPI_TypeDef& reg = S::regs();
        uint32_t recv = 0;   // the counters full words: no zero-extension a frame
        uint32_t left = budget;
        while (recv < count) {
            const uint32_t sr = reg.SR;
            if ((sr & SPI_SR_RXP) != 0u) {
                const uint32_t v = get<W>();
                if constexpr (has_rx) {
                    store<W>(rx, v);
                    rx += W;
                } else {
                    (void)v;
                }
                ++recv;
                if (sent < count) {
                    if constexpr (has_tx) {
                        put<W>(load<W>(tx));
                        tx += W;
                    } else {
                        put<W>(0xFFFF'FFFFu);
                    }
                    ++sent;
                }
            } else if ((sr & SPI_SR_EOT) != 0u) {
                while (recv < count) {
                    const uint32_t v = get<W>();
                    if constexpr (has_rx) {
                        store<W>(rx, v);
                        rx += W;
                    } else {
                        (void)v;
                    }
                    ++recv;
                }
                budget = left;
                return true;
            } else if (--left == 0u) {
                budget = 0;
                return false;
            }
        }
        budget = left;
        return await_eot(budget);
    }

    /// A phase that reads nothing: frames written on TXP, then EOT.
    template <unsigned W, bool has_tx>
    [[gnu::always_inline]] static bool pour(const uint8_t* tx, uint32_t count, uint32_t sent, uint32_t& budget) {
        SPI_TypeDef& reg = S::regs();
        uint32_t left = budget;
        while (sent < count) {
            if ((reg.SR & SPI_SR_TXP) != 0u) {
                if constexpr (has_tx) {
                    put<W>(load<W>(tx));
                    tx += W;
                } else {
                    put<W>(0xFFFF'FFFFu);
                }
                ++sent;
            } else if (--left == 0u) {
                budget = 0;
                return false;
            }
        }
        budget = left;
        return await_eot(budget);
    }

    [[gnu::always_inline]] static bool await_eot(uint32_t& budget) {
        SPI_TypeDef& reg = S::regs();
        uint32_t left = budget;
        while ((reg.SR & SPI_SR_EOT) == 0u) {
            if (--left == 0u) {
                budget = 0;
                return false;
            }
        }
        budget = left;
        return true;
    }

    /// THE WIRE'S END in the CPHA = 0 modes: EOT is raised when the last bit
    /// is sampled, half an SCK period before the frame's last edge (ES0565
    /// 2.18.2), and no flag marks that edge; the SCK pad's input does (13.3.10:
    /// a pad in its alternate function is sampled into IDR every AHB clock).
    /// In the CPHA = 1 modes EOT already follows the last edge. The wait
    /// spends what is left of the request's polled bound.
    [[gnu::always_inline]] static bool wire_ended(uint32_t& budget) {
        if (!cpha0_) {
            return true;
        }
        const volatile uint32_t& idr = SckPin::port().IDR;
        const uint32_t idle = idle_high_ ? SckPin::mask : 0u;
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

    /// One phase in its shape: open, prefill, the select (first phase only),
    /// CSTART, the loop, the wire's end.
    template <unsigned W>
    [[gnu::always_inline]] static bool run_phase(const Request& r, const uint8_t* tx, uint8_t* rx,
                                                 uint16_t count, bool first, uint32_t& budget) {
        open_phase(count);
        uint32_t sent;
        if (tx != nullptr) {
            sent = prefill<W, true>(tx, count);
        } else {
            sent = prefill<W, false>(tx, count);
        }
        if (first) {
            r.cs.clear();
            if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, true)) [[unlikely]] {
                // Refused after the select fell: no CSTART, so no edge; the
                // caller releases the select and stalled() resets the block,
                // which keeps this answer.
                status_ = spi_rejected;
                return false;
            }
        }
        S::regs().CR1 = cr1_ | SPI_CR1_SPE | SPI_CR1_CSTART;
        bool ok;
        if (rx == nullptr) {
            ok = tx != nullptr ? pour<W, true>(tx, count, sent, budget) : pour<W, false>(tx, count, sent, budget);
        } else {
            ok = tx != nullptr ? drain<W, true, true>(tx, rx, count, sent, budget)
                               : drain<W, false, true>(tx, rx, count, sent, budget);
        }
        return ok && wire_ended(budget);
    }

    template <unsigned W>
    [[gnu::always_inline]] static bool run_polled(const Request& r, uint32_t budget) {
        bool ok = true;
        bool first = true;
        if (r.cmd_len != 0u) {
            r.dc.clear();
            ok = run_phase<W>(r, r.cmd.get(), nullptr, r.cmd_len, true, budget);
            first = false;
        }
        if (ok && r.len != 0u) {
            r.dc.set();
            ok = run_phase<W>(r, r.tx.get(), r.rx.get(), r.len, first, budget);
        }
        return ok;
    }

    /// The polled transaction, out of line (one function a request), its
    /// loops flattened into it. In the flash: the instruction cache serves a
    /// loop at one instruction a cycle (docs/stm32h5/clock.md), so no
    /// placement is offered (docs/stm32h5/spi.md, the offer inventory).
    /// False when the bound ran out. A request whose bound passes 32 bits
    /// is refused here, before the select moves: status_ spi_rejected and
    /// true, so start() only raises a select and a D/C that never fell.
    [[gnu::noinline]] static bool polled_transaction(const Request& r) {
        apply(setting_key(r.mode, clamp(r.clock), r.bits));
        uint32_t budget = 0;
        if (!budget_for(static_cast<uint32_t>(r.cmd_len) + r.len, budget)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        const uint8_t bits = spi_data_bits(r.bits);
        if (bits <= 8u) {
            return run_polled<1>(r, budget);
        }
        if (bits <= 16u) {
            return run_polled<2>(r, budget);
        }
        return run_polled<4>(r, budget);
    }

    // ---- the way back ----------------------------------------------------------

    /// THE ONE RESET SEQUENCE: the RCC's pulse, the setting in force written
    /// back with SPE clear (AFCNTR drives the pads again at once). The caller
    /// has released the select. True when the configuration reads back.
    [[gnu::noinline, gnu::cold]] static bool reset_block() {
        S::reset();
        const uint32_t key = applied_key_;
        applied_key_ = invalid_key;
        write_setting(key == invalid_key ? setting_key(SpiMode::mode0, *ceiling_, SpiDataSize::bits8) : key);
        return (S::regs().CFG2 & SPI_CFG2_MASTER) != 0u;
    }

    /// A polled loop that ran out (spi_stalled), or a select's setup the bound
    /// wait refused once the select had fallen (run_phase() has answered it
    /// spi_rejected, kept here): the block reset either way, its FIFO's
    /// prefilled frames with it. The caller has released the select.
    [[gnu::noinline, gnu::cold]] static void stalled() {
        if (status_ == spi_ok) {
            status_ = spi_stalled;
        }
        (void)reset_block();
    }

    [[gnu::always_inline]] static void pay_owed_reset() {
        if constexpr (has_engines) {
            if (reset_owed_) [[unlikely]] {
                reset_owed_ = false;
                (void)reset_block();
            }
        }
    }

    // ---- the engines ------------------------------------------------------------

    /// The receive channel at `high`: a receive FIFO the channel does not empty
    /// overruns (58.5.2). The transmit channel at `low_weight_high`, its errors
    /// alone: a starved transmit FIFO only pauses the clock between frames
    /// (58.4.12, the master's automatic suspension), and its completion proves
    /// nothing the receive block's does not.
    static void arm_engines() {
        TxEngine::arm(S::tx_address(), S::dma_tx_request(), DmaPriority::low_weight_high, DmaIrq::error_only);
        RxEngine::arm(S::rx_address(), S::dma_rx_request(), DmaPriority::high);
    }

    /// Whether the engines carry `count` frames of access `w` out of `out`
    /// and into `in`: an element at least as wide as the access on both, a
    /// block within BNDT's 65535 bytes (dma_max_bytes), both buffers aligned
    /// on the access (a null buffer is a held cell, aligned by declaration).
    /// Every refusal the channels' own start() would answer, asked here
    /// before anything moves.
    [[gnu::always_inline]] static bool engines_carry(uint8_t w, uint16_t count, const uint8_t* out,
                                                     const uint8_t* in) {
        if (w > sizeof(typename TxEngine::element) || w > sizeof(typename RxEngine::element)) {
            return false;
        }
        if (static_cast<uint32_t>(count) * w > dma_max_bytes) {
            return false;
        }
        const uintptr_t m = static_cast<uintptr_t>(w - 1u);
        return (reinterpret_cast<uintptr_t>(out) & m) == 0u && (reinterpret_cast<uintptr_t>(in) & m) == 0u;
    }

    [[gnu::noinline]] static bool start_engines(const Request& r) {
        if constexpr (has_engines) {
            const bool alone = r.len == 0u;
            const uint8_t* out = alone ? r.cmd.get() : r.tx.get();
            uint8_t* in = alone ? nullptr : r.rx.get();
            const uint16_t count = alone ? r.cmd_len : r.len;
            const uint8_t w = spi_access_bytes(spi_data_bits(r.bits));
            if (!engines_carry(w, count, out, in)) {
                status_ = spi_rejected;
                return true;
            }
            apply(setting_key(r.mode, clamp(r.clock), r.bits));
            tenure_cs_ = r.cs;
            tenure_dc_ = r.dc;
            bool first = true;
            if (!alone && r.cmd_len != 0u) {
                // 257 frames of at most 94 000 cycles (/256, 32 bits, a gap
                // of 15) and a RDY wait of at most 0x7FFF'FFFF: within 32 bits,
                // so budget_for()'s check is not asked.
                uint32_t budget = (static_cast<uint32_t>(r.cmd_len) + 2u) * frame_cycles_ + ready_extra_;
                r.dc.clear();
                const bool ok = w == 1u   ? run_phase<1>(r, r.cmd.get(), nullptr, r.cmd_len, true, budget)
                                : w == 2u ? run_phase<2>(r, r.cmd.get(), nullptr, r.cmd_len, true, budget)
                                          : run_phase<4>(r, r.cmd.get(), nullptr, r.cmd_len, true, budget);
                if (!ok) {
                    r.cs.set();
                    r.dc.set();
                    stalled();
                    return true;
                }
                first = false;
            }
            // The block disabled and its count written, then both channels
            // armed, then SPE: no request reaches a channel before it is set.
            SPI_TypeDef& reg = S::regs();
            reg.CR1 = cr1_;
            reg.CR2 = count;
            if (!launch_dma(out, in, count, w)) [[unlikely]] {
                return engines_refused(r, first);
            }
            if (alone) {
                r.dc.clear();
            } else {
                r.dc.set();
            }
            reg.CR1 = cr1_ | SPI_CR1_SPE;
            reg.IFCR = SpiFlag::clearable;
            if (first) {
                r.cs.clear();
                if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, true)) [[unlikely]] {
                    return setup_refused(r);
                }
            }
            reg.CR1 = cr1_ | SPI_CR1_SPE | SPI_CR1_CSTART;
            return false;
        } else {
            (void)r;
            status_ = spi_rejected;
            return true;
        }
    }

    /// A select's setup the bound wait refused once the select had fallen, the
    /// channels armed and SPE set but no CSTART, so no edge clocked: both
    /// channels put away, the select and the D/C released, the block reset,
    /// and the request answered as one refused before it moved (spi_rejected).
    [[gnu::noinline, gnu::cold]] static bool setup_refused(const Request& r) {
        if constexpr (has_engines) {
            dma_active_ = false;   // before the channels stop
            TxEngine::stop();
            RxEngine::stop();
        }
        r.cs.set();
        r.dc.set();
        status_ = spi_rejected;
        (void)reset_block();
        return true;
    }

    /// A launch the receive channel refused after engines_carry() said yes:
    /// the receive channel left enabled by a fault this host did not see (the
    /// transmit engine tests its own busy flag, not EN). Both channels put
    /// away; spi_rejected when nothing has moved yet, spi_dma_fault (the
    /// select and the D/C raised) after a command phase. SPE is clear.
    [[gnu::noinline, gnu::cold]] static bool engines_refused(const Request& r, bool first) {
        if constexpr (has_engines) {
            dma_active_ = false;   // before the channels stop
            TxEngine::stop();
            RxEngine::stop();
            if (first) {
                status_ = spi_rejected;
            } else {
                r.cs.set();
                r.dc.set();
                status_ = spi_dma_fault;
            }
        } else {
            (void)r;
            (void)first;
        }
        return true;
    }

    /// A block onto the two channels at the frame's access width; a null tx
    /// pours all-ones from a held cell, a null rx drains into one. False
    /// when the receive channel refuses its block, which it asks first: a
    /// refused one leaves the transmit channel unstarted.
    static bool launch_dma(const uint8_t* tx, uint8_t* rx, uint16_t count, uint8_t w) {
        if constexpr (has_engines) {
            dma_active_ = true;
            if (w == 1u) {
                return (rx != nullptr ? RxEngine::start(std::span<uint8_t>(rx, count))
                                      : RxEngine::start_discard(reinterpret_cast<uint8_t*>(&rx_sink_), count)) &&
                       (tx != nullptr ? TxEngine::start(std::span<const uint8_t>(tx, count))
                                      : TxEngine::start_fixed(reinterpret_cast<const uint8_t*>(&tx_dummy_), count));
            }
            if (w == 2u) {
                if constexpr (sizeof(typename TxEngine::element) >= 2u && sizeof(typename RxEngine::element) >= 2u) {
                    return (rx != nullptr
                                ? RxEngine::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(rx), count))
                                : RxEngine::start_discard(reinterpret_cast<uint16_t*>(&rx_sink_), count)) &&
                           (tx != nullptr ? TxEngine::start(std::span<const uint16_t>(
                                                reinterpret_cast<const uint16_t*>(tx), count))
                                          : TxEngine::start_fixed(reinterpret_cast<const uint16_t*>(&tx_dummy_),
                                                                  count));
                }
                return false;
            }
            if constexpr (sizeof(typename TxEngine::element) >= 4u && sizeof(typename RxEngine::element) >= 4u) {
                return (rx != nullptr ? RxEngine::start(std::span<uint32_t>(reinterpret_cast<uint32_t*>(rx), count))
                                      : RxEngine::start_discard(&rx_sink_, count)) &&
                       (tx != nullptr ? TxEngine::start(std::span<const uint32_t>(
                                            reinterpret_cast<const uint32_t*>(tx), count))
                                      : TxEngine::start_fixed(&tx_dummy_, count));
            }
            return false;
        } else {
            (void)tx;
            (void)rx;
            (void)count;
            (void)w;
            return false;
        }
    }

    /// The interrupt's wait for the wire's end (CPHA = 0): half an SCK period
    /// and 16 cycles in pad reads of at least a cycle each, derived at the
    /// setting's write. A pad that never goes idle ends the request
    /// spi_stalled, the reset owed.
    [[gnu::always_inline]] static bool wire_ended_isr() {
        if (!cpha0_) {
            return true;
        }
        const volatile uint32_t& idr = SckPin::port().IDR;
        const uint32_t idle = idle_high_ ? SckPin::mask : 0u;
        for (uint32_t left = half_bit_polls_; left != 0u; --left) {
            if ((idr & SckPin::mask) == idle) {
                return true;
            }
        }
        return false;
    }

    /// One exit for a block that ends a request: the channels settled, the
    /// D/C and the select raised. On a failure it decides and does not work:
    /// the reset is marked for the next start().
    static void finish_dma(uint8_t st) {
        if constexpr (has_engines) {
            status_ = st;
            if (st == spi_ok) {
                (void)TxEngine::complete();
                (void)RxEngine::complete();
            } else {
                (void)TxEngine::abandon();
                RxEngine::stop();
                reset_owed_ = true;
            }
            tenure_dc_.set();
            tenure_cs_.set();
            dma_active_ = false;
        } else {
            (void)st;
        }
    }

    // ---- the setting -------------------------------------------------------------

    /// A slower rate is a larger code; the bypass (8) is the fastest of all.
    [[gnu::always_inline]] static SpiClock clamp(SpiClock c) {
        if (!ceiling_) {
            return c;
        }
        const auto speed = [](SpiClock x) {   // larger = faster
            return x == SpiClock::bypass ? 9u : 8u - static_cast<uint32_t>(x);
        };
        return speed(c) > speed(*ceiling_) ? *ceiling_ : c;
    }

    static constexpr uint32_t invalid_key = 0xFFFF'FFFFu;

    [[gnu::always_inline]] static uint32_t setting_key(SpiMode m, SpiClock c, SpiDataSize bits) {
        return static_cast<uint32_t>(c) | (static_cast<uint32_t>(m) << 8) | (static_cast<uint32_t>(bits) << 16);
    }

    /// The request's setting in force, written (SPE cleared by write_setting)
    /// only when it differs from the last: one compare on the unchanged path.
    [[gnu::always_inline]] static void apply(uint32_t key) {
        if (key != applied_key_) [[unlikely]] {
            write_setting(key);
        }
    }

    /// CFG1 and CFG2 for a setting, SPE clear, and what follows from it: the
    /// frames in flight, the polled bound's unit, the interrupt's wait.
    [[gnu::noinline]] static void write_setting(uint32_t key) {
        const SpiClock c = static_cast<SpiClock>(key & 0xFFu);
        const SpiMode m = static_cast<SpiMode>((key >> 8) & 0xFFu);
        const SpiDataSize d = static_cast<SpiDataSize>((key >> 16) & 0xFFu);
        uint32_t cfg1 = base1_ | (static_cast<uint32_t>(d) << SPI_CFG1_DSIZE_Pos);
        if (c == SpiClock::bypass) {
            cfg1 |= SPI_CFG1_BPASS;
        } else {
            cfg1 |= static_cast<uint32_t>(c) << SPI_CFG1_MBR_Pos;
        }
        uint32_t cfg2 = base2_;
        if (spi_cpol(m)) {
            cfg2 |= SPI_CFG2_CPOL;
        }
        if (spi_cpha(m)) {
            cfg2 |= SPI_CFG2_CPHA;
        }
        if (lsb_) {
            cfg2 |= SPI_CFG2_LSBFRST;
        }
        SPI_TypeDef& reg = S::regs();
        reg.CR1 = cr1_;
        reg.CFG1 = cfg1;
        reg.CFG2 = cfg2;
        applied_key_ = key;
        const uint8_t bits = spi_data_bits(d);
        cap_ = static_cast<uint16_t>(S::fifo_bytes / spi_fifo_frame_bytes(bits));
        cpha0_ = !spi_cpha(m);
        idle_high_ = spi_cpol(m);
        // One frame's wire time in core cycles, rounded up: the division times
        // the frame's bits and the gap, over the kernel clock.
        const uint64_t ker_cycles = static_cast<uint64_t>(spi_division(c)) * (bits + gap_);
        const uint32_t core = bound_hz(core_hz_);   // the class comment's paragraph on the polled bounds
        frame_cycles_ = static_cast<uint32_t>((ker_cycles * core + kernel_hz_ - 1u) / kernel_hz_);
        const uint64_t half = static_cast<uint64_t>(spi_division(c)) * core;
        half_bit_polls_ = static_cast<uint32_t>((half + 2u * kernel_hz_ - 1u) / (2u * kernel_hz_)) + 16u;
        // budget_for()'s ceiling: (frames + 2) x frame_cycles_ + ready_extra_
        // within 32 bits (ready_extra_ is at most 0x7FFF'FFFF, init()).
        budget_frames_ = (0xFFFF'FFFFu - ready_extra_) / frame_cycles_ - 2u;
    }

    /// THE POLLED BOUND, a count of polls derived from the clocks: the
    /// request's frames and two more at the applied rate, in polls of at
    /// least a core cycle each, so no wait ends before the wire could have;
    /// on a host with RDY the polls of Config::ready_wait_min_us on top.
    /// False when the count does not fit 32 bits (some 45 000 frames of 32
    /// bits at /256 with a gap of 15): such a request is refused. The most
    /// frames that fit is derived with the setting, so a request pays one
    /// compare for the check.
    [[gnu::always_inline]] static bool budget_for(uint32_t frames, uint32_t& budget) {
        if (frames > budget_frames_) [[unlikely]] {
            return false;
        }
        budget = (frames + 2u) * frame_cycles_ + ready_extra_;
        return true;
    }

    // ---- the state ---------------------------------------------------------------

    static inline PinRef tenure_cs_{};
    static inline PinRef tenure_dc_{};
    // Written by finish_dma() in the completion's vector and by start()
    // from the program, read back by status(): volatile like its two
    // neighbours, so a status read on either side of a wait is a load.
    static inline volatile uint8_t status_ = spi_ok;
    static inline volatile bool dma_active_ = false;
    static inline volatile bool reset_owed_ = false;
    static inline uint32_t rx_sink_ = 0;
    static constexpr uint32_t tx_dummy_ = 0xFFFF'FFFFu;
    static inline uint32_t cr1_ = 0;
    static inline uint32_t base1_ = 0;
    static inline uint32_t base2_ = 0;
    static inline bool lsb_ = false;
    static inline uint32_t applied_key_ = invalid_key;
    static inline uint16_t cap_ = 1;
    static inline bool cpha0_ = true;
    static inline bool idle_high_ = false;
    static inline uint8_t gap_ = 0;
    static inline uint32_t frame_cycles_ = 0;
    static inline uint32_t budget_frames_ = 0;
    static inline uint32_t half_bit_polls_ = 0;
    static inline uint32_t ready_extra_ = 0;
    static inline uint32_t core_hz_ = 0;
    /// The rate a crystal's failure drops the core to, in hertz (init(): 0
    /// under a static clock): the polled bounds' floor (bound_hz()).
    static inline uint32_t fall_hz_ = 0;
    /// The select's setup wait, bound by init() to its clock (cortexm/delay.hpp's
    /// DelayBound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
    static inline uint32_t kernel_hz_ = 0;
    static inline uint32_t ceiling_hz_ = 0;
    static inline std::optional<SpiClock> ceiling_{};
};

// =============================================================================
// The client task
// =============================================================================

/**
 * SpiClient<n, pins, kernel>
 *
 * The other end of the wire: SCK, MOSI and the select are inputs, the host
 * sets the pace, and this side controls what it has ready to shift out
 * and, with a RDY pad, when the host may go on.
 *
 * A WINDOW IS ARMED WITH ITS COUNT. arm(frames) clears SPE (the FIFOs
 * flushed, the underrun logic restarted: 58.5.2's note), writes TSIZE and
 * sets SPE again, with the select inactive. A count matters on this block: EOT
 * ends the run, a CRC is checked at its end, and RDY's pessimistic logic is
 * lifted only at the end of a counted transfer (58.4.8: with TSIZE = 0 a
 * client that holds RDY not ready can leave the host suspended mid-frame).
 * A listener that does not know the count arms 0 and polls.
 *
 * THE ANSWERS RUN AHEAD. The first answers go into the FIFO with the select
 * still high (58.4.11: "all the data to be sent have to be written ...
 * before the master starts its clocking"); a client that answers frame by
 * frame writes the next answer while the frame before it is on the wire.
 * A late answer is not lost silently: the client underruns and sends
 * UDRDR's pattern, or what it received (UDRCFG, 58.5.2, figure 827).
 *
 * THE SELECT. With SpiNss::hardware_input the NSS pad is the select;
 * init() gives it a pull toward its inactive level (Config::nss_pull), so
 * the select never floats while no host drives it, and selected() and the
 * runs read it at Config::nss_active_high's polarity (SSIOP, 58.4.7).
 *
 * The surface is polled, plus an ISR body for a program that wants one.
 */
template <uint8_t n, SpiPins pins, SpiKernel kernel = SpiKernel::hsi>
class SpiClient {
    using S = Spi<n>;

    static_assert(spi_pins_valid(n, pins),
                  "brio SpiClient: these pads are not a link of this SPI (SCK named, each pad bonded "
                  "and carrying its signal at that AF in the data sheet's tables (DS14258 15 and 16, DS14540 14 and 15), no pad twice)");
    static_assert(spi_pin_named(pins.mosi), "brio SpiClient: a client hears the host on MOSI");
    static_assert(!spi_pin_named(pins.rdy) || spi_has_bonded_rdy(n),
                  "brio SpiClient: this instance has no RDY pad on the build's package");
    static_assert(spi_kernel_code(n, kernel) != 0xFFu,
                  "brio SpiClient: this kernel clock is not one of this instance's (RM0481 11.8.42; the "
                  "SpiHost's message lists them)");

    using SckPin = Pin<pins.sck.port, pins.sck.pin>;
    using MosiPin = Pin<pins.mosi.port, pins.mosi.pin>;
    using MisoPin = Pin<spi_pin_named(pins.miso) ? pins.miso.port : pins.sck.port,
                        spi_pin_named(pins.miso) ? pins.miso.pin : pins.sck.pin>;
    using NssPin = Pin<spi_pin_named(pins.nss) ? pins.nss.port : pins.sck.port,
                       spi_pin_named(pins.nss) ? pins.nss.pin : pins.sck.pin>;
    using RdyPin = Pin<spi_pin_named(pins.rdy) ? pins.rdy.port : pins.sck.port,
                       spi_pin_named(pins.rdy) ? pins.rdy.pin : pins.sck.pin>;

public:
    SpiClient() = delete;

    using Resource = S;
    static constexpr SpiPins pin_pads = pins;
    static constexpr bool has_nss_pad = spi_pin_named(pins.nss);
    static constexpr bool has_ready = spi_pin_named(pins.rdy);

    /// What this end is configured as.
    struct Config {
        SpiMode mode = SpiMode::mode0;
        SpiDataSize bits = SpiDataSize::bits8;
        bool lsb_first = false;
        /// hardware_input: the NSS pad is the select (the default); software:
        /// select() drives SSI.
        SpiNss nss = SpiNss::hardware_input;
        bool nss_active_high = false;    ///< SSIOP: the select is active high
        /// With an NSS pad: init() pulls it toward the inactive level (up
        /// for an active-low select, down for an active-high one); false
        /// leaves it with no pull, the wire held by the host alone.
        bool nss_pull = true;
        SpiCommunication communication = SpiCommunication::full_duplex;
        SpiFrameFormat format = SpiFrameFormat::motorola;
        bool crc = false;
        uint8_t crc_bits = 8;
        uint32_t crc_polynomial = 0x107u;
        bool crc_full = false;
        SpiUnderrun underrun = SpiUnderrun::pattern;
        uint32_t underrun_pattern = 0;
        bool ready_active_low = false;   ///< with a RDY pad: RDIOP
        /// In TI mode MBR times the end of a window (58.5.1); else unused.
        SpiClock clock = SpiClock::div16;
        /// Whether the MISO pad is handed to the block (a dark listener
        /// keeps it off and opens it for the window it answers in).
        bool drive_output = true;
    };

    static constexpr SpiConfig config_of(const Config& c) {
        SpiConfig s{};
        s.role = SpiRole::client;
        s.mode = c.mode;
        s.bits = c.bits;
        s.clock = c.clock;
        s.lsb_first = c.lsb_first;
        s.nss = c.nss;
        s.nss_active_high = c.nss_active_high;
        s.communication = c.communication;
        s.format = c.format;
        s.crc = c.crc;
        s.crc_bits = c.crc_bits;
        s.crc_polynomial = c.crc_polynomial;
        s.crc_full = c.crc_full;
        s.underrun = c.underrun;
        s.underrun_pattern = c.underrun_pattern;
        s.ready = has_ready;
        s.ready_active_low = c.ready_active_low;
        return s;
    }

    /// Bring the instance up as a client: gate, reset, kernel clock (TI's
    /// timing; a Motorola client runs on the host's SCK), the configuration,
    /// the pads (inputs first, the NSS pad with its pull, the outputs last),
    /// SPE left clear: arm() raises it. The kernel clock is checked as the
    /// host's is: running under the clock task and within DS14258 table 21's
    /// ceiling at compile time, SPI1..3's per_ck on the HSI at run time.
    /// False, nothing on the pads, when the configuration is refused or
    /// per_ck has moved; init<cfg>() refuses the first at compile time.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        static_assert(spi_kernel_runs<Clock>(kernel),
                      "brio SpiClient: the clock task does not run this kernel clock - a PLL output the Clock "
                      "type does not ask for, or the CSI or the HSE nothing in it uses (stm32h5/clock.hpp)");
        static_assert(clock_every_rate<Clock>([]<typename R>() {
                          return spi_kernel_hz<R>(n, kernel) <= spi_kernel_ceiling_hz(R::regime.scale);
                      }),
                      "brio SpiClient: the kernel clock is above DS14258 table 21's ceiling at this voltage "
                      "scale (125 MHz at VOS0, 50 MHz at VOS3) - under a DynamicClock, at the scale of "
                      "some rate of the pack");
        (void)clock;
        Nvic::disable(S::irq());
        S::bus_clock(true);
        S::reset();
        S::kernel_clock(spi_kernel_code(n, kernel));
        if constexpr (n <= 3u && kernel == SpiKernel::hsi) {
            if (S::per_ck() != 0u) {
                return false;   // per_ck moved off the HSI by another driver
            }
        }
        bits_ = cfg.bits;
        active_high_ = cfg.nss_active_high;
        if (!S::configure(config_of(cfg))) {
            return false;
        }
        SckPin::function(pins.sck.function);
        MosiPin::function(pins.mosi.function);
        if constexpr (has_nss_pad) {
            const PinPull pull =
                !cfg.nss_pull ? PinPull::none : (cfg.nss_active_high ? PinPull::down : PinPull::up);
            NssPin::function(pins.nss.function, {.pull = pull});
        }
        drive_output(cfg.drive_output);
        if constexpr (has_ready) {
            RdyPin::function(pins.rdy.function, {.speed = pins.speed});
        }
        return true;
    }
    template <Config cfg, typename Clock>
    static bool init(Clock clock) {
        static_assert(spi_config_valid(n, config_of(cfg)),
                      "brio SpiClient: this configuration breaks a rule of RM0481 ch. 58 for this instance "
                      "(spi_config_valid())");
        return init(clock, cfg);
    }

    /// Hand the answer line to the block at the pins' class, or take it back
    /// to analog (driving nothing).
    static void drive_output(bool on) {
        if constexpr (spi_pin_named(pins.miso)) {
            if (on) {
                MisoPin::function(pins.miso.function, {.speed = pins.speed});
            } else {
                MisoPin::release();
            }
        } else {
            (void)on;
        }
    }

    /// Open a window of `frames` (0: endless): SPE cleared, TSIZE, SPE set,
    /// the flags cleared. Call it with the select inactive. False, nothing
    /// changed, for 0xFFFF frames with the CRC on (58.5.3).
    static bool arm(uint16_t frames) {
        SPI_TypeDef& r = S::regs();
        if (frames == 0xFFFFu && (r.CFG1 & SPI_CFG1_CRCEN) != 0u) {
            return false;
        }
        r.CR1 = r.CR1 & ~SPI_CR1_SPE;
        r.CR2 = frames;
        r.CR1 = r.CR1 | SPI_CR1_SPE;
        r.IFCR = SpiFlag::clearable;
        return true;
    }
    static void disable() { S::disable(); }

    /// How many answers must be queued ahead of the frame the host is about
    /// to clock for them to reach the wire in order: two, the frame on the
    /// wire and the next - an answer written after a frame's RXP lands while
    /// the next frame is already shifting. Inferred from the FIFO's order,
    /// not measured: every run here fills the FIFO before the select falls
    /// (docs/stm32h5/spi.md, "Not covered yet").
    static constexpr uint8_t frames_ahead = 2;

    /// One answer into the FIFO at the frame's access width.
    static void write(uint32_t v) {
        const uint8_t w = spi_access_bytes(spi_data_bits(bits_));
        if (w == 1u) {
            *S::txdr8() = static_cast<uint8_t>(v);
        } else if (w == 2u) {
            *S::txdr16() = static_cast<uint16_t>(v);
        } else {
            *S::txdr32() = v;
        }
    }
    static bool writable() { return (S::regs().SR & SPI_SR_TXP) != 0u; }
    /// One received frame, or nothing.
    static std::optional<uint32_t> poll() {
        if ((S::regs().SR & SPI_SR_RXP) == 0u) {
            return {};
        }
        return take();
    }
    /// One frame read whatever RXP says: the frames that stand in the
    /// receive FIFO once EOT is up (58.4.12: EOT replaces the last packet's
    /// RXP), counted by the caller.
    static uint32_t read() { return take(); }
    /// The frames standing in the receive FIFO, for frames up to 16 bits
    /// (four meaning four or more: Spi<n>::rx_frames_hint()).
    static uint8_t standing() { return S::rx_frames_hint(); }
    /// Is the host holding the select active? A live read of the pad at
    /// Config::nss_active_high's polarity; false without an NSS pad.
    static bool selected() {
        if constexpr (has_nss_pad) {
            return NssPin::read() == active_high_;
        } else {
            return false;
        }
    }
    /// The software select (SpiNss::software): SSI at the level the
    /// internal select reads as active when `on` (SSI equal to SSIOP,
    /// 58.4.7), at the other level when not.
    static void select(bool on) { S::software_select_level(on == active_high_); }

    static uint32_t status() { return S::status(); }
    static void clear(uint32_t flags) { S::clear(flags); }
    static bool overrun() { return (S::status() & SPI_SR_OVR) != 0u; }
    static bool underrun() { return (S::status() & SPI_SR_UDR) != 0u; }
    static bool crc_error() { return (S::status() & SPI_SR_CRCE) != 0u; }
    static bool ended() { return (S::status() & SPI_SR_EOT) != 0u; }
    static SpiDataSize bits() { return bits_; }

    // ---- the polled runs ---------------------------------------------------------

    enum class RunEnd : uint8_t {
        complete,   ///< every frame of the run moved (EOT)
        closed,     ///< the host made the select inactive first
        stalled,    ///< the spin budget ran out
        refused,    ///< the window was not armed (arm(): 0xFFFF frames with the CRC on)
    };
    struct Run {
        uint16_t count;   ///< frames received (answers written, for answer())
        RunEnd end;
    };

    /// EXCHANGE: answer with `out`, keep what the host sends in `in`, the run
    /// the shorter of the two. Arms the window itself (call it with the select
    /// inactive): the FIFO filled with answers, then one answer on each TXP
    /// and one frame read on each RXP, EOT the end. `spins` bounds the whole
    /// run, waiting for the select included: one spin per poll that found
    /// nothing, each at least a core cycle, so a budget of the core cycles
    /// of the longest wait the program allows never ends sooner than that.
    template <typename T>
    static Run exchange(std::span<const T> out, std::span<T> in, uint32_t spins) {
        static_assert(sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4, "a run carries the frame's access");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const uint16_t len = static_cast<uint16_t>(out.size() < in.size() ? out.size() : in.size());
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        SPI_TypeDef& r = S::regs();
        if (!arm(len)) {
            return {0, RunEnd::refused};
        }
        const T* p = out.data();
        const T* const end = p + len;
        while (p != end && (r.SR & SPI_SR_TXP) != 0u) {
            put<T>(*p++);
        }
        T* q = in.data();
        T* const q_end = q + len;
        if (!await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        uint8_t look = 0;
        while (q != q_end) {
            const uint32_t sr = r.SR;
            bool idle = true;
            if ((sr & SPI_SR_RXP) != 0u) {
                *q++ = get<T>();
                idle = false;
            }
            if (p != end && (sr & SPI_SR_TXP) != 0u) {
                put<T>(*p++);
                idle = false;
            }
            if ((sr & SPI_SR_EOT) != 0u) {
                while (q != q_end) {
                    *q++ = get<T>();
                }
                return {len, RunEnd::complete};
            }
            if (idle) {
                if (++look == 8u) {
                    look = 0;
                    if (!selected_raw()) {
                        q = drain_closed<T>(q, in.data(), q_end, len);
                        return {static_cast<uint16_t>(q - in.data()), RunEnd::closed};
                    }
                }
                if (--spins == 0u) {
                    return {static_cast<uint16_t>(q - in.data()), RunEnd::stalled};
                }
            }
        }
        return {len, RunEnd::complete};
    }

    /// RECEIVE a run into `in`, writing nothing (the host reads the underrun
    /// pattern meanwhile).
    template <typename T>
    static Run receive(std::span<T> in, uint32_t spins) {
        static_assert(sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4, "a run carries the frame's access");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const uint16_t len = static_cast<uint16_t>(in.size());
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        SPI_TypeDef& r = S::regs();
        if (!arm(len)) {
            return {0, RunEnd::refused};
        }
        T* q = in.data();
        T* const q_end = q + len;
        if (!await_select(spins)) {
            return {0, RunEnd::stalled};
        }
        uint8_t look = 0;
        while (q != q_end) {
            const uint32_t sr = r.SR;
            if ((sr & SPI_SR_RXP) != 0u) {
                *q++ = get<T>();
                continue;
            }
            if ((sr & SPI_SR_EOT) != 0u) {
                while (q != q_end) {
                    *q++ = get<T>();
                }
                return {len, RunEnd::complete};
            }
            if (++look == 8u) {
                look = 0;
                if (!selected_raw()) {
                    q = drain_closed<T>(q, in.data(), q_end, len);
                    return {static_cast<uint16_t>(q - in.data()), RunEnd::closed};
                }
            }
            if (--spins == 0u) {
                return {static_cast<uint16_t>(q - in.data()), RunEnd::stalled};
            }
        }
        return {len, RunEnd::complete};
    }

    /// ANSWER a run with `out`, reading nothing: the receive FIFO fills and
    /// OVR rises, which the next arm() clears. `count` is the answers written.
    template <typename T>
    static Run answer(std::span<const T> out, uint32_t spins) {
        static_assert(sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4, "a run carries the frame's access");
        spins = spi_run_budget(spins);   // a zero budget is one (util/spi_bus.hpp)
        const uint16_t len = static_cast<uint16_t>(out.size());
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        SPI_TypeDef& r = S::regs();
        if (!arm(len)) {
            return {0, RunEnd::refused};
        }
        const T* p = out.data();
        const T* const end = p + len;
        while (p != end && (r.SR & SPI_SR_TXP) != 0u) {
            put<T>(*p++);
        }
        if (!await_select(spins)) {
            return {static_cast<uint16_t>(p - out.data()), RunEnd::stalled};
        }
        uint8_t look = 0;
        for (;;) {
            const uint32_t sr = r.SR;
            if ((sr & SPI_SR_EOT) != 0u) {
                return {static_cast<uint16_t>(p - out.data()), RunEnd::complete};
            }
            if (p != end && (sr & SPI_SR_TXP) != 0u) {
                put<T>(*p++);
                continue;
            }
            if (++look == 8u) {
                look = 0;
                if (!selected_raw()) {
                    return {static_cast<uint16_t>(p - out.data()), RunEnd::closed};
                }
            }
            if (--spins == 0u) {
                return {static_cast<uint16_t>(p - out.data()), RunEnd::stalled};
            }
        }
    }

    /// The ISR body: the flags raised and enabled, consumed by nobody here.
    [[gnu::always_inline]] static uint32_t isr() { return S::pending(); }

    /// Give the instance back: the vector off, SPE cleared, the gate closed,
    /// every named pad to analog, no reset.
    static void release() {
        Nvic::disable(S::irq());
        S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        if constexpr (spi_pin_named(pins.miso)) {
            MisoPin::release();
        }
        if constexpr (has_nss_pad) {
            NssPin::release();
        }
        if constexpr (has_ready) {
            RdyPin::release();
        }
    }

private:
    template <typename T>
    [[gnu::always_inline]] static void put(T v) {
        if constexpr (sizeof(T) == 1) {
            *S::txdr8() = v;
        } else if constexpr (sizeof(T) == 2) {
            *S::txdr16() = v;
        } else {
            *S::txdr32() = v;
        }
    }
    template <typename T>
    [[gnu::always_inline]] static T get() {
        if constexpr (sizeof(T) == 1) {
            return *S::rxdr8();
        } else if constexpr (sizeof(T) == 2) {
            return *S::rxdr16();
        } else {
            return *S::rxdr32();
        }
    }
    static uint32_t take() {
        const uint8_t w = spi_access_bytes(spi_data_bits(bits_));
        if (w == 1u) {
            return *S::rxdr8();
        }
        if (w == 2u) {
            return *S::rxdr16();
        }
        return *S::rxdr32();
    }
    [[gnu::always_inline]] static bool selected_raw() {
        if constexpr (has_nss_pad) {
            return ((NssPin::port().IDR & NssPin::mask) != 0u) == active_high_;
        } else {
            return true;
        }
    }
    [[gnu::always_inline]] static bool await_select(uint32_t& spins) {
        while (!selected_raw()) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }
    /// After a close: the frames the host clocked (TSIZE less CTSIZE) that the
    /// run has not read yet stand in the receive FIFO.
    template <typename T>
    [[gnu::always_inline]] static T* drain_closed(T* q, T* first, T* q_end, uint16_t len) {
        const uint16_t clocked = static_cast<uint16_t>(len - S::remaining());
        T* const stop = first + (clocked < len ? clocked : len);
        while (q < stop && q != q_end) {
            *q++ = get<T>();
        }
        return q;
    }

    static inline SpiDataSize bits_ = SpiDataSize::bits8;
    static inline bool active_high_ = false;
};

// =============================================================================
// The chapter's arithmetic, pinned at compile time
// =============================================================================

static_assert(spi_division(SpiClock::div2) == 2u && spi_division(SpiClock::div256) == 256u &&
              spi_division(SpiClock::bypass) == 1u);
static_assert(spi_sck_hz(32'000'000UL, SpiClock::div2) == 16'000'000UL);
static_assert(spi_rate_for(32'000'000UL, 40'000'000UL) == SpiClock::bypass);
static_assert(spi_rate_for(32'000'000UL, 16'000'000UL) == SpiClock::div2);
static_assert(spi_rate_for(32'000'000UL, 1'000'000UL) == SpiClock::div32);
static_assert(!spi_rate_for(32'000'000UL, 100'000UL).has_value());
static_assert(spi_data_bits(SpiDataSize::bits4) == 4u && spi_data_bits(SpiDataSize::bits32) == 32u);
static_assert(spi_fifo_frame_bytes(24) == 3u && spi_access_bytes(24) == 4u && spi_access_bytes(9) == 2u);
static_assert(spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits32}));
static_assert(!spi_config_valid(6, SpiConfig{.bits = SpiDataSize::bits24}) || !spi_present(6));
static_assert(!spi_config_valid(1, SpiConfig{.role = SpiRole::client, .keep_outputs = true}));
static_assert(!spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits6, .ready = true}));
static_assert(!spi_config_valid(1, SpiConfig{.fifo_threshold = 9}));   // 9 bytes past half of sixteen
static_assert(spi_config_valid(1, SpiConfig{.crc = true, .crc_bits = 8, .crc_polynomial = 0x107u}));
static_assert(!spi_config_valid(1, SpiConfig{.crc = true, .crc_bits = 8, .crc_polynomial = 0x07u}));
static_assert(spi_config_valid(4, SpiConfig{.bits = SpiDataSize::bits16, .crc = true, .crc_bits = 16,
                                            .crc_polynomial = 0x1021u, .crc_full = true}) ||
              !spi_present(4));

} // namespace brio
