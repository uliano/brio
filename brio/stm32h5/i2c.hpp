/*
 * i2c.hpp
 *
 * The STM32H5's I2C (RM0481 ch. 53): what a program uses to read a
 * sensor, write a device's register, share two wires among several
 * devices through the bus arbiter, or answer on the bus as a target
 * itself. The header has the two layers every brio bus driver has
 * (docs/design/i2c-bus.md), and the target role beside them:
 *
 *   I2c<n>          the resource: which instance, where its registers are,
 *                   its APB gate and reset, its two interrupt lines, its
 *                   kernel-clock multiplexer, its two GPDMA requests, its
 *                   wake-up line - and the register description of the
 *                   chapter in both roles, with the timing arithmetic that
 *                   is the chapter's hardest part and the SMBus half;
 *   I2cHost<...>    the transfer task util/i2c_bus.hpp drives: one Request
 *                   is one bus tenure (the wire held from a START to the
 *                   STOP that ends it), in the descriptor every target's
 *                   I2cHost carries, so a device client compiles here
 *                   untouched;
 *   I2cClient<...>  the target role: address matching, the stretching
 *                   pump, the two automatic clears, the wake from Stop. A
 *                   client is a protocol and the protocol is the
 *                   application's, so this half decides nothing.
 *
 * The smallest use, a bus of sensors behind the arbiter (P the platform,
 * the bus on PB6/PB7 at AF4, pads every package bonds):
 *
 *     constexpr brio::I2cPins bus_pins{
 *         .scl = {'B', 6, brio::PinFunction::af4},
 *         .sda = {'B', 7, brio::PinFunction::af4},
 *     };
 *     using I2cHw = brio::I2cHost<1, bus_pins>;
 *     using Sensors = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
 *                                  brio::ticks_from_ms<P>(20)>;
 *
 *     if (!I2cHw::init(clock)) { ... }     // the HSI's 32 MHz the kernel clock
 *
 * A Request's speed is Sm (100 kHz) unless it names another, so init()
 * refuses a kernel clock on which Sm cannot be made: the PCLK above about
 * 205 MHz with the standard's worst edges (init() below).
 *
 *     extern "C" void I2C1_EV_IRQHandler() {
 *         if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *     }
 *     extern "C" void I2C1_ER_IRQHandler() {
 *         if (I2cHw::error_isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *     }
 *
 * Who calls what. init() runs in main(), after the clock task's; with DMA
 * engines named it needs nothing else first, since an engine's arm() opens
 * the GPDMA's gate itself (stm32h5/dma.hpp). It waits for nothing but the
 * CSI's ready flag when the CSI is the kernel clock, and returns false when
 * the configuration is refused. start() belongs to the bus active object
 * (I2cBus; an active object is an object the kernel serves one event at a
 * time, each handler run to completion from the main loop): it is called
 * from that object's handler, never from an interrupt, writes the first
 * byte and the START and returns at once, and the tenure then runs on the
 * instance's two interrupts. isr() and error_isr() are their bodies, bound
 * by the program to the vectors as above; each returns true on the edge
 * that ends the tenure, and the glue (the program's vector body) posts
 * TransferDone{status()} there. A Request's tx and rx buffers are loans
 * with Lease::reply (kernel/borrowed.hpp): the requester keeps them valid and unchanged
 * until the reply lands, and the host reads and writes them from the
 * interrupts until then. commit() wants an idle bus. recover() and
 * unstick() are the recovery ladder's - a timed I2cBus calls recover()
 * itself - and unstick() is the one verb that spins: about 5 us a half
 * bit, nine pulses and a STOP at most. No verb here masks interrupts;
 * recover(), unstick() and release() disable the instance's own two NVIC
 * lines while they work, and disable() waits, bounded, for PE to read back
 * clear. I2c<n>'s verbs are register accesses a program makes from setup
 * or from the active object that owns the instance, never from two
 * contexts at once.
 *
 * Scope: the chapter whole, bar what docs/stm32h5/i2c.md declines with a
 * reason - both roles, 7- and 10-bit addressing on the resource and the
 * client (the host's Request has an address of seven bits on every
 * family), the second own address with its seven masks, the general call
 * on the target side, the three speeds with the timing arithmetic both
 * ways, both filters, the controller's byte counter with RELOAD and
 * AUTOEND, target byte control, the two automatic clears, every flag and
 * interrupt, the two DMA requests, the wake from Stop with its EXTI line,
 * the Fm+ drive, and the SMBus half - the three addresses, the alert, the
 * PEC and the three time-outs. I3C (ch. 54) is another block and not here.
 *
 * Why the code is shaped as it is: the facts of this silicon.
 *
 *  - Four instances of one design (table 578: every feature in every
 *    column; I2C3 on every part but the H503, I2C4 on the H562/H563/H573
 *    and on the H5Ex/H5Fx, whose device headers declare it), each with two NVIC lines, the
 *    event line and the error line (table 593). So the host has two
 *    bodies and the two race without nesting: whichever runs second finds
 *    the tenure over and ends nothing.
 *
 *  - The register description is the STM32G0's I2C (RM0444) plus three
 *    bits of I2C_CR1: STOPFACLR (31), ADDRACLR (30) and FMP (24); every
 *    other field of the ten registers sits at the same position with the
 *    same meaning (the device headers' I2C_* macros differ in those three
 *    alone). An IP stratum is factored only where two families' register
 *    descriptions are identical, so this driver is the STM32H5's own.
 *
 *  - The two automatic clears are target-mode features (53.9.1: "this
 *    mode can be used in target mode ... a target data management by DMA
 *    only, without any interrupt"). The host DECLINES both: STOPF is the
 *    edge that ends every one of its tenures, the one entry that reads a
 *    NACK and a read's last byte, and a STOPF that clears itself would
 *    leave the vector nothing to stand on; ADDR never rises in controller
 *    mode. The client offers both (I2cClient::auto_clear()): ADDRACLR
 *    takes the address match's stretch away, at the price of the matched
 *    address and the direction no handler can read at ADDR any more, and
 *    53.9.1 gives it to a target that "enables only one target address"
 *    (no OAR2, no general call: the program's duty, not checked);
 *    STOPFACLR keeps OVR from rising on a NOSTRETCH target's first
 *    transmitted byte while STOPF of the tenure before still stands
 *    (53.4.8) - the byte loaded in TXDR goes out either way (53.4.17,
 *    measured by docs/stm32h5/i2c.md's letter u) - at the price of the end
 *    of a tenure no handler sees.
 *
 *  - The Fm+ drive is the instance's: I2C_CR1.FMP enables the 20 mA drive
 *    on the pads the I2C uses. SBS_PMCR's PB6_FMP..PB9_FMP are a GPIO's
 *    (RM0481 14.5.9: "when PBx is not used by I2C peripheral ... to drive
 *    a LED"), so this driver does not write them. Every SCL and SDA pad
 *    DS14258's tables give an I2C is an FT_f pad; DS14540's (the
 *    STM32H523) gives five that are not (PB3, PB4, PB12, PD6, PD7), and a
 *    host on one of them never sets the drive
 *    (I2cHost::fast_plus_drive_offered, device_tables.hpp's
 *    i2c_pad_fm_plus()).
 *
 *  - The timing register is the chapter. TIMINGR's five fields set the
 *    SCL period, the data hold time and the data setup time, and 53.4.5
 *    gives each an inequality against the I2C standard's numbers and the
 *    bus's edges. i2c_timing_for() solves them for a register value and
 *    i2c_scl_hz() prices one, pinned at the bottom of this file:
 *    i2c_scl_hz() against every column of tables 585 and 586 with its
 *    footnoted budget, the chooser against the columns ES0565 2.14.1's
 *    floor leaves it (the times of both Sm columns, tSCLL and tSCLH of
 *    table 586's Fm column). tSCL is not tSCLL + tSCLH:
 *    53.4.9 adds tSYNC1 + tSYNC2, the edges' slopes, the filters and two
 *    to three kernel periods of synchronization, and the chooser charges
 *    the floor of it when the bus's own is not stated, so a requested rate
 *    is a ceiling no wire exceeds. SDADEL has no +1 and the other three
 *    fields do (53.9.5).
 *
 *  - The kernel clock has two floors and both bind: 53.4.3's tI2CCLK <
 *    (tLOW - tfilters) / 4 and tI2CCLK < tHIGH, and ES0565 2.14.1's 4 / 10
 *    / 20 MHz for Sm / Fm / Fm+ (a kernel period longer than the
 *    transmitter's setup time samples the previous SDA value), the
 *    stricter of the two in every mode. The chooser refuses below either.
 *    DS14258 table 21 puts the kernel clock's ceiling at the APB's at
 *    every voltage scale, so the PCLK is always a legal kernel clock, and
 *    so is every PLL output the clock task runs (table 48 gives a PLL
 *    output the same ceiling, which the Clock type enforces).
 *
 *  - ES0565 2.14.2 is live: in controller mode BERR can rise spuriously
 *    and "any such transfer continues normally"; the workaround is to
 *    clear it and go on. So the host clears BERR, counts it
 *    (spurious_bus_errors()) and never answers i2c_bus_error from it. A
 *    client's BERR is untouched by the erratum and is the client's to
 *    read. ES0565 2.14.3 (a target that keeps SDA low after an SMBus
 *    time-out) has a workaround that needs the time-outs armed in target
 *    mode, which no task here does: I2cClient::smbus_timeout_release() is
 *    the sheet's sequence for a program that arms them.
 *
 *  - The one verb that disables is 53.4.6's: clearing PE releases both
 *    lines, resets the state machines, CR2's START, STOP, PECBYTE and
 *    NACK and every ISR flag, and keeps every configuration register. PE
 *    must stay low three APB cycles, written 0 / read 0 / written 1, so
 *    disable() is that sequence and there is no raw PE clear in the file.
 *    It is also the chapter's own way out of a deadlock at the START
 *    (53.4.9: "restores the normal operation ... by toggling the PE
 *    bit"), which is why recover() is built on it.
 *
 *  - Every field the register description gates is a verb that refuses
 *    or sequences: PE = 0 for TIMINGR, NOSTRETCH, ANFOFF, DNF and PECEN
 *    and START = 0 for CR2's SADD, RD_WRN, ADD10, HEAD10R and NBYTES are
 *    refusals (false, nothing written); OA1EN = 0 for OAR1's fields,
 *    OA2EN = 0 for OAR2's, TIMOUTEN = 0 for TIMEOUTA and TIDLE and TEXTEN
 *    = 0 for TIMEOUTB are sequences (addresses() and timeouts() write the
 *    enable down first, then the fields, then the enable).
 *
 *  - The wake from Stop needs the HSI or the CSI as the kernel clock, the
 *    digital filter off (WUPEN can be set only with DNF = 0000) and
 *    clock stretching on (53.4.16); the EXTI's direct line of the instance
 *    (table 157) is unmasked out of reset. A PLL output stops in Stop with
 *    every PLL (RM0481 11.4.9), so wake_from_stop() refuses it with the
 *    PCLK. The kernel is init()'s argument, a run-time value: a PLL output
 *    the Clock type does not run is init()'s false, not a compile error.
 */

#pragma once

#include <stdint.h>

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
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// The three bus speeds, spelled as every target's I2cSpeed is. The
/// silicon has no speed field: the mode is what TIMINGR holds (and, for
/// Fm+, the pad drive), and the enum names the row of the I2C standard the
/// arithmetic below is solved against.
enum class I2cSpeed : uint8_t {
    standard_100k,   ///< Sm, up to 100 kHz
    fast_400k,       ///< Fm, up to 400 kHz
    fast_plus_1m,    ///< Fm+, up to 1 MHz - the 20 mA drive when the bus needs it (I2cHost::fast_plus_drive())
};

constexpr uint32_t i2c_speed_hz(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 100'000UL;
        case I2cSpeed::fast_400k: return 400'000UL;
        default: return 1'000'000UL;
    }
}

/// RCC_CCIPR4's I2CnSEL (11.8.43), the enumerator's value the field's code.
/// Code 01 is PLL3's R output, and on the H543/H553, which have no PLL3,
/// PLL2's: each runs only where the program's Clock type asks for it
/// (PllOutputs, stm32h5/clock.hpp), and init() refuses it otherwise. The
/// PCLK is APB1's for I2C1 and I2C2 and APB3's for I2C3 and I2C4.
enum class I2cClock : uint8_t {
    pclk = 0,
    pll3_r = 1,   ///< PLL3's R output (where the part has PLL3)
    hsi = 2,      ///< the HSI through HSIDIV: 32 MHz, or the core's rate when the core runs from the HSI
    csi = 3,      ///< the CSI, 4 MHz: the Sm floor of ES0565 2.14.1 exactly
};

/// Code 01 on the H543/H553 (11.8.43: "pll2_r_ck for STM32H543/553xx"),
/// spelled `i2c_pll2_r<>`. The name exists where code 01 is PLL2's R alone:
/// on a part with a PLL3 it does not compile, where it would mean PLL3's R.
template <bool here = pll2_stands_for_pll3>
    requires here
inline constexpr I2cClock i2c_pll2_r = I2cClock::pll3_r;

/// The PLL output code 01 names on this part: PLL3's R, or PLL2's where
/// PLL3 is missing.
inline constexpr PllOutput i2c_pll_output = pll3_present ? PllOutput::pll3_r : PllOutput::pll2_r;

constexpr bool i2c_clock_valid(I2cClock c) {
    return c == I2cClock::pclk || c == I2cClock::hsi || c == I2cClock::csi ||
           (c == I2cClock::pll3_r && rm0481_class);
}

/// OAR1's OA1MODE / CR2's ADD10: the address width of one endpoint.
enum class I2cAddressMode : uint8_t { seven_bit = 0, ten_bit = 1 };

/// OAR2's OA2MSK[2:0] (53.9.4): how many low bits of the second own
/// address are not compared. With any mask but `none` the reserved
/// addresses (0b0000xxx, 0b1111xxx) are not acknowledged even when they
/// match - a rule with no bit of its own.
enum class I2cOa2Mask : uint8_t {
    none = 0, low_1 = 1, low_2 = 2, low_3 = 3,
    low_4 = 4, low_5 = 5, low_6 = 6, all = 7,
};

constexpr bool i2c_oa2_mask_valid(I2cOa2Mask m) { return static_cast<uint8_t>(m) <= 7u; }

/// I2C_ISR by name (53.9.7). TXE stands out of reset and after every PE
/// clear (the register resets to 0x1).
struct I2cFlag {
    static constexpr uint32_t txe = I2C_ISR_TXE;
    static constexpr uint32_t txis = I2C_ISR_TXIS;
    static constexpr uint32_t rxne = I2C_ISR_RXNE;
    static constexpr uint32_t addr = I2C_ISR_ADDR;
    static constexpr uint32_t nack = I2C_ISR_NACKF;
    static constexpr uint32_t stop = I2C_ISR_STOPF;
    static constexpr uint32_t transfer_complete = I2C_ISR_TC;
    static constexpr uint32_t transfer_reload = I2C_ISR_TCR;
    static constexpr uint32_t bus_error = I2C_ISR_BERR;
    static constexpr uint32_t arb_lost = I2C_ISR_ARLO;
    static constexpr uint32_t overrun = I2C_ISR_OVR;
    static constexpr uint32_t pec_error = I2C_ISR_PECERR;
    static constexpr uint32_t timeout = I2C_ISR_TIMEOUT;
    static constexpr uint32_t alert = I2C_ISR_ALERT;
    static constexpr uint32_t busy = I2C_ISR_BUSY;
    static constexpr uint32_t dir = I2C_ISR_DIR;
    /// Everything 53.4.17 puts behind ERRIE, on the error line.
    static constexpr uint32_t errors = bus_error | arb_lost | overrun | pec_error | timeout | alert;
};

/// I2C_ICR's write-1-to-clear bits (53.9.8), each at its flag's position.
/// ADDRCF also clears CR2.START.
struct I2cClear {
    static constexpr uint32_t addr = I2C_ICR_ADDRCF;
    static constexpr uint32_t nack = I2C_ICR_NACKCF;
    static constexpr uint32_t stop = I2C_ICR_STOPCF;
    static constexpr uint32_t bus_error = I2C_ICR_BERRCF;
    static constexpr uint32_t arb_lost = I2C_ICR_ARLOCF;
    static constexpr uint32_t overrun = I2C_ICR_OVRCF;
    static constexpr uint32_t pec_error = I2C_ICR_PECCF;
    static constexpr uint32_t timeout = I2C_ICR_TIMOUTCF;
    static constexpr uint32_t alert = I2C_ICR_ALERTCF;
    static constexpr uint32_t errors = bus_error | arb_lost | overrun | pec_error | timeout | alert;
    static constexpr uint32_t all = addr | nack | stop | errors;
};

/// CR1's seven interrupt enables (53.9.1). ERRIE covers the six errors.
struct I2cInterrupt {
    static constexpr uint32_t tx = I2C_CR1_TXIE;
    static constexpr uint32_t rx = I2C_CR1_RXIE;
    static constexpr uint32_t addr = I2C_CR1_ADDRIE;
    static constexpr uint32_t nack = I2C_CR1_NACKIE;
    static constexpr uint32_t stop = I2C_CR1_STOPIE;
    static constexpr uint32_t transfer_complete = I2C_CR1_TCIE;
    static constexpr uint32_t error = I2C_CR1_ERRIE;
    static constexpr uint32_t all = tx | rx | addr | nack | stop | transfer_complete | error;
};

/// CR1's two DMA request enables (53.7).
struct I2cDmaEnable {
    static constexpr uint32_t tx = I2C_CR1_TXDMAEN;
    static constexpr uint32_t rx = I2C_CR1_RXDMAEN;
    static constexpr uint32_t both = tx | rx;
};

// =============================================================================
// The filters (53.4.5, table 581; DS14258 table 111)
// =============================================================================

/// The two noise filters. Both delay the internal view of SCL and SDA, so
/// both enter 53.4.5's delay inequalities and 53.4.3's condition on the
/// kernel clock. The analog filter is on out of reset (ANFOFF = 0); the
/// digital one is DNF kernel periods, stable where the analog one moves
/// with temperature, voltage and process (table 581). The digital filter
/// and the wake from Stop exclude each other (53.9.1's note: WUPEN can be
/// set only with DNF = 0000); I2c<n>::wake_from_stop() refuses the pair.
struct I2cFilters {
    bool analog = true;    ///< ANFOFF == 0, the reset state
    uint8_t digital = 0;   ///< DNF[3:0], 0..15
};

constexpr bool i2c_filters_valid(const I2cFilters& f) { return f.digital <= 15u; }

/// DS14258 table 111's tAF, which 53.4.5 refers to the datasheet for.
inline constexpr uint16_t i2c_analog_filter_min_ns = 50;
inline constexpr uint16_t i2c_analog_filter_max_ns = 160;

// =============================================================================
// The bus, as the arithmetic sees it
// =============================================================================

/**
 * What the timing arithmetic needs that is not in the chip. `rise_ns`,
 * `fall_ns` and `setup_ns` are tables 582 and 584's tr(max), tf(max) and
 * tSU;DAT(min) - what 53.4.5 says to use "to make the device work reliably
 * regardless of the application", a caller with a measured bus stating its
 * own. `sync_ns` is tSYNC1 + tSYNC2 (53.4.9): the edges' slopes, the
 * filters' delays and two to three kernel periods. Zero, the default, means
 * not measured: the chooser then charges the floor alone (the filters and
 * two kernel periods an edge, no slope), the requested rate becomes a
 * ceiling and a real wire runs at or below it. A stated value under the
 * floor is physically impossible and the floor is charged instead.
 */
struct I2cBusTiming {
    uint16_t rise_ns;
    uint16_t fall_ns;
    uint16_t setup_ns;
    uint16_t sync_ns;
};

/// Tables 582 and 584's columns, no measured tSYNC.
constexpr I2cBusTiming i2c_bus_timing(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return {1000, 300, 250, 0};
        case I2cSpeed::fast_400k: return {300, 300, 100, 0};
        default: return {120, 120, 50, 0};
    }
}

/// Table 584's tLOW(min): what the SCL low time on the wire must reach -
/// tSCLL plus the falling edge's detection delay, not tSCLL alone.
constexpr uint32_t i2c_low_min_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 4700;
        case I2cSpeed::fast_400k: return 1300;
        default: return 500;
    }
}
/// Table 584's tHIGH(min).
constexpr uint32_t i2c_high_min_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 4000;
        case I2cSpeed::fast_400k: return 600;
        default: return 260;
    }
}
/// Table 582's tVD;DAT(max), the ceiling in SDADEL's upper bound.
constexpr uint32_t i2c_data_valid_max_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 3450;
        case I2cSpeed::fast_400k: return 900;
        default: return 450;
    }
}

/// ES0565 2.14.1's kernel-clock floor: with a transmitter at the
/// standard's minimum setup time the device samples the previous SDA value
/// unless a kernel period fits inside that time - 4 / 10 / 20 MHz. A
/// refusal in the chooser: no register works around it.
constexpr uint32_t i2c_min_kernel_hz(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 4'000'000UL;
        case I2cSpeed::fast_400k: return 10'000'000UL;
        default: return 20'000'000UL;
    }
}

/// Kernel cycles in `ns`, rounded up (the form a lower bound wants).
constexpr uint32_t i2c_ns_cycles_up(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>((p + 999'999'999ULL) / 1'000'000'000ULL);
}
/// Rounded down (a term subtracted from a bound, so rounding never loosens it).
constexpr uint32_t i2c_ns_cycles_down(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>(p / 1'000'000'000ULL);
}
/// Rounded to nearest (a budget, which is an estimate either way).
constexpr uint32_t i2c_ns_cycles_near(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>((p + 500'000'000ULL) / 1'000'000'000ULL);
}
constexpr uint32_t i2c_cycles_ns(uint32_t kernel_hz, uint32_t cycles) {
    if (kernel_hz == 0u) {
        return 0;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(cycles) * 1'000'000'000ULL) / kernel_hz);
}

/// 53.4.3's two conditions on the kernel period: tI2CCLK < (tLOW -
/// tfilters) / 4 and tI2CCLK < tHIGH, the filters' delays the analog
/// filter's tAF(max) while it is on plus DNF x tI2CCLK. In picoseconds: at
/// the Fm+ floor the two sides of the first are tens of nanoseconds apart
/// and whole kernel cycles would lose the difference.
constexpr bool i2c_clock_requirements_met(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& f) {
    if (kernel_hz == 0u || !i2c_filters_valid(f)) {
        return false;
    }
    const uint64_t ps = 1'000'000'000'000ULL / kernel_hz;
    const uint64_t low_ps = static_cast<uint64_t>(i2c_low_min_ns(s)) * 1000ULL;
    const uint64_t high_ps = static_cast<uint64_t>(i2c_high_min_ns(s)) * 1000ULL;
    uint64_t filters_ps = static_cast<uint64_t>(f.digital) * ps;
    if (f.analog) {
        filters_ps += static_cast<uint64_t>(i2c_analog_filter_max_ns) * 1000ULL;
    }
    if (low_ps <= filters_ps) {
        return false;
    }
    return (4ULL * ps) < (low_ps - filters_ps) && ps < high_ps;
}

// =============================================================================
// TIMINGR, both ways (53.4.5, 53.4.9, 53.9.5)
// =============================================================================

/// The five fields of I2C_TIMINGR. With tPRESC = (PRESC + 1) x tI2CCLK:
/// tSCLL = (SCLL + 1) x tPRESC, tSCLH = (SCLH + 1) x tPRESC, tSCLDEL =
/// (SCLDEL + 1) x tPRESC (the setup stretch) and tSDADEL = SDADEL x tPRESC
/// (the hold delay, no +1).
struct I2cTiming {
    uint8_t presc = 0;    ///< PRESC[3:0]
    uint8_t scll = 0;     ///< SCLL[7:0]
    uint8_t sclh = 0;     ///< SCLH[7:0]
    uint8_t sdadel = 0;   ///< SDADEL[3:0]
    uint8_t scldel = 0;   ///< SCLDEL[3:0]
};

constexpr bool i2c_timing_valid(const I2cTiming& t) {
    return t.presc <= 15u && t.sdadel <= 15u && t.scldel <= 15u;
}

constexpr uint32_t i2c_timingr(const I2cTiming& t) {
    return (static_cast<uint32_t>(t.presc & 0xFu) << I2C_TIMINGR_PRESC_Pos) |
           (static_cast<uint32_t>(t.scldel & 0xFu) << I2C_TIMINGR_SCLDEL_Pos) |
           (static_cast<uint32_t>(t.sdadel & 0xFu) << I2C_TIMINGR_SDADEL_Pos) |
           (static_cast<uint32_t>(t.sclh) << I2C_TIMINGR_SCLH_Pos) |
           (static_cast<uint32_t>(t.scll) << I2C_TIMINGR_SCLL_Pos);
}

constexpr I2cTiming i2c_timing_of(uint32_t reg) {
    return I2cTiming{
        static_cast<uint8_t>((reg & I2C_TIMINGR_PRESC_Msk) >> I2C_TIMINGR_PRESC_Pos),
        static_cast<uint8_t>((reg & I2C_TIMINGR_SCLL_Msk) >> I2C_TIMINGR_SCLL_Pos),
        static_cast<uint8_t>((reg & I2C_TIMINGR_SCLH_Msk) >> I2C_TIMINGR_SCLH_Pos),
        static_cast<uint8_t>((reg & I2C_TIMINGR_SDADEL_Msk) >> I2C_TIMINGR_SDADEL_Pos),
        static_cast<uint8_t>((reg & I2C_TIMINGR_SCLDEL_Msk) >> I2C_TIMINGR_SCLDEL_Pos),
    };
}

constexpr uint32_t i2c_scll_cycles(const I2cTiming& t) {
    return (static_cast<uint32_t>(t.scll) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t i2c_sclh_cycles(const I2cTiming& t) {
    return (static_cast<uint32_t>(t.sclh) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t i2c_scldel_cycles(const I2cTiming& t) {
    return (static_cast<uint32_t>(t.scldel) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
/// tSDADEL in kernel cycles - the field without the +1 (53.9.5).
constexpr uint32_t i2c_sdadel_cycles(const I2cTiming& t) {
    return static_cast<uint32_t>(t.sdadel) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t i2c_scll_ns(uint32_t kernel_hz, const I2cTiming& t) {
    return i2c_cycles_ns(kernel_hz, i2c_scll_cycles(t));
}
constexpr uint32_t i2c_sclh_ns(uint32_t kernel_hz, const I2cTiming& t) {
    return i2c_cycles_ns(kernel_hz, i2c_sclh_cycles(t));
}
constexpr uint32_t i2c_scldel_ns(uint32_t kernel_hz, const I2cTiming& t) {
    return i2c_cycles_ns(kernel_hz, i2c_scldel_cycles(t));
}
constexpr uint32_t i2c_sdadel_ns(uint32_t kernel_hz, const I2cTiming& t) {
    return i2c_cycles_ns(kernel_hz, i2c_sdadel_cycles(t));
}

/// 53.4.5's note: after every SCL falling edge both roles stretch SCL low
/// at least [(SDADEL + SCLDEL + 1) x (PRESC + 1) + 1] kernel periods.
constexpr uint32_t i2c_min_stretch_cycles(const I2cTiming& t) {
    return (static_cast<uint32_t>(t.sdadel) + static_cast<uint32_t>(t.scldel) + 1u) *
               (static_cast<uint32_t>(t.presc) + 1u) +
           1u;
}

/// 53.4.9's period: tSCL = tSYNC1 + tSYNC2 + [(SCLH + 1) + (SCLL + 1)] x
/// tPRESC, with `sync_ns` the tSYNC budget charged as given (the example
/// tables' footnoted budgets reproduce their cells).
constexpr uint32_t i2c_scl_hz(uint32_t kernel_hz, const I2cTiming& t, uint32_t sync_ns) {
    const uint32_t cycles = i2c_scll_cycles(t) + i2c_sclh_cycles(t) + i2c_ns_cycles_near(kernel_hz, sync_ns);
    return cycles == 0u ? 0u : kernel_hz / cycles;
}

/// The floor under tSYNC1 + tSYNC2 in kernel cycles: per edge the analog
/// filter's tAF(min) while it is on, DNF periods and two periods of
/// synchronization, no slope - the example tables' "minimum value is 4 x
/// tI2CCLK" with the filters added. tAF(min) rounded down, which only
/// lowers the floor.
constexpr uint32_t i2c_sync_floor_cycles(uint32_t kernel_hz, const I2cFilters& f) {
    const uint32_t af = f.analog ? i2c_ns_cycles_down(kernel_hz, i2c_analog_filter_min_ns) : 0u;
    return 2u * (2u + static_cast<uint32_t>(f.digital) + af);
}

/// The tSYNC1 + tSYNC2 charged on this bus: the stated budget, never less
/// than the floor.
constexpr uint32_t i2c_sync_cycles(uint32_t kernel_hz, const I2cFilters& f, const I2cBusTiming& bus) {
    const uint32_t floor = i2c_sync_floor_cycles(kernel_hz, f);
    const uint32_t stated = i2c_ns_cycles_near(kernel_hz, bus.sync_ns);
    return stated > floor ? stated : floor;
}

/// What a register value produces on this bus: the rate on a bus whose
/// tSYNC was stated, and on an unmeasured one the fastest any wire makes.
constexpr uint32_t i2c_scl_hz(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus) {
    const uint32_t cycles = i2c_scll_cycles(t) + i2c_sclh_cycles(t) + i2c_sync_cycles(kernel_hz, f, bus);
    return cycles == 0u ? 0u : kernel_hz / cycles;
}

/// The low:high split of the period per mode, read off tables 585 and 586
/// (every Sm column 20 : 16 units, every Fm column 10 : 4, Fm+ near 2 : 1).
constexpr uint8_t i2c_low_share(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 5;
        case I2cSpeed::fast_400k: return 5;
        default: return 2;
    }
}
constexpr uint8_t i2c_high_share(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 4;
        case I2cSpeed::fast_400k: return 2;
        default: return 1;
    }
}

/**
 * THE CHOOSER: 53.4.5's conditions and 53.4.9's period solved for a
 * register value, at this kernel clock, for this speed, on this bus.
 *
 *  1. The period in kernel cycles, kernel_hz / f_SCL rounded up, less the
 *     tSYNC charged; the rest split in the mode's ratio and each half raised
 *     until table 584's tLOW(min) and tHIGH(min) hold on the wire with half
 *     the floor per edge; both rounded up into prescaler units, so the
 *     produced period is never shorter than asked.
 *  2. SCLDEL from the setup condition, a lower bound: (SCLDEL + 1) x
 *     tPRESC >= tr(max) + tSU;DAT(min).
 *  3. SDADEL from the hold condition, a lower bound: SDADEL x tPRESC >=
 *     tf(max) + tHD;DAT(min) - tAF(min) - (DNF + 3) x tI2CCLK, the tAF term
 *     present only with the analog filter on, the whole floored at zero
 *     (tHD;DAT(min) is 0 on every non-SMBus column of table 582).
 *  4. PRESC is what makes 2 and 3 fit their four bits: the first prescaler
 *     at which every field fits is taken, the finest resolution the delays
 *     allow.
 *
 * Handed a column's own bus and budget it reproduces the tables' tSCLL and
 * tSCLH, and tSCLDEL and SDADEL at the inequalities' own minimum rather
 * than the tables' hand-picked words (both Sm columns' tSCLDEL match;
 * table 586's Fm column gets 437.5 ns against the table's 500); the
 * columns under ES0565 2.14.1's floor are refused. Nullopt
 * below ES0565 2.14.1's floor, when 53.4.3's conditions fail, when the
 * period leaves no room after the tSYNC budget or when no prescaler fits:
 * a speed that cannot be produced is refused, never approximated.
 */
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& filters,
                                                  const I2cBusTiming& bus) {
    if (kernel_hz < i2c_min_kernel_hz(s) || !i2c_filters_valid(filters)) {
        return {};
    }
    if (!i2c_clock_requirements_met(kernel_hz, s, filters)) {
        return {};
    }
    const uint32_t speed = i2c_speed_hz(s);
    const uint32_t total = (kernel_hz + speed - 1u) / speed;
    const uint32_t sync = i2c_sync_cycles(kernel_hz, filters, bus);
    if (total < sync + 2u) {
        return {};
    }
    const uint32_t budget = total - sync;
    const uint32_t den = static_cast<uint32_t>(i2c_low_share(s)) + i2c_high_share(s);
    uint32_t low = (budget * i2c_low_share(s) + den - 1u) / den;
    if (low >= budget) {
        return {};
    }
    uint32_t high = budget - low;
    const uint32_t edge = i2c_sync_floor_cycles(kernel_hz, filters) / 2u;
    const uint32_t low_need = i2c_ns_cycles_up(kernel_hz, i2c_low_min_ns(s));
    const uint32_t high_need = i2c_ns_cycles_up(kernel_hz, i2c_high_min_ns(s));
    if (low + edge < low_need) {
        low = low_need - edge;
    }
    if (high + edge < high_need) {
        high = high_need - edge;
    }
    const uint32_t setup_cycles = i2c_ns_cycles_up(kernel_hz, bus.rise_ns) + i2c_ns_cycles_up(kernel_hz, bus.setup_ns);
    uint32_t hold_cycles = i2c_ns_cycles_up(kernel_hz, bus.fall_ns);
    const uint32_t subtract =
        (filters.analog ? i2c_ns_cycles_down(kernel_hz, i2c_analog_filter_min_ns) : 0u) + filters.digital + 3u;
    hold_cycles = hold_cycles > subtract ? hold_cycles - subtract : 0u;

    for (uint32_t p = 1; p <= 16u; ++p) {
        const uint32_t scldel_units = (setup_cycles + p - 1u) / p;
        if (scldel_units == 0u || scldel_units > 16u) {
            continue;
        }
        const uint32_t sdadel_units = (hold_cycles + p - 1u) / p;
        if (sdadel_units > 15u) {
            continue;
        }
        const uint32_t scll_units = (low + p - 1u) / p;
        const uint32_t sclh_units = (high + p - 1u) / p;
        if (scll_units == 0u || scll_units > 256u || sclh_units == 0u || sclh_units > 256u) {
            continue;
        }
        return I2cTiming{static_cast<uint8_t>(p - 1u), static_cast<uint8_t>(scll_units - 1u),
                         static_cast<uint8_t>(sclh_units - 1u), static_cast<uint8_t>(sdadel_units),
                         static_cast<uint8_t>(scldel_units - 1u)};
    }
    return {};
}

/// With the mode's own standard limits and no measured tSYNC: the asked
/// rate is a ceiling.
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& filters = {}) {
    return i2c_timing_for(kernel_hz, s, filters, i2c_bus_timing(s));
}

/// 53.4.5's setup condition on a timing value, so a hand-written word (the
/// manual's, CubeMX's) can be judged.
constexpr bool i2c_setup_ok(uint32_t kernel_hz, const I2cTiming& t, const I2cBusTiming& bus) {
    return i2c_scldel_cycles(t) >= i2c_ns_cycles_up(kernel_hz, bus.rise_ns) + i2c_ns_cycles_up(kernel_hz, bus.setup_ns);
}

/// 53.4.5's hold condition, its lower bound. The upper bound is no
/// refusal: 53.4.5's note says it "can be violated when NOSTRETCH = 0,
/// because the device stretches SCL low to guarantee the set-up time".
constexpr bool i2c_hold_ok(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus) {
    const uint32_t fall = i2c_ns_cycles_up(kernel_hz, bus.fall_ns);
    const uint32_t sub = (f.analog ? i2c_ns_cycles_down(kernel_hz, i2c_analog_filter_min_ns) : 0u) + f.digital + 3u;
    const uint32_t need = fall > sub ? fall - sub : 0u;
    return i2c_sdadel_cycles(t) >= need;
}

/// The hold condition's upper bound (SDADEL x tPRESC <= tVD;DAT(max) -
/// tr(max) - tAF(max) - (DNF + 4) x tI2CCLK), for a bench to ask.
constexpr bool i2c_hold_upper_ok(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus,
                                 I2cSpeed s) {
    const uint32_t budget = i2c_ns_cycles_down(kernel_hz, i2c_data_valid_max_ns(s));
    const uint32_t sub = i2c_ns_cycles_up(kernel_hz, bus.rise_ns) +
                         (f.analog ? i2c_ns_cycles_up(kernel_hz, i2c_analog_filter_max_ns) : 0u) + f.digital + 4u;
    if (budget <= sub) {
        return false;
    }
    return i2c_sdadel_cycles(t) <= (budget - sub);
}

// =============================================================================
// The SMBus time-outs (53.4.12, 53.4.13, 53.9.6)
// =============================================================================

/**
 * TIMEOUTA and TIMEOUTB both ways, in kernel periods: tTIMEOUT =
 * (TIMEOUTA + 1) x 2048 (TIDLE = 0: SCL held low on the wire by anybody),
 * tIDLE = (TIMEOUTA + 1) x 4 (TIDLE = 1: both lines high, bus idle), and
 * tLOW:EXT = (TIMEOUTB + 1) x 2048 (this peripheral's own cumulative
 * stretch: tLOW:MEXT as a controller, tLOW:SEXT as a target).
 */
constexpr uint32_t i2c_timeout_divisor(bool idle) { return idle ? 4u : 2048u; }

/// The code for at least `us` microseconds, nullopt when twelve bits cannot
/// reach it at this kernel clock.
constexpr std::optional<uint16_t> i2c_timeout_code_for(uint32_t kernel_hz, uint32_t us, bool idle) {
    if (kernel_hz == 0u || us == 0u) {
        return {};
    }
    const uint64_t ticks = static_cast<uint64_t>(us) * kernel_hz / 1'000'000ULL;
    const uint32_t div = i2c_timeout_divisor(idle);
    const uint64_t units = (ticks + div - 1u) / div;
    if (units == 0u || units > 4096u) {
        return {};
    }
    return static_cast<uint16_t>(units - 1u);
}

/// What a code produces, in microseconds.
constexpr uint32_t i2c_timeout_us(uint32_t kernel_hz, uint16_t code, bool idle) {
    if (kernel_hz == 0u) {
        return 0;
    }
    const uint64_t ticks = (static_cast<uint64_t>(code) + 1u) * i2c_timeout_divisor(idle);
    return static_cast<uint32_t>(ticks * 1'000'000ULL / kernel_hz);
}

/// The SMBus addresses the chapter's own enables answer to (53.9.1).
inline constexpr uint8_t i2c_smbus_host_address = 0x08;     ///< SMBHEN
inline constexpr uint8_t i2c_smbus_device_default = 0x61;   ///< SMBDEN
inline constexpr uint8_t i2c_smbus_alert_response = 0x0C;   ///< ALERTEN

// =============================================================================
// Pads
// =============================================================================

/**
 * The two lines and the SMBus alert, each with the AF the part's data
 * sheet gives it (DS14258 tables 15 and 16 for the H562 and H563, DS14540
 * tables 14 and 15 for the H523), and `speed`, the slew class of the pads
 * this end drives low (the class is a parameter of the type, medium by
 * default: a flying wire is never driven at the fastest class). On those
 * three classes the function is checked against the tables; elsewhere the
 * pad's bonding alone. `smba` may be left default-constructed: it is claimed only by a
 * program that arms the alert (claim_smba_pad()). The pads are configured
 * open drain with no pull: the pull-ups are the board's (the internal
 * ones, 40 kOhm, cannot make an I2C edge).
 */
struct I2cPins {
    PinSel scl{};
    PinSel sda{};
    PinSel smba{};
    PinSpeed speed = PinSpeed::medium;
};

constexpr bool i2c_pin_named(const PinSel& p) { return p.port != 0; }

constexpr bool i2c_pin_ok(uint8_t n, I2cSignal s, const PinSel& p) {
    if (!p.valid()) {
        return false;
    }
    if (!i2c_pad_map_read) {
        return true;
    }
    return i2c_pad_function(n, s, p.port, p.pin) == static_cast<uint8_t>(p.function);
}

constexpr bool i2c_pins_valid(uint8_t n, const I2cPins& p) {
    if (!i2c_pin_ok(n, I2cSignal::scl, p.scl) || !i2c_pin_ok(n, I2cSignal::sda, p.sda)) {
        return false;
    }
    if (i2c_pin_named(p.smba) && !i2c_pin_ok(n, I2cSignal::smba, p.smba)) {
        return false;
    }
    const auto same = [](const PinSel& a, const PinSel& b) {
        return i2c_pin_named(a) && i2c_pin_named(b) && a.port == b.port && a.pin == b.pin;
    };
    return !same(p.scl, p.sda) && !same(p.scl, p.smba) && !same(p.sda, p.smba);
}

// =============================================================================
// The resource's configuration (53.4.5, 53.9.1)
// =============================================================================

/// What I2c<n>::configure() writes with PE clear: TIMINGR and the
/// configuring bits of CR1 (every bit but PE and the nine enables).
struct I2cConfig {
    I2cTiming timing{};
    I2cFilters filters{};
    bool no_stretch = false;        ///< NOSTRETCH: a target that never stretches (53.4.8)
    bool byte_control = false;      ///< SBC: target byte control
    bool general_call = false;      ///< GCEN: a target answering address 0x00
    bool wake_from_stop = false;    ///< WUPEN: needs the HSI or CSI kernel and DNF = 0
    bool smbus_host = false;        ///< SMBHEN
    bool smbus_device = false;      ///< SMBDEN
    bool smbus_alert = false;       ///< ALERTEN
    bool pec = false;               ///< PECEN
    bool fast_plus = false;         ///< FMP: the 20 mA drive on the instance's pads
    bool addr_auto_clear = false;   ///< ADDRACLR (target mode)
    bool stop_auto_clear = false;   ///< STOPFACLR (target mode)
};

/// The chapter's rules on a configuration: SBC excludes NOSTRETCH (53.4.8's
/// caution), WUPEN needs DNF = 0 (53.9.1's note) and stretching (53.4.16's
/// caution).
constexpr bool i2c_config_valid(const I2cConfig& c) {
    if (!i2c_timing_valid(c.timing) || !i2c_filters_valid(c.filters)) {
        return false;
    }
    if (c.byte_control && c.no_stretch) {
        return false;
    }
    if (c.wake_from_stop && (c.filters.digital != 0u || c.no_stretch)) {
        return false;
    }
    return true;
}

constexpr uint32_t i2c_cr1(const I2cConfig& c) {
    uint32_t v = static_cast<uint32_t>(c.filters.digital & 0xFu) << I2C_CR1_DNF_Pos;
    if (!c.filters.analog) {
        v |= I2C_CR1_ANFOFF;
    }
    if (c.no_stretch) {
        v |= I2C_CR1_NOSTRETCH;
    }
    if (c.byte_control) {
        v |= I2C_CR1_SBC;
    }
    if (c.general_call) {
        v |= I2C_CR1_GCEN;
    }
    if (c.wake_from_stop) {
        v |= I2C_CR1_WUPEN;
    }
    if (c.smbus_host) {
        v |= I2C_CR1_SMBHEN;
    }
    if (c.smbus_device) {
        v |= I2C_CR1_SMBDEN;
    }
    if (c.smbus_alert) {
        v |= I2C_CR1_ALERTEN;
    }
    if (c.pec) {
        v |= I2C_CR1_PECEN;
    }
    if (c.fast_plus) {
        v |= I2C_CR1_FMP;
    }
    if (c.addr_auto_clear) {
        v |= I2C_CR1_ADDRACLR;
    }
    if (c.stop_auto_clear) {
        v |= I2C_CR1_STOPFACLR;
    }
    return v;
}

/// OAR1 and OAR2 as one configuration (53.4.8).
struct I2cAddressConfig {
    uint16_t own = 0;                             ///< OA1: 7-bit unshifted, or 10-bit
    I2cAddressMode mode = I2cAddressMode::seven_bit;
    bool enable = true;                           ///< OA1EN
    uint8_t second = 0;                           ///< OA2, 7-bit unshifted
    I2cOa2Mask second_mask = I2cOa2Mask::none;
    bool second_enable = false;                   ///< OA2EN
};

constexpr bool i2c_address_valid(uint16_t addr, I2cAddressMode m) {
    return m == I2cAddressMode::ten_bit ? addr <= 0x3FFu : addr <= 0x7Fu;
}

constexpr bool i2c_address_config_valid(const I2cAddressConfig& c) {
    if (!i2c_address_valid(c.own, c.mode)) {
        return false;
    }
    if (c.second > 0x7Fu || !i2c_oa2_mask_valid(c.second_mask)) {
        return false;
    }
    return true;
}

// =============================================================================
// The resource
// =============================================================================

/**
 * I2c<n> - one instance's registers as verbs. Each verb checks the gate the
 * register description puts on its field (the file header) and answers
 * false when the silicon would ignore the write. Setup verbs and the
 * owning task's; no verb here waits but disable() and cycle() (PE reading
 * back, bounded).
 */
template <uint8_t n>
struct I2c {
    static_assert(i2c_known,
                  "brio I2c: this part's reference manual was not read (the H503's RM0492, the "
                  "H5Ex/H5Fx classes'): the I2C is refused by name (stm32h5/device_tables.hpp)");
    static_assert(i2c_present(n), "brio I2c: the device header declares no such I2C instance");

    I2c() = delete;

    static constexpr uint8_t index = n;
    /// Table 157's direct line of this instance's wake-up from Stop.
    static constexpr uint8_t exti_line = i2c_exti_line(n);
    static constexpr IRQn_Type event_irq = i2c_event_irq(n);
    static constexpr IRQn_Type error_irq = i2c_error_irq(n);

    static I2C_TypeDef& regs() { return *reinterpret_cast<I2C_TypeDef*>(i2c_base(n)); }
    static constexpr uint8_t dma_rx_request() { return gpdma_i2c_rx_request(n); }
    static constexpr uint8_t dma_tx_request() { return gpdma_i2c_tx_request(n); }
    static volatile void* tx_address() { return &regs().TXDR; }
    static volatile void* rx_address() { return &regs().RXDR; }

    // ---- the gate, the reset, the kernel clock ---------------------------------
    static void bus_clock(bool on) {
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_clock(g.mask, on);
        } else {
            Rcc::apb1l_clock(g.mask, on);
        }
    }
    static bool bus_clock() {
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            return Rcc::apb3_clock(g.mask);
        } else {
            return Rcc::apb1l_clock(g.mask);
        }
    }
    /// The RCC's pulse (RSTR, the gate's bit position): every register at
    /// its reset value.
    static void reset() {
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_reset(g.mask);
        } else {
            Rcc::apb1l_reset(g.mask);
        }
    }
    /// The APB this instance's registers (and its `pclk` kernel) sit on.
    static constexpr ApbBus apb() { return i2c_bus_clock(n).bus == UsartBus::apb3 ? ApbBus::apb3 : ApbBus::apb1; }
    /// I2CnSEL (11.8.43). False, nothing written, for a code not offered.
    static bool kernel_clock(I2cClock c) {
        if (!i2c_clock_valid(c)) {
            return false;
        }
        return Rcc::kernel_clock(4, i2c_clock_select_pos(n), 2, static_cast<uint32_t>(c));
    }
    static uint8_t kernel_clock() { return static_cast<uint8_t>(Rcc::kernel_clock(4, i2c_clock_select_pos(n), 2)); }

    // ---- the enable (53.4.6) ----------------------------------------------------
    static bool enabled() { return (regs().CR1 & I2C_CR1_PE) != 0u; }
    static void enable() { regs().CR1 = regs().CR1 | I2C_CR1_PE; }
    /// 53.4.6's first two steps: PE written 0 and read back 0 (at most `spins`
    /// reads), which also keeps it low the three APB cycles the chapter asks.
    /// Releases both lines and resets the state machines and every flag;
    /// keeps the configuration. False when PE would not read back clear.
    static bool disable(uint32_t spins = 1000u) {
        regs().CR1 = regs().CR1 & ~I2C_CR1_PE;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().CR1 & I2C_CR1_PE) == 0u) {
                return true;
            }
        }
        return false;
    }
    /// 53.4.6's whole sequence: write 0, read 0, write 1.
    static bool cycle() {
        const bool ok = disable();
        enable();
        return ok;
    }

    // ---- configuration (PE-gated) -------------------------------------------------
    /// TIMINGR and CR1's configuring bits in two stores, the enables and PE
    /// kept at zero. False, nothing written, with PE set or a configuration
    /// the chapter refuses.
    static bool configure(const I2cConfig& c) {
        if (enabled() || !i2c_config_valid(c)) {
            return false;
        }
        regs().TIMINGR = i2c_timingr(c.timing);
        regs().CR1 = i2c_cr1(c);
        return true;
    }
    static bool timing(const I2cTiming& t) {
        if (enabled() || !i2c_timing_valid(t)) {
            return false;
        }
        regs().TIMINGR = i2c_timingr(t);
        return true;
    }
    static I2cTiming timing() { return i2c_timing_of(regs().TIMINGR); }
    static uint32_t timing_reg() { return regs().TIMINGR; }
    static bool filters(const I2cFilters& f) {
        if (enabled() || !i2c_filters_valid(f)) {
            return false;
        }
        uint32_t v = regs().CR1 & ~(I2C_CR1_ANFOFF | I2C_CR1_DNF_Msk);
        v |= static_cast<uint32_t>(f.digital & 0xFu) << I2C_CR1_DNF_Pos;
        if (!f.analog) {
            v |= I2C_CR1_ANFOFF;
        }
        regs().CR1 = v;
        return true;
    }
    static I2cFilters filters() {
        const uint32_t v = regs().CR1;
        return I2cFilters{(v & I2C_CR1_ANFOFF) == 0u,
                          static_cast<uint8_t>((v & I2C_CR1_DNF_Msk) >> I2C_CR1_DNF_Pos)};
    }
    static bool no_stretch(bool on) {
        if (enabled()) {
            return false;
        }
        bit(I2C_CR1_NOSTRETCH, on);
        return true;
    }
    static bool no_stretch() { return (regs().CR1 & I2C_CR1_NOSTRETCH) != 0u; }

    // ---- configuration (not PE-gated) ----------------------------------------------
    /// SBC: 53.4.8 allows it with PE clear, the target not addressed, or at
    /// ADDR; refused with NOSTRETCH set (its caution).
    static bool byte_control(bool on) {
        if (on && no_stretch()) {
            return false;
        }
        bit(I2C_CR1_SBC, on);
        return true;
    }
    static bool byte_control() { return (regs().CR1 & I2C_CR1_SBC) != 0u; }
    static void general_call(bool on) { bit(I2C_CR1_GCEN, on); }
    static bool general_call() { return (regs().CR1 & I2C_CR1_GCEN) != 0u; }
    /// FMP (53.9.1): the 20 mA drive on the pads this instance uses.
    static void fast_plus(bool on) { bit(I2C_CR1_FMP, on); }
    static bool fast_plus() { return (regs().CR1 & I2C_CR1_FMP) != 0u; }
    /// ADDRACLR and STOPFACLR (53.9.1): ADDR, STOPF kept clear by hardware.
    static void auto_clear(bool addr, bool stop) {
        uint32_t v = regs().CR1 & ~(I2C_CR1_ADDRACLR | I2C_CR1_STOPFACLR);
        if (addr) {
            v |= I2C_CR1_ADDRACLR;
        }
        if (stop) {
            v |= I2C_CR1_STOPFACLR;
        }
        regs().CR1 = v;
    }
    static bool addr_auto_clear() { return (regs().CR1 & I2C_CR1_ADDRACLR) != 0u; }
    static bool stop_auto_clear() { return (regs().CR1 & I2C_CR1_STOPFACLR) != 0u; }
    /// WUPEN. The silicon takes it only with DNF = 0000 (53.9.1), and the
    /// chapter wants stretching and the HSI or CSI kernel (53.4.16): false,
    /// nothing written, when any of the three is not so.
    static bool wake_from_stop(bool on) {
        if (on) {
            const uint8_t k = kernel_clock();
            if ((regs().CR1 & I2C_CR1_DNF_Msk) != 0u || no_stretch() ||
                (k != static_cast<uint8_t>(I2cClock::hsi) && k != static_cast<uint8_t>(I2cClock::csi))) {
                return false;
            }
        }
        bit(I2C_CR1_WUPEN, on);
        return on == ((regs().CR1 & I2C_CR1_WUPEN) != 0u);
    }
    static bool wake_from_stop() { return (regs().CR1 & I2C_CR1_WUPEN) != 0u; }

    // ---- own addresses (53.9.3, 53.9.4) --------------------------------------------
    /// OAR1 and OAR2, each written disabled first (its fields are writable
    /// only with its enable clear), then enabled as asked.
    static bool addresses(const I2cAddressConfig& c) {
        if (!i2c_address_config_valid(c)) {
            return false;
        }
        regs().OAR1 = 0u;
        regs().OAR2 = 0u;
        uint32_t o1 = c.mode == I2cAddressMode::ten_bit
                          ? ((static_cast<uint32_t>(c.own) & I2C_OAR1_OA1_Msk) | I2C_OAR1_OA1MODE)
                          : (static_cast<uint32_t>(c.own & 0x7Fu) << 1);
        regs().OAR1 = o1;
        if (c.enable) {
            regs().OAR1 = o1 | I2C_OAR1_OA1EN;
        }
        const uint32_t o2 = (static_cast<uint32_t>(c.second & 0x7Fu) << 1) |
                            (static_cast<uint32_t>(c.second_mask) << I2C_OAR2_OA2MSK_Pos);
        regs().OAR2 = o2;
        if (c.second_enable) {
            regs().OAR2 = o2 | I2C_OAR2_OA2EN;
        }
        return true;
    }
    static uint32_t oar1() { return regs().OAR1; }
    static uint32_t oar2() { return regs().OAR2; }
    /// Whether the block is configured as a target: an own address enabled
    /// (OA1EN, OA2EN) or the general call answered (GCEN) - the three bits
    /// a controller leaves at their reset value of zero (53.9.1, 53.9.3,
    /// 53.9.4), so the one way a host and a client on one instance are told
    /// apart.
    static bool holds_target() {
        return (regs().OAR1 & I2C_OAR1_OA1EN) != 0u || (regs().OAR2 & I2C_OAR2_OA2EN) != 0u ||
               (regs().CR1 & I2C_CR1_GCEN) != 0u;
    }
    static uint8_t own_address() { return static_cast<uint8_t>((regs().OAR1 >> 1) & 0x7Fu); }

    // ---- the controller's transfer (53.4.9, 53.9.2) ----------------------------------
    /// The CR2 word for one transfer, nullopt when the chapter refuses it:
    /// nothing of CR2 moves while START stands (53.9.2's notes), an address
    /// must fit its mode, and AUTOEND has no effect under RELOAD (53.4.7's
    /// caution) so the pair is a caller's mistake.
    [[gnu::always_inline]] static std::optional<uint32_t> cr2_word(uint16_t addr, bool read, uint8_t nbytes,
                                                                   bool auto_end, bool reload = false,
                                                                   I2cAddressMode mode = I2cAddressMode::seven_bit,
                                                                   bool head10_read_only = false) {
        if ((regs().CR2 & I2C_CR2_START) != 0u) {
            return {};
        }
        if (!i2c_address_valid(addr, mode) || (reload && auto_end)) {
            return {};
        }
        uint32_t v = mode == I2cAddressMode::ten_bit ? (static_cast<uint32_t>(addr) & I2C_CR2_SADD_Msk)
                                                     : (static_cast<uint32_t>(addr & 0x7Fu) << 1);
        if (mode == I2cAddressMode::ten_bit) {
            v |= I2C_CR2_ADD10;
            if (head10_read_only) {
                v |= I2C_CR2_HEAD10R;
            }
        }
        if (read) {
            v |= I2C_CR2_RD_WRN;
        }
        v |= static_cast<uint32_t>(nbytes) << I2C_CR2_NBYTES_Pos;
        if (auto_end) {
            v |= I2C_CR2_AUTOEND;
        }
        if (reload) {
            v |= I2C_CR2_RELOAD;
        }
        return v;
    }
    /// The word without START, for a caller that launches later.
    static bool transfer(uint16_t addr, bool read, uint8_t nbytes, bool auto_end, bool reload = false,
                         I2cAddressMode mode = I2cAddressMode::seven_bit, bool head10_read_only = false) {
        const auto v = cr2_word(addr, read, nbytes, auto_end, reload, mode, head10_read_only);
        if (!v) {
            return false;
        }
        regs().CR2 = *v;
        return true;
    }
    /// The same word with START in ONE store: the only correct repeated
    /// START. At TC the transfer is complete and unterminated (53.4.7), and
    /// a store raising AUTOEND before START would ask for its end (53.9.2:
    /// AUTOEND sends a STOP once NBYTES are transferred, and they are).
    [[gnu::always_inline]] static bool transfer_now(uint16_t addr, bool read, uint8_t nbytes, bool auto_end,
                                                    bool reload = false,
                                                    I2cAddressMode mode = I2cAddressMode::seven_bit,
                                                    bool head10_read_only = false) {
        const auto v = cr2_word(addr, read, nbytes, auto_end, reload, mode, head10_read_only);
        if (!v) {
            return false;
        }
        regs().CR2 = *v | I2C_CR2_START;
        return true;
    }
    static void start() { regs().CR2 = regs().CR2 | I2C_CR2_START; }
    static bool starting() { return (regs().CR2 & I2C_CR2_START) != 0u; }
    static void stop() { regs().CR2 = regs().CR2 | I2C_CR2_STOP; }
    /// A controller transfer's end moved to its next byte: NBYTES 1 with
    /// AUTOEND and STOP in one CR2 store, RELOAD and START cleared, the
    /// address and the direction kept. Legal once START has cleared (53.9.2:
    /// NBYTES may not change while START is set). In a read the byte then
    /// received is the last: NACKed and followed by the STOP (53.9.2's NACK
    /// bit, "automatically generated after last byte preceding STOP").
    static void end_after_next_byte() {
        regs().CR2 = (regs().CR2 & ~(I2C_CR2_NBYTES_Msk | I2C_CR2_RELOAD | I2C_CR2_START)) |
                     (uint32_t{1} << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_STOP;
    }
    /// NBYTES rewritten (with RELOAD and AUTOEND): what clears TCR (53.4.7).
    static bool reload(uint8_t nbytes, bool more, bool auto_end) {
        if (nbytes == 0u || (more && auto_end)) {
            return false;
        }
        uint32_t v = regs().CR2 & ~(I2C_CR2_NBYTES_Msk | I2C_CR2_RELOAD | I2C_CR2_AUTOEND);
        v |= static_cast<uint32_t>(nbytes) << I2C_CR2_NBYTES_Pos;
        if (more) {
            v |= I2C_CR2_RELOAD;
        }
        if (auto_end) {
            v |= I2C_CR2_AUTOEND;
        }
        regs().CR2 = v;
        return true;
    }
    static uint8_t nbytes() { return static_cast<uint8_t>((regs().CR2 & I2C_CR2_NBYTES_Msk) >> I2C_CR2_NBYTES_Pos); }
    static uint32_t cr2() { return regs().CR2; }
    /// CR2.NACK (target mode): a NACK after the byte being received.
    static void nack_next(bool on) {
        if (on) {
            regs().CR2 = regs().CR2 | I2C_CR2_NACK;
        }
    }
    /// CR2.PECBYTE: refused under RELOAD, where it has no effect (53.9.2).
    static bool pec_byte(bool on) {
        if (on && (regs().CR2 & I2C_CR2_RELOAD) != 0u) {
            return false;
        }
        if (on) {
            regs().CR2 = regs().CR2 | I2C_CR2_PECBYTE;
        }
        return true;
    }
    static uint8_t pec() { return static_cast<uint8_t>(regs().PECR & I2C_PECR_PEC_Msk); }

    // ---- data -----------------------------------------------------------------------
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().RXDR); }
    [[gnu::always_inline]] static void data(uint8_t v) { regs().TXDR = v; }
    /// TXE written to one: TXDR flushed (53.9.7).
    [[gnu::always_inline]] static void flush_tx() { regs().ISR = I2C_ISR_TXE; }
    /// TXIS written to one, which the silicon takes with NOSTRETCH set
    /// alone (53.9.7): a TXIS event for a NOSTRETCH target's first byte.
    static void raise_txis() { regs().ISR = I2C_ISR_TXIS | I2C_ISR_TXE; }

    // ---- flags and enables -----------------------------------------------------------
    [[gnu::always_inline]] static uint32_t flags() { return regs().ISR; }
    static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    [[gnu::always_inline]] static void clear(uint32_t icr_mask) { regs().ICR = icr_mask; }
    [[gnu::always_inline]] static bool busy() { return (regs().ISR & I2C_ISR_BUSY) != 0u; }
    static bool host_reads() { return (regs().ISR & I2C_ISR_DIR) != 0u; }
    /// ADDCODE: the matched address, 7-bit (in 10-bit mode the header and
    /// the address's two MSBs, 53.9.7).
    static uint8_t matched_address() { return static_cast<uint8_t>((regs().ISR & I2C_ISR_ADDCODE_Msk) >> I2C_ISR_ADDCODE_Pos); }
    static void interrupt(uint32_t mask, bool on) {
        regs().CR1 = on ? (regs().CR1 | (mask & I2cInterrupt::all)) : (regs().CR1 & ~(mask & I2cInterrupt::all));
    }
    static uint32_t interrupts() { return regs().CR1 & I2cInterrupt::all; }
    /// The seven interrupt enables and the two DMA enables as one word in
    /// one store, every one of the nine not named going down; none is gated
    /// by PE (53.9.1), and the rest of CR1 is kept as it reads.
    [[gnu::always_inline]] static void enables(uint32_t word) {
        constexpr uint32_t mine = I2cInterrupt::all | I2cDmaEnable::both;
        regs().CR1 = (regs().CR1 & ~mine) | (word & mine);
    }
    /// The event line's pending status: the flags whose enables are up.
    /// TXIE, RXIE, ADDRIE, NACKIE, STOPIE and TCIE sit at the positions of
    /// the flags they gate (53.9.1, 53.9.7), and TCIE also gates TCR one bit
    /// up, so the enables are the mask.
    [[gnu::always_inline]] static uint32_t pending_events() {
        constexpr uint32_t in_place =
            I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_TCIE;
        static_assert(in_place == (I2C_ISR_TXIS | I2C_ISR_RXNE | I2C_ISR_ADDR | I2C_ISR_NACKF | I2C_ISR_STOPF |
                                   I2C_ISR_TC),
                      "the six enables sit where their flags sit (53.9.1, 53.9.7)");
        static_assert((I2C_CR1_TCIE << 1) == I2C_ISR_TCR, "TCR sits one above TC");
        const uint32_t en = regs().CR1;
        const uint32_t st = regs().ISR;
        return st & ((en & in_place) | ((en & I2C_CR1_TCIE) << 1));
    }
    /// The error line's pending status: the six errors while ERRIE is up.
    [[gnu::always_inline]] static uint32_t pending_errors() {
        return (regs().CR1 & I2C_CR1_ERRIE) != 0u ? (regs().ISR & I2cFlag::errors) : 0u;
    }

    // ---- DMA (53.7) -------------------------------------------------------------------
    static void dma_transmit(bool on) { bit(I2C_CR1_TXDMAEN, on); }
    static void dma_receive(bool on) { bit(I2C_CR1_RXDMAEN, on); }
    static bool dma_transmit() { return (regs().CR1 & I2C_CR1_TXDMAEN) != 0u; }
    static bool dma_receive() { return (regs().CR1 & I2C_CR1_RXDMAEN) != 0u; }

    // ---- SMBus time-outs (53.9.6) --------------------------------------------------------
    /// TIMEOUTR whole: TIMEOUTA with TIDLE and its enable, TIMEOUTB with its
    /// enable. The fields are written with both enables down first (each is
    /// writable only with its enable clear), then the enables.
    static bool timeouts(uint16_t code_a, bool idle, bool enable_a, uint16_t code_b, bool enable_b) {
        if (code_a > 0xFFFu || code_b > 0xFFFu) {
            return false;
        }
        const uint32_t fields = (static_cast<uint32_t>(code_a) << I2C_TIMEOUTR_TIMEOUTA_Pos) |
                                (idle ? I2C_TIMEOUTR_TIDLE : 0u) |
                                (static_cast<uint32_t>(code_b) << I2C_TIMEOUTR_TIMEOUTB_Pos);
        regs().TIMEOUTR = 0u;
        regs().TIMEOUTR = fields;
        regs().TIMEOUTR = fields | (enable_a ? I2C_TIMEOUTR_TIMOUTEN : 0u) | (enable_b ? I2C_TIMEOUTR_TEXTEN : 0u);
        return true;
    }
    static uint32_t timeouts() { return regs().TIMEOUTR; }

    /// Everything given back: the block disabled and its clock gated, no
    /// reset pulse (the next init() starts from one).
    static void release() {
        (void)disable();
        regs().CR1 = 0u;
        bus_clock(false);
    }

private:
    static void bit(uint32_t mask, bool on) { regs().CR1 = on ? (regs().CR1 | mask) : (regs().CR1 & ~mask); }
};

template <typename Tx, typename Rx>
constexpr bool i2c_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

/// A GPDMA transfer error mid-tenure, or the receive channel found short
/// at STOPF, as a BusDone status: the code after i2c_bus.hpp's four wire
/// codes, as every stratum whose host has engines defines it.
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/// The kernel clock's rate under the clock task of type C for instance n:
/// the instance's PCLK, the HSI at the rate the task gives HSIDIV, the
/// CSI's 4 MHz, or the PLL output code 01 names at the rate the type
/// states for it (0 where the type does not run it). Under a DynamicClock
/// the PCLK is no constant (0 here).
template <typename C>
constexpr uint32_t i2c_kernel_hz(uint8_t n, I2cClock k) {
    switch (k) {
        case I2cClock::hsi: return hsi_undivided_hz >> C::hsidiv;
        case I2cClock::csi: return csi_hz;
        case I2cClock::pll3_r: return pll_output_hz<C>(i2c_pll_output);
        default:
            if constexpr (C::is_static) {
                return i2c_bus_clock(n).bus == UsartBus::apb3 ? C::pclk3_hz : C::pclk1_hz;
            } else {
                return 0u;   // moves with a DynamicClock's rate: the task's commit() learns it
            }
    }
}

// =============================================================================
// The host task
// =============================================================================

/**
 * I2cHost<n, pins, TxEngine, RxEngine>
 *
 * The transfer task util/i2c_bus.hpp drives (which owns arbitration, the
 * pending FIFO, replies and the per-bus timeout). This task owns the wire:
 * the address phase, the repeated START of a write-then-read, the byte pump
 * and the status vocabulary. The descriptor is every target's - {addr, tx,
 * tx_len, rx, rx_len, reply, speed} - and `engine` after them. One request
 * is one tenure:
 *
 *   write            tx set, rx_len 0    S addr+W data... P
 *   read             tx_len 0, rx set    S addr+R data... P
 *   write-then-read  both                S addr+W tx... Sr addr+R rx... P
 *   probe            both empty          S addr+W P
 *
 * Always asynchronous when the wire moves: start() returns false and a
 * TransferDone follows from a vector.
 *
 * THE STATE MACHINE IS 53.4.9's and the flags do most of it. A write half
 * that a read half follows runs with AUTOEND = 0, so TC rises with SCL
 * stretched and START set there is the repeated START (53.9.2); every
 * other shape runs with AUTOEND = 1 and the hardware sends the STOP. The
 * completion edge is STOPF in every shape, the NACKs included: under
 * AUTOEND a NACK makes the controller send a STOP by itself (53.4.9's
 * controller transmitter: when a NACK is received, TXIS is not set and a
 * STOP is sent automatically), so one exit path serves the whole
 * vocabulary.
 *
 * WHAT THE CHAPTER OFFERS AROUND THE BYTE, AND WHAT THIS HOST TAKES. The
 * block has one TXDR and one RXDR (53.9.10, 53.9.11) and no FIFO, so the
 * pump is one interrupt a data byte; the byte counter and AUTOEND frame the
 * tenure, so the frame costs no interrupt but the STOP's. Around the byte:
 *   - THE FIRST BYTE PRELOADED, under either mechanism. TXDR takes a write
 *     only with TXE set (53.9.11) and moves to the shifter at the address's
 *     acknowledge (53.4.7), so start() flushes TXDR and writes a write
 *     half's first byte before the START: the TXIS that would have asked
 *     for it never rises, a write of one takes no data interrupt and
 *     starts no channel. 53.4.9 counts NBYTES TXIS events in a transfer,
 *     which holds for a TXDR empty at the START; with the preload the
 *     count is NBYTES - 1 (letter k of docs/stm32h5/i2c.md counts 31 for
 *     a write of 32). The store also takes
 *     down a TXIS a failed tenure left standing, before TXIE or TXDMAEN are
 *     up. ES0565 lists no transmit stall on this part, so the preload is
 *     taken for its cost alone.
 *   - THE LAST BYTE READ AT THE STOP. RXIE goes down once the second-to-
 *     last byte is taken; the last one, which the controller NACKs and
 *     follows with the STOP under AUTOEND (53.9.2's NACK note), waits in
 *     RXDR for the STOPF entry, which reads it first.
 *   - THE NACK READ AT THE STOP. NACKIE stays down: the STOP after every
 *     NACK is the tenure's edge anyway, and that entry reads NACKF.
 * So a write of N bytes takes N interrupts (N - 1 TXIS and STOPF), a read of
 * N takes N, a write of M then a read of N takes M + N (M - 1 TXIS, TC,
 * N - 1 RXNE, STOPF), a register read of one byte two (TC and STOPF), a
 * probe one.
 * The vendor's library (HAL v1.7.0, HAL_I2C_Master_Transmit_IT) arms NACKIE
 * and loads no byte before the START: N + 1 entries a write, N + 1 a read,
 * a NACK an entry of its own; its DMA path ends a write in two (the
 * channel's completion, then STOPF), where this host's engines end it in
 * STOPF alone.
 *
 * THE VOCABULARY, produced on the wire and read at STOPF:
 *   i2c_nack_addr   NACKF with nothing of the half's data gone out: a read
 *                   half's always (a controller receiver is never NACKed
 *                   on data), a write half's when the preload never left
 *                   TXDR (TXE clear) and nothing followed it (no TXIS
 *                   served; under `dma` the transmit channel never asked)
 *   i2c_nack_data   NACKF after a data byte went to the shifter
 *   i2c_arb_lost    ARLO, on the error line: the silicon has released the
 *                   bus and switched to target mode (53.4.17), no STOP is
 *                   ours and no STOPF comes
 *   i2c_bus_error   start()'s synchronous answer for a START still standing
 *   i2c_dma_fault   a GPDMA channel reported an error mid-tenure (the
 *                   tenure ended on the wire, completing at STOPF), or the
 *                   receive channel stood short of the read at STOPF
 *
 * THE ENABLES ARE THE TENURE'S, ONE STORE EACH WAY: start() writes the
 * interrupt and DMA enables the tenure's shape asks for in a single CR1
 * store (I2c<n>::enables()), finish() puts them back to ERRIE alone.
 *
 * THE TWO OPTIONAL ENGINE SLOTS default to NoDmaEngine and every DMA branch
 * folds away under `if constexpr`. With engines named, the data may ride
 * the GPDMA - the transmit channel feeds TXDR on TXIS, the receive channel
 * empties RXDR on RXNE (53.7.1, 53.7.2) - while the address, the repeated
 * START and the end stay on the interrupt (53.7.1: the address "cannot be
 * transferred with DMA"). The program names the mechanism per Request
 * (util/i2c_bus.hpp): `interrupt`, the default, puts both halves on the
 * pump; `dma` puts every half the engines can carry on them at any length,
 * neither 53.7.1 nor 53.7.2 naming a minimum. A write half's first byte is
 * the preload's, so its channel carries the rest; a half with no buffer
 * stays on the pump. `dma` with no engines bound is refused, i2c_rejected
 * with nothing on the wire. Both engines are armed for their errors alone
 * (DmaIrq::error_only): STOPF is the edge, so a tenure costs the I2C's
 * interrupts and no GPDMA one. At STOPF a write's channel has written every
 * byte of the half into TXDR (the counter reached NBYTES), and a read's
 * channel is asked one load (RxEngine::idle(): its block completes, EN
 * falling, when the last byte is in memory, 16.8.9); a channel still running
 * there takes settle_late_read(). Both engines arm at `low_weight_high`,
 * the level of a channel that only slows when starved (docs/design/dma.md):
 * the receive one too, because a byte its channel has not taken leaves RXNE
 * up and the next one waits in the shifter with SCL stretched (53.4.7) - a
 * starved channel slows the bus over every byte but the read's last. That
 * one has no next byte to stretch for: the wire is over when STOPF comes,
 * and the STOPF entry settles it (settle_late_read(): the byte read by hand,
 * or i2c_dma_fault when the channel stays starved past its bound, never a
 * short buffer under i2c_ok).
 *
 * The GPDMA needs no init() of its own: an engine's arm() opens its gate.
 *
 * A CLOCK SWITCH: TIMINGR is solved against the kernel clock, so a host on
 * the PCLK is re-solved by commit() and one on the HSI or CSI is not. The
 * bus must be idle, which the bus active object knows and this task cannot.
 */
template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
class I2cHost {
    using S = I2c<n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine from "
                  "stm32h5/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read tenure needs "
                  "both directions inside one tenure");
    static_assert(i2c_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different GPDMA channels");
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>>());
    static_assert(i2c_pins_valid(n, pins),
                  "brio I2cHost: these pads are not this I2C's - SCL, SDA and an SMBA when named must be bonded pads whose "
                  "AF carries I2Cn's signal (DS14258 tables 15 and 16, DS14540 tables 14 and 15), and no two may be one pin");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;
    using SmbaPin = Pin<i2c_pin_named(pins.smba) ? pins.smba.port : pins.scl.port,
                        i2c_pin_named(pins.smba) ? pins.smba.pin : pins.scl.pin>;

public:
    I2cHost() = delete;

    using Resource = S;

    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. A foreign START taken
    /// between start()'s read of BUSY and the START this host sets parks
    /// that START behind the other tenure, BUSY standing, until a STOP
    /// (docs/design/i2c-bus.md, "The per-bus timeout"'s table): a tenure
    /// that never ends leaves the request to the arbiter's timeout.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr I2cPins pin_pads = pins;
    /// Are DMA engines bound (both slots name one)? `dma` on a host where
    /// this is false is answered i2c_rejected by start().
    static constexpr bool has_dma = TxEngine::present;
    /// Loads of the receive channel's state the STOPF entry gives a beat
    /// already under way (settle_late_read()). A beat in flight is one read
    /// of RXDR and one write into memory, re-arbitrated after each (16.4.11);
    /// a load and a branch are at least 4 cycles from the flash's cache, so
    /// 64 turns are at least 256 core cycles. Against them, an estimate: the
    /// longest burst brio's engines issue is sixteen bytes (half the FIFO of
    /// channels 4 to 7, stm32h5/dma.hpp's copy engine), four word beats at
    /// about two cycles each into SRAM (the copy's 1.99 bytes a cycle over
    /// one port, docs/stm32h5/dma.md), so the other fifteen channels each
    /// ahead of the beat once hold it some 15 x 8 = 120 cycles. The estimate
    /// is not enforced: a channel starved longer (longer bursts, a channel
    /// ahead more than once) answers i2c_dma_fault, never a short buffer
    /// under i2c_ok, and late_reads() counts how often a read was late.
    static constexpr uint32_t late_beat_turns = 64;

    /// One bus tenure, in the shape every target's I2cHost takes. The two
    /// buffers are loans: the requester keeps them valid, and the tx bytes
    /// unchanged, until the reply lands.
    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (i2c_address_in_range), any other answered i2c_rejected by
        /// start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START (may be null when tx_len is 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START land.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cSpeed speed = I2cSpeed::standard_100k;
        /// Which mechanism moves the data halves (util/i2c_bus.hpp): the
        /// interrupt by default, the engines at any length under `dma` (a
        /// write's first byte preloaded by start(), a half with no buffer
        /// left on the interrupt); `dma` on a host with no engines is
        /// answered i2c_rejected. In the padding after `speed`.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 28u, "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------------

    /**
     * Bring the instance up as a bus host. Main context, after the clock
     * task's init(); it leaves both NVIC lines enabled with ERRIE alone
     * armed, the pads open drain in their alternate function.
     *
     * `kernel` is the clock TIMINGR is solved against: the HSI by default
     * (through HSIDIV, which every clock task leaves at 32 MHz but one
     * that runs the core from the HSI, ClockSource::hsi, where it gives
     * the core's 64, 32, 16 or 8 MHz; the bus rate stays independent of a
     * PLL's, and it is a clock the wake from Stop accepts), the instance's
     * PCLK (the finest resolution: 4 ns at 250 MHz), PLL3's R output
     * (PLL2's on the H543/H553), which the Clock type must run
     * (PllOutputs), or the CSI (4 MHz, turned on here and waited for: the
     * Sm floor of ES0565 2.14.1, so Sm alone is reachable on it). A CSI
     * turned on here comes back after a Stop with the clock task's
     * restore(); a later Clock::init() turns it off unless its type uses
     * it, and this host is then to be initialized again, as every driver is.
     *
     * `bus` is the bus's edges and measured tSYNC (I2cBusTiming); nullopt
     * means the standard's limits and the floor, each speed a ceiling.
     *
     * The three speeds' TIMINGR values are resolved here (and at
     * commit()); Fm or Fm+ when the kernel clock cannot produce it is
     * marked unreachable, and a Request naming it is answered i2c_rejected
     * (speed_ok() says which). Sm is the Request's default speed, so a
     * kernel clock that cannot produce Sm is refused here, where the choice
     * is made, rather than at every request that leaves `speed` alone: the
     * PCLK above about 205 MHz cannot produce it against the standard's
     * worst rise time (Sm's setup condition, 1250 ns of tSCLDEL, against
     * the field's 16 x 16 kernel periods: the static_asserts at the bottom
     * of this file), and a `bus` that states its edges gets it. False when
     * Sm is not reachable, the kernel code is not offered, the Clock type
     * does not run the PLL output the code names, or the CSI does not
     * start.
     */
    template <typename Clock>
    static bool init(Clock clock, I2cClock kernel = I2cClock::hsi, const I2cFilters& f = {},
                     std::optional<I2cBusTiming> bus = {}) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it among its "
                      "Users: its TIMINGR table would go stale on a clock change");
        wait_ = &delay_bound<Clock>;                     // unstick()'s half bits, on this clock's own record
        st_.fall_per_us = delay_fall_per_us<Clock>();   // judge_wire()'s floor through a crystal's fall
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        if (!i2c_clock_valid(kernel)) {
            return false;
        }
        if (kernel == I2cClock::pll3_r) {
            constexpr uint32_t pll_hz = pll_output_hz<Clock>(i2c_pll_output);
            if (pll_hz == 0u) {
                return false;   // the Clock type does not run this PLL output
            }
            st_.ker_hz = pll_hz;
        }
        if (kernel == I2cClock::csi) {
            Rcc::csi_enable(true);
            if (!Rcc::csi_wait_ready()) {
                return false;
            }
        }
        st_.filters = f;
        st_.bus = bus;
        st_.kernel = kernel;
        S::bus_clock(true);
        S::reset();
        (void)S::kernel_clock(kernel);
        resolve(apb_hz(clock, S::apb()));
        if (!st_.valid[static_cast<uint8_t>(I2cSpeed::standard_100k)]) {
            return false;   // Sm, every Request's default speed, not reachable here
        }
        st_.applied = I2cSpeed::standard_100k;
        I2cConfig c{};
        c.timing = st_.table[static_cast<uint8_t>(I2cSpeed::standard_100k)];
        c.filters = f;
        if (!S::configure(c)) {
            return false;
        }
        S::enable();
        if constexpr (has_dma) {
            arm_engines();
        }
        // The pads go to the peripheral last, open drain: the pull-ups own
        // the idle level and a push-pull driver would fight them.
        SclPin::function(pins.scl.function, pad_config());
        SdaPin::function(pins.sda.function, pad_config());
        st_.status = i2c_ok;
        st_.phase = Phase::idle;
        st_.berr = 0;
        st_.late = 0;
        S::enables(idle_enables);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return true;
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock
    /// lists. What a rate moves is the core rate the time-outs count in and,
    /// on the PCLK kernel alone, the kernel rate and with it the three speeds' TIMINGR
    /// values. A host on the HSI, the CSI or PLL3's R keeps its kernel
    /// through every switch - HSIDIV and PLL3 do not move under a
    /// DynamicClock (stm32h5/clock.hpp, the pack's rules) - so its commit()
    /// writes no register and cycles no PE.
    ///
    /// serves() is true for every rate: a speed the new rate cannot make
    /// is marked unreachable and refused per request afterwards
    /// (speed_ok()), Sm included - a new rate is not refused the way
    /// init() refuses one. prepare() answers busy while a tenure is in
    /// flight and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; ready also for a host
    /// that does not hold the block (holds_block(): never brought up,
    /// released, or the instance an I2cClient's), whose commit() and
    /// fail_over() touch neither the block nor a figure.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        if (!holds_block()) {
            return ClockReady::ready;
        }
        return !idle() ? ClockReady::busy : ClockReady::ready;
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed
    /// its requester the answer clock_lost_status, told once by
    /// clock_lost(); then commit(), which now finds the bus idle. Main
    /// context; recover()'s own bounded waits.
    static bool fail_over(uint32_t hz) {
        if (!holds_block()) {
            return true;   // not running: nothing to cut, nothing to follow
        }
        bool cut = false;
        {
            // The decision under the mask, the work after it: a completion
            // that lands once the engine's state reads idle is no completion
            // (the vector tests that state before it ends a transfer), so
            // the transfer gets one answer, clock_lost_status, never two.
            InterruptGuard guard;
            cut = !idle();
            if (cut) {
                st_.phase = Phase::idle;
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
    /// The clock has reached `hz` (every APB prescaler is 1, so the PCLK
    /// is `hz`): on the PCLK kernel the three speeds re-solved and the one
    /// in force applied again - a PE cycle, which is why the bus must be
    /// idle (prepare()'s ready); on any other kernel the core rate alone
    /// recorded. Void, as util/clock.hpp's ClockUser says; speed_ok()
    /// answers afterwards. Main context.
    static void commit(uint32_t hz) {
        if (!holds_block()) {
            return;
        }
        if (st_.kernel != I2cClock::pclk) {
            st_.pclk_hz = hz;
            st_.core_rate = delay_rate(hz);
            return;
        }
        resolve(hz);
    }

    /// init()'s solver and commit()'s on the PCLK kernel: the three speeds'
    /// TIMINGR values against the kernel rate - `hz` on the PCLK, the HSI
    /// read from HSIDIV, the CSI constant, PLL3's R as init() read it from
    /// the type - and the speed in force applied again when the block is
    /// enabled and the speed still reachable.
    static void resolve(uint32_t hz) {
        st_.pclk_hz = hz;
        if (st_.kernel != I2cClock::pll3_r) {   // a PLL output keeps the rate init() read from the type
            st_.ker_hz = st_.kernel == I2cClock::pclk ? hz : (st_.kernel == I2cClock::hsi ? Rcc::hsi_hz() : csi_hz);
        }
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto s = static_cast<I2cSpeed>(i);
            const auto t = st_.bus ? i2c_timing_for(st_.ker_hz, s, st_.filters, *st_.bus)
                                   : i2c_timing_for(st_.ker_hz, s, st_.filters);
            st_.valid[i] = t.has_value();
            st_.table[i] = t.value_or(I2cTiming{});
        }
        st_.core_rate = delay_rate(hz);
        if (st_.valid[static_cast<uint8_t>(st_.applied)] && S::enabled()) {
            const I2cSpeed keep = st_.applied;
            st_.applied = static_cast<I2cSpeed>(0xFFu);   // force apply() to act
            apply(keep);
        }
    }

    /// Can this kernel clock produce that speed at all?
    static bool speed_ok(I2cSpeed s) { return st_.valid[static_cast<uint8_t>(s)]; }
    /// What a speed runs at on this bus by the arithmetic: exact on a bus
    /// whose tSYNC init() was told, on an unmeasured one the fastest any
    /// wire makes.
    static uint32_t scl_hz(I2cSpeed s) {
        return i2c_scl_hz(st_.ker_hz, st_.table[static_cast<uint8_t>(s)], st_.filters,
                          st_.bus ? *st_.bus : i2c_bus_timing(s));
    }
    static I2cTiming timing_of(I2cSpeed s) { return st_.table[static_cast<uint8_t>(s)]; }
    /// The rate the arithmetic divides: the kernel clock.
    static uint32_t kernel_hz() { return st_.ker_hz; }
    /// The core rate the host was last given (init(), commit()).
    static uint32_t reference_hz() { return st_.pclk_hz; }

    /// The Fm+ drive (I2C_CR1.FMP, 53.9.1): the pads' 20 mA sink. DS14258
    /// table 59 holds a pad's VOL at 0.4 V up to 8 mA (from 2.7 V) and an
    /// FT_f pad's with the Fm+ drive up to 20 mA (from 2.3 V), so a bus
    /// needs it when its pull-ups draw more than 8 mA at 0.4 V - under
    /// about 360 Ohm at 3.3 V, the pull-ups a heavily loaded bus needs to
    /// meet Fm+'s 120 ns rise. A bus of lighter pull-ups runs Fm+ without
    /// it (docs/stm32h5/i2c.md, letter g). The program's to raise; not
    /// gated by PE. On a pad pair without the Fm+ structure (an STM32H523's
    /// PB3, PB4, PB12, PD6 or PD7) the drive does not exist: the call
    /// leaves FMP clear, and fast_plus_drive() reads false after it.
    static void fast_plus_drive(bool on) { S::fast_plus(on && fast_plus_drive_offered); }
    static bool fast_plus_drive() { return S::fast_plus(); }
    /// Whether both lines sit on pads with the 20 mA drive (DS14258 and
    /// DS14540's table of pads, i2c_pad_fm_plus()).
    static constexpr bool fast_plus_drive_offered =
        i2c_pad_fm_plus(pins.scl.port, pins.scl.pin) && i2c_pad_fm_plus(pins.sda.port, pins.sda.pin);

    /// Between tenures. The arbiter serializes; this is for suites.
    static bool idle() { return st_.phase == Phase::idle; }
    /// ES0565 2.14.2's spurious BERRs swept since init(): a counter.
    static uint16_t spurious_bus_errors() { return st_.berr; }
    /// Reads whose receive channel was still running at the STOPF entry
    /// since init() (settle_late_read()): a counter, so a bench can say how
    /// often a load above the channel makes it late.
    static uint16_t late_reads() { return st_.late; }

    /// Hand the SMBA pad to the peripheral, for a program that has put the
    /// resource in SMBus alert mode; the host's tenures never use it.
    static void claim_smba_pad(bool on) {
        if constexpr (i2c_pin_named(pins.smba)) {
            if (on) {
                SmbaPin::function(pins.smba.function, pad_config());
            } else {
                SmbaPin::release();
            }
        } else {
            (void)on;
        }
    }

    // ---- the transfer -------------------------------------------------------------

    /// Begin one tenure (I2cBus, main context, one at a time). Returns false
    /// whenever the wire moves - a TransferDone{status()} follows from a
    /// vector - and true for what moves nothing, through status(): a speed
    /// the kernel clock cannot produce, an address outside 0x08..0x77 or
    /// `dma` with no engines (i2c_rejected); a bus BUSY with another owner's
    /// tenure (i2c_bus_busy) and a line read low on a bus the block reads
    /// free (i2c_line_held), both before anything is written (the wire's
    /// check below); and a START still standing (i2c_bus_error), which only
    /// a program's own use of the resource leaves. The Request's buffers stay loans until the reply; the other
    /// fields are copied, so the Request may go once this returns.
    static bool start(const Request& r) {
        st_.tx = r.tx;
        st_.rx = r.rx;
        st_.addr = r.addr;
        st_.tx_len = r.tx_len;
        st_.rx_len = r.rx_len;
        // One compare refuses both `dma` with no engines and a value
        // outside the enumeration.
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) || static_cast<uint8_t>(r.engine) > engine_last) {
            st_.status = i2c_rejected;
            st_.phase = Phase::idle;
            return true;
        }
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held). BUSY rises on a START on the wire and falls on a
        // STOP or with PE (53.9.7). Standing here it is judged over a bound
        // (judge_wire()): this host's own STOP still going out - a tenure a
        // transfer error ended by a STOP of its own before STOPF - falls in
        // it; another owner's tenure, behind which a START written would wait
        // for a free bus with no bound, is answered i2c_bus_busy; a BUSY no
        // tenure explains is cleared in place. BUSY clear, both pads must read
        // high (IDR, the pads left in their function): a line low on a bus the
        // block reads free - a client holding SDA, a clock held across a
        // recover()'s PE cycle, which clears BUSY - is one no START can move,
        // and a START into it is a tenure only the arbiter's timeout ends. A
        // free bus costs two loads, nothing written.
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = judge_wire();
            if (wire != i2c_ok) {
                st_.status = wire;
                st_.phase = Phase::idle;
                return true;
            }
        }
        apply(r.speed);
        st_.status = i2c_ok;
        S::clear(I2cClear::all);
        const bool opens_read = (r.tx_len == 0u && r.rx_len != 0u);
        st_.phase = opens_read ? Phase::reading : Phase::writing;
        const bool two_phase = (r.tx_len != 0u && r.rx_len != 0u);
        const uint8_t nbytes = opens_read ? r.rx_len : r.tx_len;
        // STOPF every shape's edge, ERRIE stays, TC for the write-then-read
        // alone (every other shape ends on AUTOEND's STOP and never raises it).
        uint32_t en = I2cInterrupt::stop | I2cInterrupt::error;
        if (two_phase) {
            en |= I2cInterrupt::transfer_complete;
        }
        st_.pos = 0;
        if (r.tx_len != 0u) {
            // A byte a failed tenure left in TXDR would refuse the preload
            // (53.9.11) and go out in its place.
            S::flush_tx();
            S::data(r.tx.get() != nullptr ? r.tx.get()[0] : uint8_t{0xFF});
            st_.pos = 1;
        }
        if constexpr (has_dma) {
            en |= launch_dma(r.engine);
        }
        if (r.tx_len > 1u && !(has_dma && st_.tx_dma)) {
            en |= I2cInterrupt::tx;
        }
        // The last byte of a pumped read is the STOPF entry's: a read of one
        // arms no RXIE.
        if (r.rx_len > 1u && !(has_dma && st_.rx_dma)) {
            en |= I2cInterrupt::rx;
        }
        S::enables(en);
        if (!S::transfer_now(r.addr, opens_read, nbytes, !two_phase)) {
            st_.status = i2c_bus_error;   // START stood: the peripheral is not ours
            st_.phase = Phase::idle;
            S::enables(idle_enables);
            if constexpr (has_dma) {
                engines_back();
            }
            return true;
        }
        return false;
    }

    /// The completion status, read by the glue for TransferDone.
    static uint8_t status() { return st_.status; }

    /// Both lines read high at their pads (IDR, whoever drives them): one
    /// load when the two share a port. start() asks it before a START;
    /// a program may ask it from any context.
    static bool lines_high() {
        if constexpr (pins.scl.port == pins.sda.port) {
            constexpr uint32_t both = SclPin::mask | SdaPin::mask;
            return (SclPin::P::in() & both) == both;
        } else {
            return SclPin::read() && SdaPin::read();
        }
    }

    /// The watch judge_wire() keeps over a standing BUSY: twenty half bits of
    /// standard mode (docs/design/i2c-bus.md, "A wire that is not free").
    static constexpr uint32_t watch_us = 100;
    /// The least a poll of that watch can take, read in the STM32H5's release
    /// listing: some twenty instructions - the ISR load and its test, two pad
    /// reads (each a call of Pin::read, the loop being cold), the compare, the
    /// count and the branch - three of them peripheral loads, so more than
    /// eight cycles on a core that retires one instruction a cycle at most.
    static constexpr uint32_t watch_poll_min_cycles = 8;
    /// The watch as a count of polls: at least watch_us whatever a poll costs
    /// above its minimum, counted at the faster of the core rate the last
    /// commit recorded and `fall`, the rate a crystal's failure drops the core
    /// to (cortexm/delay.hpp's delay_fall_per_us(): the HSI at the pack's
    /// HSIDIV, 11.4.10's fall, for a dynamic clock; 0 for a static one, whose
    /// failure is a panic). Between a fall and the forced commit the recorded
    /// rate is the crystal's, and a fall that lands inside the watch moves the
    /// core under it: neither can run the count out early, since the core
    /// never runs faster than the larger of the two. 100 x 250 cycles a
    /// microsecond over 8 is 3125 polls at the STM32H5's 250 MHz; the product
    /// stays under 32 bits for any rate.
    static uint32_t watch_polls(DelayRate rate, uint8_t fall) {
        // Before init() names a rate the fastest core of the family is assumed:
        // the watch then lasts longer, never shorter.
        uint32_t cpu = rate.cycles_per_us > fall ? rate.cycles_per_us : fall;
        if (cpu == 0u) {
            cpu = 250u;
        }
        return watch_us * cpu / watch_poll_min_cycles;
    }

    /**
     * BUSY standing, or a pad read low, at start(): judged over a bound with
     * both lines watched (util/i2c_bus.hpp's i2c_bus_busy and i2c_line_held).
     * With BUSY clear the pads alone answer. With BUSY standing, twenty half
     * bits of standard mode (100 us, the F1 lineage's bus_free_us) are
     * watched: BUSY falling in them - this host's own STOP landing after a
     * tenure a transfer error ended before STOPF, or a foreign tenure's STOP -
     * lets the START go, the pads read again; the lines moving, or one held
     * low, answer i2c_bus_busy (another controller's clock, or a held SDA the
     * block took for a START); the lines standing still and high for all of it
     * are a BUSY no tenure explains - a glitch read as a START, a line that
     * went low and back with no STOP - which only PE clears (53.9.7): the PE
     * cycle is taken here, in place, and the START goes. Left standing, that
     * BUSY would answer every request i2c_bus_busy, since a synchronous answer
     * arms no timeout and no recover() would come. A still, high SCL for 100 us
     * is no tenure's: SMBus calls a bus free after 50 us of it (tHIGH:MAX).
     * Cold; it writes nothing but that PE cycle.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t judge_wire() {
        const auto bits = [] { return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u); };
        if (!S::busy()) {
            return lines_high() ? i2c_ok : i2c_line_held;
        }
        const uint32_t first = bits();
        bool moved = false;
        // THE BOUND IN CORE CYCLES, no timer read (SysTick may be off: the
        // tickless platform's): a poll takes more than watch_poll_min_cycles, so
        // watch_polls() polls last at least watch_us; a poll's twenty-odd
        // instructions with three loads across the bus bridge at up to ten
        // cycles each stay under 64 cycles, so the watch lasts under eight times
        // watch_us.
        for (uint32_t polls = watch_polls(st_.core_rate, st_.fall_per_us); polls != 0u; --polls) {
            if (!S::busy()) {
                return lines_high() ? i2c_ok : i2c_line_held;
            }
            if (bits() != first) {
                moved = true;
            }
        }
        if (moved || first != 3u) {
            return i2c_bus_busy;
        }
        (void)S::cycle();
        S::clear(I2cClear::all);
        ++unwedged_;
        return i2c_ok;
    }

    /// How many times start() has cleared a BUSY standing over an idle wire
    /// (judge_wire()): a count, what a suite prints to say whether the case
    /// was reached.
    static uint16_t unwedges() { return unwedged_; }

    /// The EVENT line's body (I2Cn_EV). True when the tenure just completed.
    [[gnu::always_inline]] static bool isr() {
        const uint32_t p = S::pending_events();
        if (p == 0u) {
            return false;
        }
        if (st_.phase == Phase::idle) {
            // A flag behind an enable no tenure armed: a program's own use of
            // the resource. TC, TCR, TXIS and RXNE have no ICR bit (53.9.8):
            // RXNE is cleared by reading RXDR, and what no access may clear
            // with no tenure in flight is disarmed.
            S::clear(I2cClear::all);
            if ((S::flags() & I2C_ISR_RXNE) != 0u) {
                (void)S::data();
            }
            S::enables(idle_enables);
            return false;
        }
        // THE DATA BEFORE THE END: a byte in RXDR is cleared by reading it
        // and by nothing else. RXNE is behind RXIE only for the bytes before
        // the last, whose reading lets SCL go on (53.4.7), so no STOPF stands
        // beside one.
        if ((p & I2cFlag::rxne) != 0u) {
            // The position and the length in locals: the store through the
            // byte buffer may alias the state, and would make the compiler
            // load both again after it.
            const uint8_t v = S::data();
            const uint8_t pos = st_.pos;
            const uint8_t len = st_.rx_len;
            uint8_t* const buf = st_.rx.get();
            if (buf != nullptr && pos < len) {
                buf[pos] = v;
            }
            st_.pos = static_cast<uint8_t>(pos + 1u);
            if (pos + 2u == len) {
                S::interrupt(I2cInterrupt::rx, false);   // the last waits for STOPF
            }
            return false;
        }
        // THE END BEFORE A BYTE NOBODY WANTS: after a NACK the controller
        // sends the STOP by itself, and a late entry can find the TXIS of the
        // byte before standing beside STOPF; a store there would only be
        // flushed again.
        if ((p & I2cFlag::stop) != 0u) {
            return stopped();
        }
        if ((p & I2cFlag::txis) != 0u) {
            S::data(st_.pos < st_.tx_len && st_.tx.get() != nullptr ? st_.tx.get()[st_.pos] : uint8_t{0xFF});
            ++st_.pos;
            return false;
        }
        if ((p & I2cFlag::transfer_complete) != 0u) {
            // The write half is done and a read half follows: the repeated
            // START in one CR2 store (I2c<n>::transfer_now()).
            st_.phase = Phase::reading;
            st_.pos = 0;
            (void)S::transfer_now(st_.addr, true, st_.rx_len, true);
            return false;
        }
        // THE LAST RESORT: on a level-driven line an unexpected flag is an
        // endless handler. Left in `p` is ADDR, NACKF or TCR behind an enable
        // this host never arms, so a program armed it: the enables go down.
        // NACKF keeps standing for the STOPF entry; ADDRCF is not written,
        // since it would clear the START of the tenure that runs (53.9.8).
        S::interrupt(I2cInterrupt::addr | I2cInterrupt::nack, false);
        if ((p & I2cFlag::transfer_reload) != 0u) {
            S::interrupt(I2cInterrupt::transfer_complete, false);
        }
        return false;
    }

    /**
     * The ERROR line's body (I2Cn_ER). True when the tenure just completed.
     * A bus error does not end a tenure (ES0565 2.14.2: cleared, counted).
     * Lost arbitration ends it, the hardware having released the bus. OVR,
     * PECERR, TIMEOUT and ALERT cannot arise in a controller tenure that
     * armed no time-out and no PEC: swept. The two lines race without
     * nesting (docs/design/kernel.md): whichever runs second finds the phase
     * idle and ends nothing.
     */
    [[gnu::always_inline]] static bool error_isr() {
        const uint32_t p = S::pending_errors();
        if (p == 0u) {
            return false;
        }
        if ((p & I2cFlag::bus_error) != 0u) {
            S::clear(I2cClear::bus_error);
            st_.berr = static_cast<uint16_t>(st_.berr + 1u);
        }
        if ((p & I2cFlag::arb_lost) != 0u) {
            S::clear(I2cClear::arb_lost);
            if (st_.phase != Phase::idle) {
                S::flush_tx();   // a byte loaded ahead stays in TXDR otherwise
                return finish(i2c_arb_lost);
            }
            return false;
        }
        S::clear(I2cClear::overrun | I2cClear::pec_error | I2cClear::timeout | I2cClear::alert);
        return false;
    }

    /// The GPDMA channels' body - call from both channels' vectors.
    /// Compiles away on an engineless host. The engines are armed for their
    /// errors alone, so all this ever finds is a transfer error, and then
    /// the tenure is ended ON THE WIRE (dma_fault()): it completes
    /// i2c_dma_fault at its STOPF entry, the bus released and the target
    /// told, never before. Always false: the completion is the event
    /// line's.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint8_t tx = TxEngine::service();
            const uint8_t rx = RxEngine::service();
            if (((tx & TxEngine::flag_error) | (rx & RxEngine::flag_error)) != 0u) {
                if (st_.phase != Phase::idle) {
                    dma_fault();
                }
            }
        }
        return false;
    }

    /// The bus unstick: nine SCL pulses and a STOP by hand, open drain, the
    /// pads reclaimed for the duration. recover() fixes the peripheral, this
    /// the wire. Main context, no tenure in flight; it spins (5 us a half
    /// bit) with the two NVIC lines off. Returns the pulses a stuck client
    /// took to release SDA (0: never stuck, and then nothing is pulsed),
    /// i2c_unstick_clock_held when SCL read low before a pulse or at a
    /// release (nothing driven), i2c_unstick_short (0xFF) when SDA is still
    /// low after nine and a STOP, or i2c_unstick_untimed when a half bit
    /// could not be timed (util/i2c_bus.hpp).
    ///
    /// THE HALF BIT IS delay_us(clock, 5) on the clock init() bound
    /// (half_bit()), the wait that starts again when a crystal's failure
    /// moves the rate under it; a half bit the wait refuses - SysTick not
    /// running, the rate not settled - is answered, not spent as a pulse of
    /// no length: judged before the pads move, the answer is
    /// i2c_unstick_untimed with nothing touched. Refused once the pulses began
    /// does not happen while SysTick runs: a switch that begins under them runs
    /// to its end before this context resumes, so the rate is settled again,
    /// and five microseconds lie inside one SysTick period at every rate of
    /// this family. The answer is read all the same, and were it a refusal,
    /// the low phase SCL was in would end with the refused call,
    /// some tens of instructions (a few microseconds at 16 MHz): a pulse
    /// cut short that a client counts as a clock - then the pulses stop,
    /// both pads are released and handed back, no STOP, and the answer is
    /// the same.
    static uint8_t unstick() {
        if (!wait_(half_bit_us, false)) {
            return i2c_unstick_untimed;   // judged before anything moves
        }
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        SclPin::output(true, pad_config());
        SdaPin::output(true, pad_config());
        const uint8_t answer = unstick_wire();
        SclPin::function(pins.scl.function, pad_config());
        SdaPin::function(pins.sda.function, pad_config());
        S::clear(I2cClear::all);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return answer;
    }

    /// Back to where start() is legal - the verb a timed I2cBus calls on a
    /// tenure that never answered. Main context, the two lines off while it
    /// runs; the tenure is dropped without a TransferDone and its channels
    /// stopped. It is 53.4.6's PE cycle and nothing more, the chapter's own
    /// way out (53.4.9): the lines released, the flags cleared, the
    /// configuration kept. False when PE would not read back clear.
    static bool recover() {
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        st_.phase = Phase::idle;
        if constexpr (has_dma) {
            engines_back();
        }
        const bool ok = S::cycle();
        S::enables(idle_enables);
        S::clear(I2cClear::all);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return ok;
    }

    /// Everything given back: the lines, the engines, the block (disabled,
    /// gated) and the pads to analog. Main context, no tenure in flight.
    static void release() {
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        st_.phase = Phase::idle;   // before the channels stop, as recover() does
        if constexpr (has_dma) {
            TxEngine::stop();
            RxEngine::stop();
        }
        S::release();
        SclPin::release();
        SdaPin::release();
        if constexpr (i2c_pin_named(pins.smba)) {
            SmbaPin::release();
        }
    }

private:
    enum class Phase : uint8_t { idle, writing, reading };

    /// The block is this host's: brought up (a core rate recorded), its bus
    /// clock open (init() opens it, release() closes it) and no target
    /// configured in it (I2c<n>::holds_target(): OA1EN, OA2EN and GCEN
    /// clear, which init() never sets).
    static bool holds_block() { return st_.pclk_hz != 0u && S::bus_clock() && !S::holds_target(); }

    static constexpr PinConfig pad_config() { return {.pull = PinPull::none, .open_drain = true, .speed = pins.speed}; }

    /// unstick()'s walk of the wire, the pads already open-drain GPIO with
    /// both released, its answer returned with both released again.
    static uint8_t unstick_wire() {
        // THE CLOCK FIRST (util/i2c_bus.hpp, i2c_unstick_clock_held): both
        // pads released, half a bit for the pull-up, then SCL read - low, it
        // is held by something no pulse of ours moves, and nothing is driven.
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SclPin::read()) {
            return i2c_unstick_clock_held;
        }
        if (SdaPin::read()) {
            return 0u;   // nothing stuck: no pulse
        }
        uint8_t released_at = 0xFF;
        for (uint8_t pulses = 1; pulses <= 9u && released_at == 0xFF; ++pulses) {
            SclPin::clear();
            const bool low = half_bit();
            SclPin::set();
            if (!low || !half_bit()) {
                return i2c_unstick_untimed;   // both pads released: SDA is not ours here
            }
            if (!SclPin::read()) {   // held at a release: not ours to clock
                return i2c_unstick_clock_held;
            }
            if (SdaPin::read()) {
                released_at = pulses;
            }
        }
        // A STOP: SCL low, SDA low, SCL released, then SDA released.
        SclPin::clear();
        if (!half_bit()) {
            SclPin::set();
            return i2c_unstick_untimed;
        }
        SdaPin::clear();
        const bool low = half_bit();
        SclPin::set();
        if (!low || !half_bit()) {
            SdaPin::set();
            return i2c_unstick_untimed;
        }
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        SdaPin::set();
        if (held) {
            return i2c_unstick_clock_held;
        }
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SdaPin::read()) {
            return i2c_unstick_short;
        }
        return released_at == 0xFF ? 0u : released_at;
    }

    /// Half a standard-mode bit, unstick()'s unit: delay_us(clock, 5)
    /// through the wait init() bound - SysTick's, so a program whose SysTick
    /// does not run gets i2c_unstick_untimed and no pulse at all.
    static constexpr uint32_t half_bit_us = 5;
    static bool half_bit() { return wait_(half_bit_us, true); }

    /**
     * A channel's transfer error mid-tenure (16.4.17: the channel disabled
     * by the hardware), from dma_isr(). The controller is left where the
     * error found it: a write stretching SCL on an empty TXDR, a read
     * receiving on with no channel to empty RXDR - a byte standing in RXDR,
     * the next in the shifter, and SCL stretched once it is whole (53.4.7).
     *
     * A WRITE ends with STOP alone: with TXDR empty the controller sends the
     * STOP after the byte in flight (measured on the STM32H562RG: the peer
     * saw the preloaded byte, then the STOP).
     *
     * A READ IS ENDED BY ITS BYTE COUNTER. STOP alone does not end it while
     * NBYTES still counts: measured on the STM32H562RG, STOP with one RXDR
     * byte read away left SCL and SDA low and ISR at 0x8005 (BUSY, RXNE):
     * a byte had landed behind the one read away. So the count is
     * moved to the next byte (I2c<n>::end_after_next_byte(): NBYTES 1,
     * AUTOEND, STOP in one store, the vendor library's own abort,
     * HAL_I2C_Master_Abort_IT), and a byte standing in RXDR is read away,
     * which lets the byte in the shifter, whichever byte of the read it is,
     * complete as the last: NACKed and followed by the STOP (53.9.2). RXIE
     * stays up for the rest of the tenure, so every byte that lands after
     * this - the last one, or, where the vector came late and the counter
     * had already taken the byte in the shifter, the one more that byte
     * lets in - is read away by the event line (isr()'s RXNE branch, the
     * buffer let go and the length zeroed, so nothing is stored and the
     * enable is never dropped) and none can stretch SCL behind an unread
     * RXDR: the exit does not depend on how late the vector came. This
     * sequence is the chapter's and the vendor's, read; letter l measures
     * it.
     *
     * Either way the status is set and the phase kept: the tenure completes
     * at its STOPF entry (stopped()), the wire free and the target having
     * seen its STOP. The channels are reset and the DMA enables dropped
     * first, so no request reaches them; the requester's buffers are let
     * go; the pump's enables go down with the DMA's in one store, STOPIE and
     * ERRIE kept, and RXIE with them for a read (above). A STOPF that never comes (a target holding the wire) is
     * the per-bus timeout's, as for any tenure.
     */
    [[gnu::noinline, gnu::cold]] static void dma_fault() {
        st_.status = i2c_dma_fault;
        const bool reading = st_.phase == Phase::reading;
        S::enables(I2cInterrupt::stop | I2cInterrupt::error | (reading ? I2cInterrupt::rx : 0u));
        engines_back();
        st_.tx = {};
        st_.rx = {};
        st_.rx_len = 0;
        if (reading) {
            S::end_after_next_byte();
            if ((S::flags() & I2C_ISR_RXNE) != 0u) {
                (void)S::data();
            }
        } else {
            S::stop();
        }
    }

    /// The STOPF entry, every shape's edge. A read's last byte is settled
    /// first (the pump's waits in RXDR; a channel's is asked whether its
    /// block completed), then the NACK is read and named.
    static bool stopped() {
        const uint32_t f = S::flags();
        if constexpr (has_dma) {
            if (st_.rx_dma) {
                // A receive channel that failed on the read's last beat: the
                // controller had already NACKed that byte and sent the STOP
                // (AUTOEND), so this entry can run before the channel's
                // vector - the error is read here, one load of CxSR, or the
                // read would end i2c_ok with its last byte missing. (A
                // transmit channel cannot race so: its failed read leaves
                // TXDR empty and SCL stretched, and no STOPF comes first.)
                if ((RxEngine::service() & RxEngine::flag_error) != 0u) {
                    st_.status = i2c_dma_fault;
                } else if ((f & I2C_ISR_NACKF) == 0u && !RxEngine::idle() && !settle_late_read()) {
                    st_.status = i2c_dma_fault;
                }
            } else {
                take_pumped_last(f);
            }
        } else {
            take_pumped_last(f);
        }
        // A NACK names the tenure's end unless a channel's fault ended it.
        if ((f & I2C_ISR_NACKF) != 0u && st_.status != i2c_dma_fault) {
            st_.status = nacked_address(f) ? i2c_nack_addr : i2c_nack_data;
        }
        return finish(st_.status);
    }

    [[gnu::always_inline]] static void take_pumped_last(uint32_t f) {
        if ((f & I2C_ISR_RXNE) != 0u) {
            const uint8_t v = S::data();
            if (st_.phase == Phase::reading && st_.rx.get() != nullptr && st_.pos < st_.rx_len) {
                st_.rx.get()[st_.pos] = v;
            }
            ++st_.pos;
        }
    }

    /**
     * A receive channel still running at STOPF: channels above it hold its
     * beats, and nothing stretches SCL for the last byte. True when every
     * byte reached the buffer; the channel stopped either way.
     *
     * RXDMAEN down first (no request after this), then the bytes the
     * channel has still to read from RXDR (CxBR1.BNDT, its source count).
     * RXNE up: the last byte still stands, and goes where that count says,
     * read by hand. RXNE down with bytes unread: a beat under way, waited
     * for, or a byte gone where this host did not send it - i2c_dma_fault,
     * never i2c_ok. Then the bytes the channel did read are let drain from
     * its FIFO into memory (CxDAR, 16.8.15, what take() counts) before the
     * stop. Every wait is bounded by late_beat_turns.
     */
    [[gnu::noinline, gnu::cold]] static bool settle_late_read() {
        st_.late = static_cast<uint16_t>(st_.late + 1u);
        S::dma_receive(false);
        uint16_t unread = RxEngine::source_left();
        uint16_t want = st_.rx_len;   // the bytes the channel itself must land
        bool whole = false;
        if ((S::flags() & I2C_ISR_RXNE) != 0u) {
            const uint8_t v = S::data();
            if (unread != 0u && st_.rx.get() != nullptr) {
                st_.rx.get()[st_.rx_len - unread] = v;
            }
            whole = unread == 1u;
            want = static_cast<uint16_t>(st_.rx_len - unread);
        } else {
            for (uint32_t turns = late_beat_turns; turns != 0u && unread != 0u; --turns) {
                unread = RxEngine::source_left();
            }
            whole = unread == 0u;
        }
        uint32_t landed = RxEngine::take();
        for (uint32_t turns = late_beat_turns; turns != 0u && landed < want; --turns) {
            landed += RxEngine::take();
        }
        RxEngine::stop();
        return whole && landed >= want;
    }

    /// Was the NACK the address's? A read half's always (a controller
    /// receiver is never refused a data byte), a probe's always. A write
    /// half's when none of its data went to the shifter, which takes two
    /// facts, since the preload waiting in TXDR behind a refused address
    /// looks like the next byte waiting there behind a refused first one:
    /// TXE clear (a byte stands in TXDR, 53.9.7), and no TXIS served - the
    /// pump's position still one, or under `dma` the transmit channel's
    /// source count still at the half's length less the preload, the first
    /// read of a block waiting for the request (16.4.11).
    static bool nacked_address(uint32_t f) {
        if (st_.phase == Phase::reading || st_.tx_len == 0u) {
            return true;
        }
        if constexpr (has_dma) {
            if (st_.tx_dma) {
                return (f & I2C_ISR_TXE) == 0u && TxEngine::source_left() == st_.tx_len - 1u;
            }
        }
        return st_.pos <= 1u && (f & I2C_ISR_TXE) == 0u;
    }

    /// The one exit of every tenure: the status set, the phase idled, the
    /// enables back in one store, the channels completed or stopped, every
    /// flag swept and an unwanted byte read away.
    static bool finish(uint8_t st) {
        st_.status = st;
        st_.phase = Phase::idle;
        S::enables(idle_enables);
        if constexpr (has_dma) {
            if (st == i2c_ok) {
                if (st_.tx_dma) {
                    (void)TxEngine::complete();   // the STOP after NBYTES: every byte in TXDR
                }
                st_.tx_dma = false;
                st_.rx_dma = false;
            } else {
                engines_back();
            }
        }
        S::clear(I2cClear::all);
        if ((S::flags() & I2C_ISR_RXNE) != 0u) {
            (void)S::data();
        }
        if ((S::flags() & I2C_ISR_TXE) == 0u) {
            S::flush_tx();   // a byte a refused address or a NACK left behind
        }
        return true;
    }

    /// The tenure's channels put away: a block cut short, or one a transfer
    /// error disabled, is reset with its binding written back (16.4.17 asks
    /// the reset before the channel is enabled again), and nothing is
    /// counted - a NACK's untransmitted tail is the wire's answer.
    static void engines_back() {
        if constexpr (has_dma) {
            if (st_.tx_dma) {
                TxEngine::stop();
            }
            if (st_.rx_dma) {
                RxEngine::stop();
            }
            st_.tx_dma = false;
            st_.rx_dma = false;
        }
    }

    /// The two engines bound to this instance's TXDR and RXDR and their
    /// requests (table 142), for their errors alone, both at
    /// `low_weight_high` (the class comment).
    static void arm_engines() {
        TxEngine::arm(S::tx_address(), S::dma_tx_request(), DmaPriority::low_weight_high, DmaIrq::error_only);
        RxEngine::arm(S::rx_address(), S::dma_rx_request(), DmaPriority::low_weight_high, DmaIrq::error_only);
    }

    /// The halves the engines carry this tenure, started, and the DMA
    /// enables start() writes with the rest: under `dma` a read half with a
    /// buffer, and a write half with a buffer past its preloaded first byte.
    /// The starts' answers are not read: each channel is this host's alone
    /// and its last block ended with its last tenure (finish(), recover()).
    [[gnu::always_inline]] static uint32_t launch_dma(I2cEngine e) {
        uint32_t en = 0;
        if constexpr (has_dma) {
            st_.tx_dma = false;
            st_.rx_dma = false;
            if (e != I2cEngine::dma) {
                return en;
            }
            if (st_.rx_len != 0u && st_.rx.get() != nullptr) {
                (void)RxEngine::start(std::span<uint8_t>(st_.rx.get(), st_.rx_len));
                st_.rx_dma = true;
                en |= I2cDmaEnable::rx;
            }
            if (st_.tx_len > 1u && st_.tx.get() != nullptr) {
                TxEngine::mark_busy();
                (void)TxEngine::launch(std::span<const uint8_t>(st_.tx.get() + 1, st_.tx_len - 1u));
                st_.tx_dma = true;
                en |= I2cDmaEnable::tx;
            }
        }
        return en;
    }

    /// TIMINGR is PE-gated, so a change of speed is a PE cycle - cached, so a
    /// run of requests at one speed costs a compare, inline in start().
    [[gnu::always_inline]] static void apply(I2cSpeed s) {
        if (s != st_.applied) {
            change_speed(s);
        }
    }
    [[gnu::noinline]] static void change_speed(I2cSpeed s) {
        st_.applied = s;
        (void)S::disable();
        (void)S::timing(st_.table[static_cast<uint8_t>(s)]);
        S::enable();
    }

    static constexpr uint32_t idle_enables = I2cInterrupt::error;
    static constexpr uint8_t engine_last = static_cast<uint8_t>(has_dma ? I2cEngine::dma : I2cEngine::interrupt);

    /// The host's state in ONE object: an entry loads one base address and
    /// reaches every field by an offset from it.
    struct State {
        Borrowed<const uint8_t, Lease::reply> tx;
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t addr;
        uint8_t tx_len;
        uint8_t rx_len;
        uint8_t pos;
        bool tx_dma;
        bool rx_dma;
        // Written by the vectors, read by the thread (status(), idle()):
        // volatile, or a caller that polls may be handed a cached value.
        volatile Phase phase;
        volatile uint8_t status;
        volatile uint16_t berr;
        volatile uint16_t late;
        I2cSpeed applied;
        I2cClock kernel;
        bool valid[3];
        I2cTiming table[3];
        I2cFilters filters;
        std::optional<I2cBusTiming> bus;
        uint32_t pclk_hz;
        uint32_t ker_hz;
        DelayRate core_rate;   ///< the core's rate at the last commit: judge_wire()'s watch
        uint8_t fall_per_us;   ///< the watch's floor through a crystal's fall (init())
    };
    static inline State st_{};
    /// unstick()'s half-bit wait, bound by init() to its clock (cortexm/delay.hpp's
    /// DelayBound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
    static inline uint16_t unwedged_ = 0;
};

// =============================================================================
// The client task
// =============================================================================

/**
 * I2cClient<n, pins>
 *
 * The target role: the polled surface and the ISR body, thin on purpose -
 * a client is a protocol and the protocol is the application's. What it
 * adds over the raw I2c<n> is the address machinery and two rules:
 *
 *  - AN ADDRESS MATCH HOLDS THE BUS. With NOSTRETCH clear (the default,
 *    and the one mode a wake from Stop accepts) SCL is low from the match
 *    until ADDR is cleared (53.4.8), so answer_address() releases the
 *    wire. auto_clear(true, ...) takes that stretch away (ADDRACLR): the
 *    match no longer holds SCL and no longer says which address or which
 *    direction at ADDR.
 *  - WITH NOSTRETCH SET NOTHING WAITS (53.4.8): a transmitted byte must be
 *    in TXDR before the first SCL pulse of its own transfer, or OVR and
 *    0xFF on the wire (53.4.17: TXDR's content goes out when TXE is clear,
 *    0xFF when it is set); a received byte read before the ninth pulse of
 *    the next. While STOPF of the last tenure stands, OVR also rises on
 *    the next tenure's first transmitted byte, yet a byte loaded in TXDR
 *    goes out (docs/stm32h5/i2c.md, letter u); STOPFACLR
 *    (auto_clear(..., true)) keeps that OVR from rising.
 */
template <uint8_t n, I2cPins pins>
class I2cClient {
    using S = I2c<n>;

    static_assert(i2c_pins_valid(n, pins),
                  "brio I2cClient: these pads are not this I2C's - SCL, SDA and an SMBA when named must be bonded pads whose "
                  "AF carries I2Cn's signal (DS14258 tables 15 and 16, DS14540 tables 14 and 15), and no two may be one pin");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cClient() = delete;

    using Resource = S;
    static constexpr I2cPins pin_pads = pins;

    /**
     * Bring the instance up as a bus target. Main context, after the clock
     * task's; it waits for nothing but the CSI's ready flag on that kernel.
     * False when the kernel is not offered, the speed cannot be produced
     * at it, or the configuration or the addresses are refused. On success
     * the pads are the peripheral's and both NVIC lines are enabled with
     * nothing armed: the program arms what its protocol needs.
     *
     * A target needs TIMINGR too: SDADEL and SCLDEL are the hold and setup
     * delays it applies, and they set the minimum stretch after every
     * falling edge (53.4.5's note). SCLL and SCLH are the controller's and
     * ignored here. So `speed` names the fastest bus the target expects to
     * sit on, the row the delays are solved against, not a rate.
     *
     * On the PCLK kernel under a DynamicClock the client must be one of
     * the clock's Users (a compile error otherwise): its delays follow the
     * rate (prepare(), commit() below).
     */
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr, I2cSpeed speed = I2cSpeed::standard_100k,
                     I2cClock kernel = I2cClock::hsi, const I2cFilters& f = {}, bool no_stretch = false) {
        static_assert(clock_follows<Clock, I2cClient>(),
                      "this I2cClient is initialized with a DynamicClock that does not list it among its "
                      "Users: on the PCLK its TIMINGR delays would go stale on a clock change");
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        if (!i2c_clock_valid(kernel)) {
            return false;
        }
        constexpr uint32_t pll_hz = pll_output_hz<Clock>(i2c_pll_output);
        if (kernel == I2cClock::pll3_r && pll_hz == 0u) {
            return false;   // the Clock type does not run this PLL output
        }
        if (kernel == I2cClock::csi) {
            Rcc::csi_enable(true);
            if (!Rcc::csi_wait_ready()) {
                return false;
            }
        }
        S::bus_clock(true);
        S::reset();
        (void)S::kernel_clock(kernel);
        ker_hz_ = kernel == I2cClock::pclk     ? apb_hz(clock, S::apb())
                  : kernel == I2cClock::pll3_r ? pll_hz
                                               : (kernel == I2cClock::hsi ? Rcc::hsi_hz() : csi_hz);
        const auto t = i2c_timing_for(ker_hz_, speed, f);
        if (!t) {
            return false;
        }
        I2cConfig c{};
        c.timing = *t;
        c.filters = f;
        c.no_stretch = no_stretch;
        if (!S::configure(c) || !S::addresses(addr)) {
            return false;
        }
        if constexpr (!Clock::is_static) {
            speed_ = speed;
            filters_ = f;
        }
        S::enable();
        SclPin::function(pins.scl.function, pad_config());
        SdaPin::function(pins.sda.function, pad_config());
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return true;
    }

    /// The kernel rate the delays are solved against: init()'s, then each
    /// commit()'s on the PCLK kernel.
    static uint32_t kernel_hz() { return ker_hz_; }

    // ---- the clock round -------------------------------------------------------------

    /// The ClockUser verbs (util/clock.hpp), for a client a DynamicClock
    /// lists. What the rate decides is TIMINGR's SDADEL and SCLDEL, solved
    /// by i2c_timing_for() - init()'s one solver - against the kernel
    /// clock for the row and the filters init() was given. Only the PCLK
    /// kernel moves with the rate (every APB prescaler is 1, so the PCLK is
    /// the core's rate); a client on the HSI, the CSI or PLL3's R has
    /// nothing to follow - HSIDIV and PLL3 do not move under a DynamicClock
    /// (stm32h5/clock.hpp) - so prepare() is ready and commit() cycles
    /// nothing.
    ///
    /// serves() is true for every rate: the row and the kernel are run-time
    /// choices of init(), so whether a rate can make them is prepare()'s
    /// question.
    static constexpr bool serves(uint32_t) { return true; }
    /// Whether the clock may move to `hz` now: `cannot` when the row has
    /// no TIMINGR value at kernel rate `hz` (i2c_timing_for(), ES0565
    /// 2.14.1's floors); `busy` while the bus is busy (BUSY), while an
    /// event the program has not taken stands - the address match, a
    /// received byte, a transmit request, a STOP, the controller's NACK, a
    /// byte-control reload or an error - or, with NOSTRETCH set, while a
    /// byte waits in TXDR (TXE clear: the byte 53.4.8 has a target load
    /// before its tenure), because commit()'s PE cycle clears every one of
    /// them (53.4.6's list, TXE with it); `ready` otherwise, and always for
    /// a client not running or not on the PCLK. A `busy` lasts while the
    /// program leaves an event unread or the bus held: a round then fails
    /// at its deadline. One ISR read; never waits, writes nothing; main
    /// context.
    static ClockReady prepare(uint32_t hz) {
        if (!follows_rate()) {
            return ClockReady::ready;
        }
        if (!timing_at(hz)) {
            return ClockReady::cannot;
        }
        const uint32_t f = S::flags();
        const bool byte_waiting = S::no_stretch() && (f & I2cFlag::txe) == 0u;
        return (f & unread_events) == 0u && !byte_waiting ? ClockReady::ready : ClockReady::busy;
    }
    /// The clock has reached `hz`: TIMINGR solved for it, then 53.4.6's
    /// sequence around the write 53.9.5 allows only with PE clear - PE
    /// written 0 and read back 0, TIMINGR, PE written 1 - and CR2's NACK,
    /// which PE=0 clears, put back as found before the cycle: a client the
    /// program told to refuse the next byte still refuses it. The rest of
    /// CR1 (filters, NOSTRETCH, SBC, the interrupt enables, GCEN), the own
    /// addresses and TIMEOUTR survive the cycle (53.4.6: "This reset does
    /// not impact the configuration registers"); a byte waiting in TXDR
    /// does not (TXE comes back set). kernel_hz() is the kernel's rate at
    /// `hz` afterwards in every case. A client not running, or not on the
    /// PCLK, is left as it is; at a rate whose row has no value (a forced
    /// commit or a landing no prepare() asked about) TIMINGR is kept. While
    /// PE is down the client does not answer its address: a START that
    /// lands between prepare() and commit() - the outside party is not held
    /// across the switch - is cut, the controller's to retry. Never waits
    /// beyond disable()'s bounded read-back; masks nothing; main context.
    static void commit(uint32_t hz) {
        if (!follows_rate()) {
            return;
        }
        ker_hz_ = hz;
        const auto t = timing_at(hz);
        if (!t) {
            return;
        }
        const bool refusing = (S::cr2() & I2C_CR2_NACK) != 0u;
        if (S::disable()) {
            // PE reads clear, so timing() refuses only a value outside the
            // fields, which the solver never returns.
            (void)S::timing(*t);
        }
        S::enable();
        if (refusing) {
            S::nack_next(true);
        }
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): commit() with no prepare() - an event the program had
    /// not read is lost to the PE cycle - and true when the client follows
    /// `hz`; false, TIMINGR kept and kernel_hz() the kernel's rate at `hz`,
    /// when the row has no value there (prepare()'s `cannot`). Main context.
    static bool fail_over(uint32_t hz) {
        const bool follows = !follows_rate() || timing_at(hz).has_value();
        commit(hz);
        return follows;
    }

    /// The general call (GCEN), after init(): not PE-gated.
    static void general_call(bool on) { S::general_call(on); }
    /// Target byte control (SBC); refused with NOSTRETCH (53.4.8's caution).
    static bool byte_control(bool on) { return S::byte_control(on); }
    /// ADDRACLR and STOPFACLR (53.9.1): the class comment and the file
    /// header say what each costs. ADDRACLR is for a target with one own
    /// address (no OAR2, no general call): the program's duty, not checked.
    /// Not PE-gated.
    static void auto_clear(bool addr, bool stop) { S::auto_clear(addr, stop); }

    // ---- the protocol surface ------------------------------------------------------

    static bool addressed() { return S::flag(I2cFlag::addr); }
    /// The matched tenure's direction, valid at ADDR: true when the
    /// controller reads, so this target transmits.
    static bool host_reads() { return S::host_reads(); }
    static uint8_t matched_address() { return S::matched_address(); }
    /// Answer the match, which releases the clock. A target cannot NACK its
    /// own address here: it is acknowledged before ADDR rises, so refusing
    /// a tenure is a data-phase act.
    static void answer_address() { S::clear(I2cClear::addr); }

    static bool data_ready() { return S::flag(I2cFlag::rxne); }
    static uint8_t take() { return S::data(); }
    static bool data_wanted() { return S::flag(I2cFlag::txis); }
    static void give(uint8_t v) { S::data(v); }
    /// Throw away a byte loaded for a tenure that is over (53.4.8: TXE set).
    static void flush() { S::flush_tx(); }
    /// Under byte control: acknowledge or refuse the byte just taken, then
    /// release the stretch by re-arming NBYTES (53.4.8).
    static bool answer_byte(bool ack) {
        S::nack_next(!ack);
        return S::reload(1, true, false);
    }
    static bool stop_seen() { return S::flag(I2cFlag::stop); }
    static void clear_stop() { S::clear(I2cClear::stop); }
    /// The controller refused a byte this target sent: the tenure is over
    /// and the lines released (53.4.8).
    static bool host_nacked() { return S::flag(I2cFlag::nack); }
    static void clear_nack() { S::clear(I2cClear::nack); }
    /// NOSTRETCH's failure: a byte not in TXDR when it was due (0xFF went
    /// out), a first byte while STOPF still stood (the byte in TXDR went
    /// out, the class comment), or a byte not read before the next arrived.
    static bool overrun() { return S::flag(I2cFlag::overrun); }
    static void clear_overrun() { S::clear(I2cClear::overrun); }
    static uint32_t flags() { return S::flags(); }
    static void clear(uint32_t icr_mask) { S::clear(icr_mask); }

    /**
     * ES0565 2.14.3's workaround, for a program that arms the SMBus
     * time-outs in target mode: after a TIMEOUT, once the frame is expected
     * to have ended, a STOPF still clear means SDA may be held, and the
     * kernel is reset by a PE cycle (53.4.6). True when it cycled.
     */
    static bool smbus_timeout_release() {
        if (S::flag(I2cFlag::stop)) {
            return false;
        }
        (void)S::cycle();
        return true;
    }

    // ---- the wake from Stop ---------------------------------------------------------

    /// Arm the address-match wake (53.4.16): ADDRIE up and WUPEN, which the
    /// resource refuses unless the kernel is the HSI or the CSI, DNF is 0
    /// and stretching is on. The Stop must be at SVOS3 (RM0481 table 108
    /// gives the I2C no wake at SVOS4 or SVOS5; the program's duty, not
    /// checked), and must not be entered with a tenure in flight: only an
    /// address match wakes the device.
    static bool wake_from_stop(bool on) {
        if (on) {
            S::interrupt(I2cInterrupt::addr, true);
        }
        return S::wake_from_stop(on);
    }
    static bool wake_from_stop() { return S::wake_from_stop(); }

    // ---- the ISR bodies ---------------------------------------------------------------

    /// The event line's pending status (I2cFlag bits), 0 when nothing armed
    /// is up: unlike the host's isr(), a word of flags, not "the tenure
    /// ended". The protocol is the glue's to run.
    [[gnu::always_inline]] static uint32_t isr() { return S::pending_events(); }
    /// The error line's pending status.
    [[gnu::always_inline]] static uint32_t error_isr() { return S::pending_errors(); }
    static void interrupt(uint32_t mask, bool on) { S::interrupt(mask, on); }

    /// Everything given back: both lines, the block (disabled, gated) and
    /// the pads to analog. Main context.
    static void release() {
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        S::release();
        SclPin::release();
        SdaPin::release();
    }

private:
    static constexpr PinConfig pad_config() { return {.pull = PinPull::none, .open_drain = true, .speed = pins.speed}; }

    /// Whether this client's delays move with the rate: brought up (a
    /// kernel rate recorded), the block gated, enabled and holding a target
    /// configuration (I2c<n>::holds_target()), on the PCLK kernel.
    static bool follows_rate() {
        return ker_hz_ != 0u && S::bus_clock() && S::enabled() && S::holds_target() &&
               S::kernel_clock() == static_cast<uint8_t>(I2cClock::pclk);
    }
    /// init()'s solver at kernel rate `hz`, for the row and filters init()
    /// kept.
    static std::optional<I2cTiming> timing_at(uint32_t hz) { return i2c_timing_for(hz, speed_, filters_); }

    /// Every flag commit()'s PE cycle would clear while it still asks for
    /// the program (53.4.6's list), BUSY with them.
    static constexpr uint32_t unread_events = I2cFlag::txis | I2cFlag::rxne | I2cFlag::addr | I2cFlag::nack |
                                              I2cFlag::stop | I2cFlag::transfer_complete |
                                              I2cFlag::transfer_reload | I2cFlag::errors | I2cFlag::busy;

    static inline uint32_t ker_hz_ = 0;
    static inline I2cSpeed speed_ = I2cSpeed::standard_100k;
    static inline I2cFilters filters_{};
};

// =============================================================================
// Compile-time pins of the chapter's arithmetic
// =============================================================================

// Tables 585 and 586, cell by cell, each at its own kernel clock with its
// own footnoted tSYNC budget: every example word prices out at its column's
// frequency. Table 585 (8 MHz): Sm 10 kHz and 100 kHz, Fm 400 kHz, and its
// fourth column, 500 kHz with a 655 ns budget.
static_assert(i2c_scl_hz(8'000'000UL, I2cTiming{0x1, 0xC7, 0xC3, 2, 4}, 1000u) == 10'000);
static_assert(i2c_scl_hz(8'000'000UL, I2cTiming{0x1, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(i2c_scl_hz(8'000'000UL, I2cTiming{0x0, 0x9, 0x3, 1, 3}, 750u) == 400'000);
static_assert(i2c_scl_hz(8'000'000UL, I2cTiming{0x0, 0x6, 0x3, 0, 1}, 655u) == 500'000);
// Table 586 (16 MHz): the same three, and Fm+ 1000 kHz with 500 ns.
static_assert(i2c_scl_hz(16'000'000UL, I2cTiming{0x3, 0xC7, 0xC3, 2, 4}, 1000u) == 10'000);
static_assert(i2c_scl_hz(16'000'000UL, I2cTiming{0x3, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(i2c_scl_hz(16'000'000UL, I2cTiming{0x1, 0x9, 0x3, 2, 3}, 750u) == 400'000);
static_assert(i2c_scl_hz(16'000'000UL, I2cTiming{0x0, 0x4, 0x2, 0, 2}, 500u) == 1'000'000);
// The field times of table 586's Sm 100 kHz column; SDADEL has no +1.
static_assert(i2c_scll_ns(16'000'000UL, I2cTiming{0x3, 0x13, 0xF, 2, 4}) == 5000);
static_assert(i2c_sclh_ns(16'000'000UL, I2cTiming{0x3, 0x13, 0xF, 2, 4}) == 4000);
static_assert(i2c_scldel_ns(16'000'000UL, I2cTiming{0x3, 0x13, 0xF, 2, 4}) == 1250);
static_assert(i2c_sdadel_ns(16'000'000UL, I2cTiming{0x3, 0x13, 0xF, 2, 4}) == 500);
// And the chooser, handed a column's bus and budget, reproduces the times
// of both Sm columns (8 and 16 MHz) and tSCLL and tSCLH of table 586's Fm
// column; its tSCLDEL there is the inequality's 437.5 ns, not the table's
// 500. Table 585's Fm and 500 kHz columns and table 586's Fm+ fall under
// ES0565 2.14.1's floor and are refused.
static_assert(i2c_scll_ns(8'000'000UL, *i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                       I2cBusTiming{1000, 300, 250, 1000})) == 5000);
static_assert(i2c_sclh_ns(8'000'000UL, *i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                       I2cBusTiming{1000, 300, 250, 1000})) == 4000);
static_assert(i2c_scldel_ns(8'000'000UL, *i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                         I2cBusTiming{1000, 300, 250, 1000})) == 1250);
static_assert(i2c_scll_ns(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                        I2cBusTiming{1000, 300, 250, 1000})) == 5000);
static_assert(i2c_sclh_ns(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                        I2cBusTiming{1000, 300, 250, 1000})) == 4000);
static_assert(i2c_scldel_ns(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                                          I2cBusTiming{1000, 300, 250, 1000})) == 1250);
static_assert(!i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(!i2c_timing_for(16'000'000UL, I2cSpeed::fast_plus_1m).has_value());
static_assert(i2c_scll_ns(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::fast_400k, I2cFilters{},
                                                        I2cBusTiming{300, 300, 100, 750})) == 1250);
static_assert(i2c_sclh_ns(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::fast_400k, I2cFilters{},
                                                        I2cBusTiming{300, 300, 100, 750})) == 500);

// The chooser at the bench's two kernel clocks, the HSI's 32 MHz and the
// PCLK's 250 MHz, with the standard's numbers and no measured tSYNC: each
// lands at the speed asked and never above it, the speed a ceiling.
static_assert(i2c_scl_hz(32'000'000UL, *i2c_timing_for(32'000'000UL, I2cSpeed::standard_100k), I2cFilters{},
                         i2c_bus_timing(I2cSpeed::standard_100k)) <= 100'000);
static_assert(i2c_scl_hz(32'000'000UL, *i2c_timing_for(32'000'000UL, I2cSpeed::fast_400k), I2cFilters{},
                         i2c_bus_timing(I2cSpeed::fast_400k)) <= 400'000);
static_assert(i2c_scl_hz(32'000'000UL, *i2c_timing_for(32'000'000UL, I2cSpeed::fast_plus_1m), I2cFilters{},
                         i2c_bus_timing(I2cSpeed::fast_plus_1m)) <= 1'000'000);
// At 250 MHz Sm against the standard's worst edges does not fit: the setup
// condition wants tr(max) + tSU;DAT(min) = 1250 ns of tSCLDEL, and the
// longest the field holds is 16 x 16 kernel periods, 1024 ns - so init()
// refuses the PCLK above 256 / 1250 ns = 204.8 MHz with the standard's
// bus. A bus that states its rise time (300 ns here) gets Sm at the PCLK.
static_assert(!i2c_timing_for(250'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(!i2c_timing_for(205'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_timing_for(204'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_scl_hz(250'000'000UL,
                         *i2c_timing_for(250'000'000UL, I2cSpeed::standard_100k, I2cFilters{},
                                         I2cBusTiming{300, 300, 250, 0}),
                         I2cFilters{}, I2cBusTiming{300, 300, 250, 0}) <= 100'000);
static_assert(i2c_scl_hz(250'000'000UL, *i2c_timing_for(250'000'000UL, I2cSpeed::fast_400k), I2cFilters{},
                         i2c_bus_timing(I2cSpeed::fast_400k)) <= 400'000);
static_assert(i2c_scl_hz(250'000'000UL, *i2c_timing_for(250'000'000UL, I2cSpeed::fast_plus_1m), I2cFilters{},
                         i2c_bus_timing(I2cSpeed::fast_plus_1m)) <= 1'000'000);
// The chosen values meet 53.4.5's two lower bounds.
static_assert(i2c_setup_ok(32'000'000UL, *i2c_timing_for(32'000'000UL, I2cSpeed::fast_400k),
                           i2c_bus_timing(I2cSpeed::fast_400k)));
static_assert(i2c_hold_ok(32'000'000UL, *i2c_timing_for(32'000'000UL, I2cSpeed::fast_400k), I2cFilters{},
                          i2c_bus_timing(I2cSpeed::fast_400k)));
static_assert(i2c_setup_ok(250'000'000UL, *i2c_timing_for(250'000'000UL, I2cSpeed::fast_plus_1m),
                           i2c_bus_timing(I2cSpeed::fast_plus_1m)));

// ES0565 2.14.1's floors as refusals: the CSI's 4 MHz holds Sm alone, 16
// MHz holds Sm and Fm, 2 MHz none.
static_assert(i2c_timing_for(4'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(!i2c_timing_for(4'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(i2c_timing_for(16'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(!i2c_timing_for(16'000'000UL, I2cSpeed::fast_plus_1m).has_value());
static_assert(!i2c_timing_for(2'000'000UL, I2cSpeed::standard_100k).has_value());
// A digital filter deep enough to eat the low period is refused by 53.4.3.
static_assert(!i2c_timing_for(20'000'000UL, I2cSpeed::fast_plus_1m, I2cFilters{true, 15}).has_value());

// The SMBus time-outs against tables 589, 590 and 591. Table 590's 16 MHz
// row prints 0x3F (64 units, 8.192 ms) where 8 ms needs 62.5 units: the
// tightest code that covers it is 0x3E, one below the table.
static_assert(*i2c_timeout_code_for(8'000'000UL, 25'000u, false) == 0x61);
static_assert(*i2c_timeout_code_for(16'000'000UL, 25'000u, false) == 0xC3);
static_assert(*i2c_timeout_code_for(8'000'000UL, 8'000u, false) == 0x1F);
static_assert(*i2c_timeout_code_for(16'000'000UL, 8'000u, false) == 0x3E);
static_assert(*i2c_timeout_code_for(8'000'000UL, 50u, true) == 0x63);
static_assert(*i2c_timeout_code_for(16'000'000UL, 50u, true) == 0xC7);
static_assert(i2c_timeout_us(16'000'000UL, 0xC7, true) == 50);

} // namespace brio
