/*
 * i2c_v2.hpp (st)
 *
 * ST's I2C, versions 2 and 3: the block with a timing register, a byte
 * counter and an automatic end. Version 2 is on the STM32G0 and the STM32G4,
 * and on some STM32F4 as the one instance they call FMPI2C; version 3, on
 * the STM32H5, is version 2 with three more bits of CR1. One driver over a
 * table each family writes (I2cV2Chip, below): a program includes its
 * family's header (stm32g0/i2c.hpp, stm32g4/i2c.hpp, stm32h5/i2c.hpp,
 * stm32f4/fmpi2c.hpp) and uses the names that header gives - I2c<n>,
 * I2cHost<...>, I2cClient<...>.
 *
 * Section and table numbers are RM0444's (STM32G0), but where another
 * manual is named; docs/st/i2c_v2.md has the other manuals' numbers.
 *
 * The layers are those of every brio bus driver (docs/design/i2c-bus.md),
 * and the target role beside them:
 *
 *   I2c<n>          the resource: one instance's registers as verbs, in
 *                   both roles, its clock gate, reset and kernel clock, and
 *                   the SMBus half;
 *   I2cHost<...>    the transfer task util/i2c_bus.hpp drives: one Request
 *                   is one bus tenure (the wire held from a START to the
 *                   STOP that ends it), in the descriptor every target's
 *                   I2cHost carries;
 *   I2cClient<...>  the target role: address matching, the byte pump, the
 *                   wake from Stop. A client is a protocol and the protocol
 *                   is the application's, so this half decides nothing.
 *
 * and under them the arithmetic of the timing register, pure functions a
 * program may evaluate at compile time.
 *
 * Who calls what. init() runs in main(), after the clock task's. start()
 * belongs to the bus active object (an object the kernel serves one event at
 * a time from the main loop): it writes the first byte and the START and
 * returns at once, and the tenure then runs on the instance's interrupts.
 * isr() and error_isr() are their bodies: a program binds both where the
 * chip gives the block two lines (its events, its errors), isr() alone where
 * it gives one. Each returns true on the edge that ends the tenure, and the
 * vector's body posts TransferDone{status()} there. A Request's buffers are
 * loans (kernel/borrowed.hpp): the requester keeps them valid and unchanged
 * until the reply lands. commit() wants an idle bus. recover() and unstick()
 * are the recovery ladder's. unstick() is the one verb that spins, about 5 us
 * a half bit, nine pulses and a STOP at most. No verb here masks interrupts
 * for longer than one decision; recover() and unstick() take the instance's
 * own interrupt enables down while they work, and leave the interrupt
 * controller alone, because another instance may sit on the same line.
 *
 * What the silicon asks of the code:
 *
 *  - The timing register is the chapter. TIMINGR's five fields set the SCL
 *    period, the data hold time and the data setup time, and 32.4.5 gives
 *    each an inequality against the I2C standard's numbers and the bus's
 *    edges. st_i2c_timing_for() solves them for a register value and
 *    st_i2c_scl_hz() prices one. tSCL is not tSCLL + tSCLH: 32.4.9 adds the
 *    edges' slopes, the filters and two to three kernel periods of
 *    synchronization at each edge, and the solver charges the least of it
 *    when the bus's own is not stated, so a requested rate is a ceiling no
 *    wire exceeds. SDADEL has no +1 and the other three fields do (32.9.5).
 *
 *  - The kernel clock has two floors: 32.4.3's conditions, and the one of an
 *    erratum every part read has ("Wrong data sampling when data setup time
 *    (tSU;DAT) is shorter than one I2C kernel clock period": ES0548 2.10.1,
 *    ES0298 2.12.2, ES0565 2.14.1), 4 / 10 / 20 MHz for the three speeds. The
 *    solver refuses below either.
 *
 *  - A controller's BERR is no evidence: it may rise spuriously, and "any
 *    such transfer continues normally" (ES0548 2.10.2, ES0298 2.12.3, ES0565
 *    2.14.2). The host clears it, counts it (spurious_bus_errors()) and never
 *    answers i2c_bus_error from it. A client's BERR is untouched by the
 *    erratum and is the client's to read.
 *
 *  - A transmitter whose first byte is not yet in TXDR may stall after it,
 *    where the APB runs at 1.5 to 3 times the kernel clock (ES0418 2.11.6,
 *    ES0298 2.12.8). The host loads a write's first byte before the START,
 *    under both engines, which is the errata's first workaround and saves an
 *    interrupt everywhere else. st_i2c_transmit_stall_risk() says whether the
 *    ratio is in the band, for a client's first byte and for a program's own
 *    use of the resource.
 *
 *  - In reload mode the last byte received may be lost (ES0298 2.12.4). The
 *    host never sets RELOAD: a Request's lengths are eight bits wide, and
 *    NBYTES carries them.
 *
 *  - Clearing PE is the one way out of a wrong state: it releases both lines,
 *    resets the state machines, CR2's START, STOP, NACK and PECBYTE and every
 *    flag, and keeps the configuration (32.4.6). A DMA request nobody answered
 *    it does not take away (the last item). PE must stay low three APB cycles,
 *    "written 0, read 0, written 1", so disable() is the first two of the
 *    three and there is no raw clear of PE in the file.
 *
 *  - Every field the register description gates is a verb that refuses or
 *    sequences. With PE set, a write of TIMINGR, NOSTRETCH, ANFOFF or DNF is
 *    refused (false, nothing written), and so is version 3's FMP, whose lock
 *    the manual leaves out (measured on an STM32H562), and a write of CR2's
 *    address, direction or byte count while START stands. OAR1, OAR2 and
 *    TIMEOUTR are written with their own enables down first.
 *
 *  - Version 3 can clear ADDR and STOPF by itself (RM0481 53.9.1, ADDRACLR
 *    and STOPFACLR). The host declines both: STOPF is the edge that ends
 *    every one of its tenures. The client offers both (auto_clear()), and
 *    says what each costs.
 *
 *  - A DMA request the block has raised stands until a channel answers it,
 *    through its enable going down and through PE (measured on an STM32H562).
 *    Left by a channel that failed, it would put one beat too many at the
 *    head of the next block, so the host takes it away with the one thing
 *    that does, the RCC's reset (restart()). A receive request goes with its
 *    byte too, where RXDR is read with RXDMAEN already down: the order of
 *    settle_late_read(), which so leaves nothing for the next block.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "st/chip.hpp"
#include "st/regs/i2c_v2.hpp"
#include "st/regs/i2c_v3.hpp"
#include "util/clock.hpp"
#include "util/delay_rate.hpp"
#include "util/i2c_bus.hpp"
#include "util/register.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// The three bus speeds, spelled as every target's I2cSpeed is. The
/// silicon has no speed field: the mode is what TIMINGR holds (and, for
/// Fm+, the pad drive), and the enum names the row of the I2C standard the
/// arithmetic below is solved against.
enum class StI2cSpeed : uint8_t {
    standard_100k,   ///< Sm, up to 100 kHz
    fast_400k,       ///< Fm, up to 400 kHz
    fast_plus_1m,    ///< Fm+, up to 1 MHz - the 20 mA drive when the bus needs it (I2cHost::fast_plus_drive())
};

constexpr uint32_t st_i2c_speed_hz(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 100'000UL;
        case StI2cSpeed::fast_400k: return 400'000UL;
        default: return 1'000'000UL;
    }
}

/// OAR1's OA1MODE / CR2's ADD10: the address width of one endpoint.
enum class StI2cAddressMode : uint8_t { seven_bit = 0, ten_bit = 1 };

/// OAR2's OA2MSK[2:0] (32.9.4): how many low bits of the second own
/// address are not compared. With any mask but `none` the reserved
/// addresses (0b0000xxx, 0b1111xxx) are not acknowledged even when they
/// match - a rule with no bit of its own.
enum class StI2cOa2Mask : uint8_t {
    none = 0, low_1 = 1, low_2 = 2, low_3 = 3,
    low_4 = 4, low_5 = 5, low_6 = 6, all = 7,
};

/// How many of the seven bits are compared: none under `all`.
constexpr uint8_t st_i2c_oa2_compared_bits(StI2cOa2Mask m) { return static_cast<uint8_t>(7u - static_cast<uint8_t>(m)); }

constexpr bool st_i2c_oa2_mask_valid(StI2cOa2Mask m) { return static_cast<uint8_t>(m) <= 7u; }

/// I2C_ISR by name (32.9.7). TXE stands out of reset and after every PE
/// clear (the register resets to 0x1).
struct StI2cFlag {
    static constexpr uint32_t txe = I2cV3Regs::Isr::txe;
    static constexpr uint32_t txis = I2cV3Regs::Isr::txis;
    static constexpr uint32_t rxne = I2cV3Regs::Isr::rxne;
    static constexpr uint32_t addr = I2cV3Regs::Isr::addr;
    static constexpr uint32_t nack = I2cV3Regs::Isr::nackf;
    static constexpr uint32_t stop = I2cV3Regs::Isr::stopf;
    static constexpr uint32_t transfer_complete = I2cV3Regs::Isr::tc;
    static constexpr uint32_t transfer_reload = I2cV3Regs::Isr::tcr;
    static constexpr uint32_t bus_error = I2cV3Regs::Isr::berr;
    static constexpr uint32_t arb_lost = I2cV3Regs::Isr::arlo;
    static constexpr uint32_t overrun = I2cV3Regs::Isr::ovr;
    static constexpr uint32_t pec_error = I2cV3Regs::Isr::pecerr;
    static constexpr uint32_t timeout = I2cV3Regs::Isr::timeout;
    static constexpr uint32_t alert = I2cV3Regs::Isr::alert;
    static constexpr uint32_t busy = I2cV3Regs::Isr::busy;
    static constexpr uint32_t dir = I2cV3Regs::Isr::dir;
    /// Everything 32.4.17 puts behind ERRIE, on the error line.
    static constexpr uint32_t errors = bus_error | arb_lost | overrun | pec_error | timeout | alert;
};

/// I2C_ICR's write-1-to-clear bits (32.9.8), each at its flag's position.
/// ADDRCF also clears CR2.START.
struct StI2cClear {
    static constexpr uint32_t addr = I2cV3Regs::Icr::addrcf;
    static constexpr uint32_t nack = I2cV3Regs::Icr::nackcf;
    static constexpr uint32_t stop = I2cV3Regs::Icr::stopcf;
    static constexpr uint32_t bus_error = I2cV3Regs::Icr::berrcf;
    static constexpr uint32_t arb_lost = I2cV3Regs::Icr::arlocf;
    static constexpr uint32_t overrun = I2cV3Regs::Icr::ovrcf;
    static constexpr uint32_t pec_error = I2cV3Regs::Icr::peccf;
    static constexpr uint32_t timeout = I2cV3Regs::Icr::timoutcf;
    static constexpr uint32_t alert = I2cV3Regs::Icr::alertcf;
    static constexpr uint32_t errors = bus_error | arb_lost | overrun | pec_error | timeout | alert;
    static constexpr uint32_t all = addr | nack | stop | errors;
};

/// CR1's seven interrupt enables (32.9.1). ERRIE covers the six errors.
struct StI2cInterrupt {
    static constexpr uint32_t tx = I2cV3Regs::Cr1::txie;
    static constexpr uint32_t rx = I2cV3Regs::Cr1::rxie;
    static constexpr uint32_t addr = I2cV3Regs::Cr1::addrie;
    static constexpr uint32_t nack = I2cV3Regs::Cr1::nackie;
    static constexpr uint32_t stop = I2cV3Regs::Cr1::stopie;
    static constexpr uint32_t transfer_complete = I2cV3Regs::Cr1::tcie;
    static constexpr uint32_t error = I2cV3Regs::Cr1::errie;
    static constexpr uint32_t all = tx | rx | addr | nack | stop | transfer_complete | error;
};

/// CR1's two DMA request enables (32.7).
struct StI2cDmaEnable {
    static constexpr uint32_t tx = I2cV3Regs::Cr1::txdmaen;
    static constexpr uint32_t rx = I2cV3Regs::Cr1::rxdmaen;
    static constexpr uint32_t both = tx | rx;
};

// =============================================================================
// The filters (32.4.5, table 168)
// =============================================================================

/// The two noise filters. Both delay the internal view of SCL and SDA, so
/// both enter 32.4.5's delay inequalities and 32.4.3's condition on the
/// kernel clock. The analog filter is on out of reset (ANFOFF = 0); the
/// digital one is DNF kernel periods, stable where the analog one moves
/// with temperature, voltage and process (table 168). The digital filter
/// and the wake from Stop exclude each other (32.9.1's note: WUPEN can be
/// set only with DNF = 0000); the resource's wake_from_stop() refuses the pair.
struct StI2cFilters {
    bool analog = true;    ///< ANFOFF == 0, the reset state
    uint8_t digital = 0;   ///< DNF[3:0], 0..15
};

constexpr bool st_i2c_filters_valid(const StI2cFilters& f) { return f.digital <= 15u; }

/// The analog filter's pulse width, the data sheet's tAF, in nanoseconds:
/// the one figure of the arithmetic that is the chip's (32.4.5 refers to
/// the data sheet for it).
struct StI2cAnalogFilter {
    uint16_t min_ns;
    uint16_t max_ns;
};

// =============================================================================
// The bus, as the arithmetic sees it
// =============================================================================

/**
 * What the timing arithmetic needs that is not in the chip. `rise_ns`,
 * `fall_ns` and `setup_ns` are tables 169 and 171's tr(max), tf(max) and
 * tSU;DAT(min) - what 32.4.5 says to use "to make the device work reliably
 * regardless of the application", a caller with a measured bus stating its
 * own. `sync_ns` is tSYNC1 + tSYNC2 (32.4.9): the edges' slopes, the
 * filters' delays and two to three kernel periods. Zero, the default, means
 * not measured: the chooser then charges the floor alone (the filters and
 * two kernel periods an edge, no slope), the requested rate becomes a
 * ceiling and a real wire runs at or below it. A stated value under the
 * floor is physically impossible and the floor is charged instead.
 */
struct StI2cBusTiming {
    uint16_t rise_ns;
    uint16_t fall_ns;
    uint16_t setup_ns;
    uint16_t sync_ns;
};

/// Tables 169 and 171's columns, no measured tSYNC.
constexpr StI2cBusTiming st_i2c_bus_timing(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return {1000, 300, 250, 0};
        case StI2cSpeed::fast_400k: return {300, 300, 100, 0};
        default: return {120, 120, 50, 0};
    }
}

/// Table 171's tLOW(min): what the SCL low time on the wire must reach -
/// tSCLL plus the falling edge's detection delay, not tSCLL alone.
constexpr uint32_t st_i2c_low_min_ns(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 4700;
        case StI2cSpeed::fast_400k: return 1300;
        default: return 500;
    }
}
/// Table 171's tHIGH(min).
constexpr uint32_t st_i2c_high_min_ns(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 4000;
        case StI2cSpeed::fast_400k: return 600;
        default: return 260;
    }
}
/// Table 169's tVD;DAT(max), the ceiling in SDADEL's upper bound.
constexpr uint32_t st_i2c_data_valid_max_ns(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 3450;
        case StI2cSpeed::fast_400k: return 900;
        default: return 450;
    }
}

/// The errata's kernel-clock floor (the file header): with a transmitter at
/// the standard's minimum setup time the device samples the previous SDA
/// value unless a kernel period fits inside that time - 4 / 10 / 20 MHz. A
/// refusal in the chooser: no register works around it.
constexpr uint32_t st_i2c_min_kernel_hz(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 4'000'000UL;
        case StI2cSpeed::fast_400k: return 10'000'000UL;
        default: return 20'000'000UL;
    }
}

/// Kernel cycles in `ns`, rounded up (the form a lower bound wants).
constexpr uint32_t st_i2c_ns_cycles_up(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>((p + 999'999'999ULL) / 1'000'000'000ULL);
}
/// Rounded down (a term subtracted from a bound, so rounding never loosens it).
constexpr uint32_t st_i2c_ns_cycles_down(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>(p / 1'000'000'000ULL);
}
/// Rounded to nearest (a budget, which is an estimate either way).
constexpr uint32_t st_i2c_ns_cycles_near(uint32_t kernel_hz, uint32_t ns) {
    const uint64_t p = static_cast<uint64_t>(ns) * kernel_hz;
    return static_cast<uint32_t>((p + 500'000'000ULL) / 1'000'000'000ULL);
}
constexpr uint32_t st_i2c_cycles_ns(uint32_t kernel_hz, uint32_t cycles) {
    if (kernel_hz == 0u) {
        return 0;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(cycles) * 1'000'000'000ULL) / kernel_hz);
}

/// 32.4.3's two conditions on the kernel period: tI2CCLK < (tLOW -
/// tfilters) / 4 and tI2CCLK < tHIGH, the filters' delays the analog
/// filter's tAF(max) while it is on plus DNF x tI2CCLK. In picoseconds: at
/// the Fm+ floor the two sides of the first are tens of nanoseconds apart
/// and whole kernel cycles would lose the difference.
constexpr bool st_i2c_clock_requirements_met(const StI2cAnalogFilter& af, uint32_t kernel_hz, StI2cSpeed s,
                                             const StI2cFilters& f) {
    if (kernel_hz == 0u || !st_i2c_filters_valid(f)) {
        return false;
    }
    const uint64_t ps = 1'000'000'000'000ULL / kernel_hz;
    const uint64_t low_ps = static_cast<uint64_t>(st_i2c_low_min_ns(s)) * 1000ULL;
    const uint64_t high_ps = static_cast<uint64_t>(st_i2c_high_min_ns(s)) * 1000ULL;
    uint64_t filters_ps = static_cast<uint64_t>(f.digital) * ps;
    if (f.analog) {
        filters_ps += static_cast<uint64_t>(af.max_ns) * 1000ULL;
    }
    if (low_ps <= filters_ps) {
        return false;
    }
    return (4ULL * ps) < (low_ps - filters_ps) && ps < high_ps;
}

// =============================================================================
// TIMINGR, both ways (32.4.5, 32.4.9, 32.9.5)
// =============================================================================

/// The five fields of I2C_TIMINGR. With tPRESC = (PRESC + 1) x tI2CCLK:
/// tSCLL = (SCLL + 1) x tPRESC, tSCLH = (SCLH + 1) x tPRESC, tSCLDEL =
/// (SCLDEL + 1) x tPRESC (the setup stretch) and tSDADEL = SDADEL x tPRESC
/// (the hold delay, no +1).
struct StI2cTiming {
    uint8_t presc = 0;    ///< PRESC[3:0]
    uint8_t scll = 0;     ///< SCLL[7:0]
    uint8_t sclh = 0;     ///< SCLH[7:0]
    uint8_t sdadel = 0;   ///< SDADEL[3:0]
    uint8_t scldel = 0;   ///< SCLDEL[3:0]
};

constexpr bool st_i2c_timing_valid(const StI2cTiming& t) {
    return t.presc <= 15u && t.sdadel <= 15u && t.scldel <= 15u;
}

constexpr uint32_t st_i2c_timingr(const StI2cTiming& t) {
    return I2cV3Regs::Timingr::presc.of(t.presc) |
           I2cV3Regs::Timingr::scldel.of(t.scldel) |
           I2cV3Regs::Timingr::sdadel.of(t.sdadel) |
           I2cV3Regs::Timingr::sclh.of(t.sclh) |
           I2cV3Regs::Timingr::scll.of(t.scll);
}

constexpr StI2cTiming st_i2c_timing_of(uint32_t reg) {
    return StI2cTiming{
        static_cast<uint8_t>(I2cV3Regs::Timingr::presc.in(reg)),
        static_cast<uint8_t>(I2cV3Regs::Timingr::scll.in(reg)),
        static_cast<uint8_t>(I2cV3Regs::Timingr::sclh.in(reg)),
        static_cast<uint8_t>(I2cV3Regs::Timingr::sdadel.in(reg)),
        static_cast<uint8_t>(I2cV3Regs::Timingr::scldel.in(reg)),
    };
}

constexpr uint32_t st_i2c_scll_cycles(const StI2cTiming& t) {
    return (static_cast<uint32_t>(t.scll) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t st_i2c_sclh_cycles(const StI2cTiming& t) {
    return (static_cast<uint32_t>(t.sclh) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t st_i2c_scldel_cycles(const StI2cTiming& t) {
    return (static_cast<uint32_t>(t.scldel) + 1u) * (static_cast<uint32_t>(t.presc) + 1u);
}
/// tSDADEL in kernel cycles - the field without the +1 (32.9.5).
constexpr uint32_t st_i2c_sdadel_cycles(const StI2cTiming& t) {
    return static_cast<uint32_t>(t.sdadel) * (static_cast<uint32_t>(t.presc) + 1u);
}
constexpr uint32_t st_i2c_scll_ns(uint32_t kernel_hz, const StI2cTiming& t) {
    return st_i2c_cycles_ns(kernel_hz, st_i2c_scll_cycles(t));
}
constexpr uint32_t st_i2c_sclh_ns(uint32_t kernel_hz, const StI2cTiming& t) {
    return st_i2c_cycles_ns(kernel_hz, st_i2c_sclh_cycles(t));
}
constexpr uint32_t st_i2c_scldel_ns(uint32_t kernel_hz, const StI2cTiming& t) {
    return st_i2c_cycles_ns(kernel_hz, st_i2c_scldel_cycles(t));
}
constexpr uint32_t st_i2c_sdadel_ns(uint32_t kernel_hz, const StI2cTiming& t) {
    return st_i2c_cycles_ns(kernel_hz, st_i2c_sdadel_cycles(t));
}

/// 32.4.5's note: after every SCL falling edge both roles stretch SCL low
/// at least [(SDADEL + SCLDEL + 1) x (PRESC + 1) + 1] kernel periods.
constexpr uint32_t st_i2c_min_stretch_cycles(const StI2cTiming& t) {
    return (static_cast<uint32_t>(t.sdadel) + static_cast<uint32_t>(t.scldel) + 1u) *
               (static_cast<uint32_t>(t.presc) + 1u) +
           1u;
}

/// 32.4.9's period: tSCL = tSYNC1 + tSYNC2 + [(SCLH + 1) + (SCLL + 1)] x
/// tPRESC, with `sync_ns` the tSYNC budget charged as given (the example
/// tables' footnoted budgets reproduce their cells).
constexpr uint32_t st_i2c_scl_hz(uint32_t kernel_hz, const StI2cTiming& t, uint32_t sync_ns) {
    const uint32_t cycles = st_i2c_scll_cycles(t) + st_i2c_sclh_cycles(t) + st_i2c_ns_cycles_near(kernel_hz, sync_ns);
    return cycles == 0u ? 0u : kernel_hz / cycles;
}

/// The floor under tSYNC1 + tSYNC2 in kernel cycles: per edge the analog
/// filter's tAF(min) while it is on, DNF periods and two periods of
/// synchronization, no slope - the example tables' "minimum value is 4 x
/// tI2CCLK" with the filters added. tAF(min) rounded down, which only
/// lowers the floor.
constexpr uint32_t st_i2c_sync_floor_cycles(const StI2cAnalogFilter& af, uint32_t kernel_hz, const StI2cFilters& f) {
    const uint32_t analog = f.analog ? st_i2c_ns_cycles_down(kernel_hz, af.min_ns) : 0u;
    return 2u * (2u + static_cast<uint32_t>(f.digital) + analog);
}

/// The tSYNC1 + tSYNC2 charged on this bus: the stated budget, never less
/// than the floor.
constexpr uint32_t st_i2c_sync_cycles(const StI2cAnalogFilter& af, uint32_t kernel_hz, const StI2cFilters& f,
                                      const StI2cBusTiming& bus) {
    const uint32_t floor = st_i2c_sync_floor_cycles(af, kernel_hz, f);
    const uint32_t stated = st_i2c_ns_cycles_near(kernel_hz, bus.sync_ns);
    return stated > floor ? stated : floor;
}

/// What a register value produces on this bus: the rate on a bus whose
/// tSYNC was stated, and on an unmeasured one the fastest any wire makes.
constexpr uint32_t st_i2c_scl_hz(const StI2cAnalogFilter& af, uint32_t kernel_hz, const StI2cTiming& t,
                                 const StI2cFilters& f, const StI2cBusTiming& bus) {
    const uint32_t cycles = st_i2c_scll_cycles(t) + st_i2c_sclh_cycles(t) + st_i2c_sync_cycles(af, kernel_hz, f, bus);
    return cycles == 0u ? 0u : kernel_hz / cycles;
}

/// The low:high split of the period per mode, read off tables 172 and 173
/// (every Sm column 20 : 16 units, every Fm column 10 : 4, Fm+ near 2 : 1).
constexpr uint8_t st_i2c_low_share(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 5;
        case StI2cSpeed::fast_400k: return 5;
        default: return 2;
    }
}
constexpr uint8_t st_i2c_high_share(StI2cSpeed s) {
    switch (s) {
        case StI2cSpeed::standard_100k: return 4;
        case StI2cSpeed::fast_400k: return 2;
        default: return 1;
    }
}

/**
 * THE CHOOSER: 32.4.5's conditions and 32.4.9's period solved for a
 * register value, at this kernel clock, for this speed, on this bus.
 *
 *  1. The period in kernel cycles, kernel_hz / f_SCL rounded up, less the
 *     tSYNC charged; the rest split in the mode's ratio and each half raised
 *     until table 171's tLOW(min) and tHIGH(min) hold on the wire with half
 *     the floor per edge; both rounded up into prescaler units, so the
 *     produced period is never shorter than asked.
 *  2. SCLDEL from the setup condition, a lower bound: (SCLDEL + 1) x
 *     tPRESC >= tr(max) + tSU;DAT(min).
 *  3. SDADEL from the hold condition, a lower bound: SDADEL x tPRESC >=
 *     tf(max) + tHD;DAT(min) - tAF(min) - (DNF + 3) x tI2CCLK, the tAF term
 *     present only with the analog filter on, the whole floored at zero
 *     (tHD;DAT(min) is 0 on every non-SMBus column of table 169).
 *  4. PRESC is what makes 2 and 3 fit their four bits: the first prescaler
 *     at which every field fits is taken, the finest resolution the delays
 *     allow.
 *
 * Handed a column's own bus and budget it reproduces the tables' tSCLL and
 * tSCLH, and tSCLDEL and SDADEL at the inequalities' own minimum rather
 * than the tables' hand-picked words (both Sm columns' tSCLDEL match;
 * table 173's Fm column gets 437.5 ns against the table's 500); the
 * columns under the errata's floor are refused. Nullopt
 * below that floor, when 32.4.3's conditions fail, when the
 * period leaves no room after the tSYNC budget or when no prescaler fits:
 * a speed that cannot be produced is refused, never approximated.
 */
constexpr std::optional<StI2cTiming> st_i2c_timing_for(const StI2cAnalogFilter& af, uint32_t kernel_hz, StI2cSpeed s,
                                                       const StI2cFilters& filters, const StI2cBusTiming& bus) {
    if (kernel_hz < st_i2c_min_kernel_hz(s) || !st_i2c_filters_valid(filters)) {
        return {};
    }
    if (!st_i2c_clock_requirements_met(af, kernel_hz, s, filters)) {
        return {};
    }
    const uint32_t speed = st_i2c_speed_hz(s);
    const uint32_t total = (kernel_hz + speed - 1u) / speed;
    const uint32_t sync = st_i2c_sync_cycles(af, kernel_hz, filters, bus);
    if (total < sync + 2u) {
        return {};
    }
    const uint32_t budget = total - sync;
    const uint32_t den = static_cast<uint32_t>(st_i2c_low_share(s)) + st_i2c_high_share(s);
    uint32_t low = (budget * st_i2c_low_share(s) + den - 1u) / den;
    if (low >= budget) {
        return {};
    }
    uint32_t high = budget - low;
    const uint32_t edge = st_i2c_sync_floor_cycles(af, kernel_hz, filters) / 2u;
    const uint32_t low_need = st_i2c_ns_cycles_up(kernel_hz, st_i2c_low_min_ns(s));
    const uint32_t high_need = st_i2c_ns_cycles_up(kernel_hz, st_i2c_high_min_ns(s));
    if (low + edge < low_need) {
        low = low_need - edge;
    }
    if (high + edge < high_need) {
        high = high_need - edge;
    }
    const uint32_t setup_cycles = st_i2c_ns_cycles_up(kernel_hz, bus.rise_ns) + st_i2c_ns_cycles_up(kernel_hz, bus.setup_ns);
    uint32_t hold_cycles = st_i2c_ns_cycles_up(kernel_hz, bus.fall_ns);
    const uint32_t subtract =
        (filters.analog ? st_i2c_ns_cycles_down(kernel_hz, af.min_ns) : 0u) + filters.digital + 3u;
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
        return StI2cTiming{static_cast<uint8_t>(p - 1u), static_cast<uint8_t>(scll_units - 1u),
                         static_cast<uint8_t>(sclh_units - 1u), static_cast<uint8_t>(sdadel_units),
                         static_cast<uint8_t>(scldel_units - 1u)};
    }
    return {};
}

/// With the mode's own standard limits and no measured tSYNC: the asked
/// rate is a ceiling.
constexpr std::optional<StI2cTiming> st_i2c_timing_for(const StI2cAnalogFilter& af, uint32_t kernel_hz, StI2cSpeed s,
                                                       const StI2cFilters& filters = {}) {
    return st_i2c_timing_for(af, kernel_hz, s, filters, st_i2c_bus_timing(s));
}

/// 32.4.5's setup condition on a timing value, so a hand-written word (the
/// manual's, CubeMX's) can be judged.
constexpr bool st_i2c_setup_ok(uint32_t kernel_hz, const StI2cTiming& t, const StI2cBusTiming& bus) {
    return st_i2c_scldel_cycles(t) >= st_i2c_ns_cycles_up(kernel_hz, bus.rise_ns) + st_i2c_ns_cycles_up(kernel_hz, bus.setup_ns);
}

/// 32.4.5's hold condition, its lower bound. The upper bound is no
/// refusal: 32.4.5's note says it "can be violated when NOSTRETCH = 0,
/// because the device stretches SCL low to guarantee the set-up time".
constexpr bool st_i2c_hold_ok(const StI2cAnalogFilter& af, uint32_t kernel_hz, const StI2cTiming& t,
                              const StI2cFilters& f, const StI2cBusTiming& bus) {
    const uint32_t fall = st_i2c_ns_cycles_up(kernel_hz, bus.fall_ns);
    const uint32_t sub = (f.analog ? st_i2c_ns_cycles_down(kernel_hz, af.min_ns) : 0u) + f.digital + 3u;
    const uint32_t need = fall > sub ? fall - sub : 0u;
    return st_i2c_sdadel_cycles(t) >= need;
}

/// The hold condition's upper bound (SDADEL x tPRESC <= tVD;DAT(max) -
/// tr(max) - tAF(max) - (DNF + 4) x tI2CCLK), for a bench to ask.
constexpr bool st_i2c_hold_upper_ok(const StI2cAnalogFilter& af, uint32_t kernel_hz, const StI2cTiming& t,
                                    const StI2cFilters& f, const StI2cBusTiming& bus, StI2cSpeed s) {
    const uint32_t budget = st_i2c_ns_cycles_down(kernel_hz, st_i2c_data_valid_max_ns(s));
    const uint32_t sub = st_i2c_ns_cycles_up(kernel_hz, bus.rise_ns) +
                         (f.analog ? st_i2c_ns_cycles_up(kernel_hz, af.max_ns) : 0u) + f.digital + 4u;
    if (budget <= sub) {
        return false;
    }
    return st_i2c_sdadel_cycles(t) <= (budget - sub);
}

// =============================================================================
// The SMBus time-outs (32.4.12, 32.4.13, 32.9.6)
// =============================================================================

/**
 * TIMEOUTA and TIMEOUTB both ways, in kernel periods: tTIMEOUT =
 * (TIMEOUTA + 1) x 2048 (TIDLE = 0: SCL held low on the wire by anybody),
 * tIDLE = (TIMEOUTA + 1) x 4 (TIDLE = 1: both lines high, bus idle), and
 * tLOW:EXT = (TIMEOUTB + 1) x 2048 (this peripheral's own cumulative
 * stretch: tLOW:MEXT as a controller, tLOW:SEXT as a target).
 */
constexpr uint32_t st_i2c_timeout_divisor(bool idle) { return idle ? 4u : 2048u; }

/// The code for at least `us` microseconds, nullopt when twelve bits cannot
/// reach it at this kernel clock.
constexpr std::optional<uint16_t> st_i2c_timeout_code_for(uint32_t kernel_hz, uint32_t us, bool idle) {
    if (kernel_hz == 0u || us == 0u) {
        return {};
    }
    const uint64_t ticks = static_cast<uint64_t>(us) * kernel_hz / 1'000'000ULL;
    const uint32_t div = st_i2c_timeout_divisor(idle);
    const uint64_t units = (ticks + div - 1u) / div;
    if (units == 0u || units > 4096u) {
        return {};
    }
    return static_cast<uint16_t>(units - 1u);
}

/// What a code produces, in microseconds.
constexpr uint32_t st_i2c_timeout_us(uint32_t kernel_hz, uint16_t code, bool idle) {
    if (kernel_hz == 0u) {
        return 0;
    }
    const uint64_t ticks = (static_cast<uint64_t>(code) + 1u) * st_i2c_timeout_divisor(idle);
    return static_cast<uint32_t>(ticks * 1'000'000ULL / kernel_hz);
}

/// The SMBus addresses the chapter's own enables answer to (32.9.1).
inline constexpr uint8_t st_i2c_smbus_host_address = 0x08;     ///< SMBHEN
inline constexpr uint8_t st_i2c_smbus_device_default = 0x61;   ///< SMBDEN
inline constexpr uint8_t st_i2c_smbus_alert_response = 0x0C;   ///< ALERTEN
/// tTIMEOUT's two ends (table 175): a device that holds SCL low for less than
/// the first is not timed out, one that holds it past the second is.
inline constexpr uint32_t st_i2c_smbus_timeout_min_us = 25'000;
inline constexpr uint32_t st_i2c_smbus_timeout_max_us = 35'000;

// =============================================================================
// The transmitter's stall (ES0418 2.11.6, ES0298 2.12.8)
// =============================================================================

/// Whether a first byte written into an empty TXDR within two kernel cycles of
/// its request can stall the transmitter: the APB clock between 1.5 and 3
/// times the kernel clock. A byte loaded before the START, as the host does,
/// is never late.
constexpr bool st_i2c_transmit_stall_risk(uint32_t pclk_hz, uint32_t kernel_hz) {
    if (pclk_hz == 0u || kernel_hz == 0u) {
        return false;
    }
    const uint64_t p = pclk_hz;
    const uint64_t k = kernel_hz;
    return 2ULL * p >= 3ULL * k && p <= 3ULL * k;
}

// =============================================================================
// The resource's configuration (32.4.5, 32.9.1)
// =============================================================================

/// What the resource's configure() writes with PE clear: TIMINGR and the
/// configuring bits of CR1 (every bit but PE and the nine enables). The last
/// three are version 3's (RM0481 53.9.1): configure() refuses them on a
/// version 2, and the SMBus four and the wake on an instance without them
/// (has_smbus, wakes_from_stop).
struct StI2cConfig {
    StI2cTiming timing{};
    StI2cFilters filters{};
    bool no_stretch = false;        ///< NOSTRETCH: a target that never stretches (32.4.8)
    bool byte_control = false;      ///< SBC: target byte control
    bool general_call = false;      ///< GCEN: a target answering address 0x00
    bool wake_from_stop = false;    ///< WUPEN: needs a kernel clock that starts in Stop, and DNF = 0
    bool smbus_host = false;        ///< SMBHEN
    bool smbus_device = false;      ///< SMBDEN
    bool smbus_alert = false;       ///< ALERTEN
    bool pec = false;               ///< PECEN
    bool fast_plus = false;         ///< FMP: the 20 mA drive on the instance's pads
    bool addr_auto_clear = false;   ///< ADDRACLR (target mode)
    bool stop_auto_clear = false;   ///< STOPFACLR (target mode)
};

/// The chapter's rules on a configuration: SBC excludes NOSTRETCH (32.4.8's
/// caution), WUPEN needs DNF = 0 (32.9.1's note) and stretching (32.4.16's
/// caution).
constexpr bool st_i2c_config_valid(const StI2cConfig& c) {
    if (!st_i2c_timing_valid(c.timing) || !st_i2c_filters_valid(c.filters)) {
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

constexpr uint32_t st_i2c_cr1(const StI2cConfig& c) {
    uint32_t v = I2cV3Regs::Cr1::dnf.of(c.filters.digital);
    if (!c.filters.analog) {
        v |= I2cV3Regs::Cr1::anfoff;
    }
    if (c.no_stretch) {
        v |= I2cV3Regs::Cr1::nostretch;
    }
    if (c.byte_control) {
        v |= I2cV3Regs::Cr1::sbc;
    }
    if (c.general_call) {
        v |= I2cV3Regs::Cr1::gcen;
    }
    if (c.wake_from_stop) {
        v |= I2cV3Regs::Cr1::wupen;
    }
    if (c.smbus_host) {
        v |= I2cV3Regs::Cr1::smbhen;
    }
    if (c.smbus_device) {
        v |= I2cV3Regs::Cr1::smbden;
    }
    if (c.smbus_alert) {
        v |= I2cV3Regs::Cr1::alerten;
    }
    if (c.pec) {
        v |= I2cV3Regs::Cr1::pecen;
    }
    if (c.fast_plus) {
        v |= I2cV3Regs::Cr1::fmp;
    }
    if (c.addr_auto_clear) {
        v |= I2cV3Regs::Cr1::addraclr;
    }
    if (c.stop_auto_clear) {
        v |= I2cV3Regs::Cr1::stopfaclr;
    }
    return v;
}

/// OAR1 and OAR2 as one configuration (32.4.8).
struct StI2cAddressConfig {
    uint16_t own = 0;                             ///< OA1: 7-bit unshifted, or 10-bit
    StI2cAddressMode mode = StI2cAddressMode::seven_bit;
    bool enable = true;                           ///< OA1EN
    uint8_t second = 0;                           ///< OA2, 7-bit unshifted
    StI2cOa2Mask second_mask = StI2cOa2Mask::none;
    bool second_enable = false;                   ///< OA2EN
};

constexpr bool st_i2c_address_valid(uint16_t addr, StI2cAddressMode m) {
    return m == StI2cAddressMode::ten_bit ? addr <= 0x3FFu : addr <= 0x7Fu;
}

constexpr bool st_i2c_address_config_valid(const StI2cAddressConfig& c) {
    if (!st_i2c_address_valid(c.own, c.mode)) {
        return false;
    }
    if (c.second > 0x7Fu || !st_i2c_oa2_mask_valid(c.second_mask)) {
        return false;
    }
    return true;
}

// =============================================================================
// Pads
// =============================================================================

enum class StI2cSignal : uint8_t { scl, sda, smba };

/**
 * The two lines and the SMBus alert, each a pad with the alternate function
 * the part's data sheet gives it, and `speed`, the slew class of the pads
 * this end drives low: medium by default, because an open drain's rising
 * edge is the pull-up's whatever the class, and a flying wire is never
 * driven at the fastest one. `smba` may be left out: it is claimed only by a
 * program that arms the alert (claim_smba_pad()).
 */
template <typename Sel, typename Speed>
struct StI2cPins {
    Sel scl{};
    Sel sda{};
    Sel smba{};
    Speed speed = Speed::medium;

    constexpr bool has_alert() const { return smba.port != 0; }
};

template <typename C>
using StI2cPinsOf = StI2cPins<typename C::PinSel, typename C::PinSpeed>;

/// Both lines named, each pad one its chip can route the signal to, and no
/// two signals on one pad.
template <typename C>
constexpr bool st_i2c_pins_valid(uint8_t n, const StI2cPinsOf<C>& p) {
    if (!C::pad_carries(n, StI2cSignal::scl, p.scl) || !C::pad_carries(n, StI2cSignal::sda, p.sda)) {
        return false;
    }
    if (p.has_alert() && !C::pad_carries(n, StI2cSignal::smba, p.smba)) {
        return false;
    }
    const auto same = [](const auto& a, const auto& b) { return a.port == b.port && a.pin == b.pin; };
    return !same(p.scl, p.sda) && !(p.has_alert() && (same(p.scl, p.smba) || same(p.sda, p.smba)));
}

// =============================================================================
// The chip's table
// =============================================================================

/// A version whose CR1 holds the two automatic clears (RM0481 53.9.1).
template <typename R>
concept StI2cAutoClears = requires {
    R::Cr1::addraclr;
    R::Cr1::stopfaclr;
};
/// A version whose CR1 holds the pads' 20 mA drive; the other's is outside
/// the block, in the chip's SYSCFG.
template <typename R>
concept StI2cOwnFmPlus = requires { R::Cr1::fmp; };

/**
 * What a chip tells the drivers about its I2Cs, beside StChip (st/chip.hpp).
 * A family writes one table (Stm32g0I2c in stm32g0/i2c.hpp and its
 * siblings), and the host's model another (SimI2c). `n` is the instance's
 * number.
 *
 * Checked where the program's clock is in hand and not here:
 *
 *     static uint32_t kernel_begin<n>(Clock, KernelClock)
 *
 * turns on what the kernel clock needs and gives its rate now, 0 when this
 * clock task does not run it or it does not start. And, on a chip with DMA
 * engines alone:
 *
 *     static constexpr bool engine_carries<Engine, transmit>()   its beats are bytes and it can take the request
 *     static void     engine_start<Tx>(std::span<const uint8_t>) the channel known idle: no test
 *     static uint16_t engine_unsent<Tx>()       bytes the channel has still to read from memory
 *     static bool     engine_done<Rx>()         the whole block is in memory
 *     static uint16_t engine_unread<Rx>()       bytes the channel has still to read from RXDR
 *     static bool     engine_drained<Rx>(uint16_t want, uint32_t turns)
 *                                               `want` bytes read are in memory, waited for at most `turns` looks
 */
template <typename C>
concept I2cV2Chip = StChip<C> && (std::same_as<typename C::Regs, I2cV2Regs> || std::same_as<typename C::Regs, I2cV3Regs>) &&
                    requires(typename C::KernelClock k, const typename C::PinSel sel, uint32_t hz, bool on) {
    typename C::PinPull;
    { C::PinPull::none } -> std::convertible_to<typename C::PinPull>;
    { C::PinPull::up } -> std::convertible_to<typename C::PinPull>;
    /// The data sheet's tAF.
    { C::analog_filter } -> std::convertible_to<StI2cAnalogFilter>;
    /// The instance: is it there, where are its registers, its event line and
    /// its error line - the same one where the chip gives it one.
    { C::template present<1>() } -> std::same_as<bool>;
    { C::template regs<1>() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    { C::template event_irq<1>() } -> std::same_as<typename C::Irq>;
    { C::template error_irq<1>() } -> std::same_as<typename C::Irq>;
    /// Its bus clock gate, written and read, its reset pulse, and the rate of
    /// the bus its registers are on when the core runs at `hz`.
    C::template bus_clock<1>(on);
    { C::template bus_clock<1>() } -> std::same_as<bool>;
    C::template reset<1>();
    { C::bus_hz(hz) } -> std::same_as<uint32_t>;
    /// Its kernel clock: the family's codes, the one a program that names none
    /// gets, the selector written (false, nothing written, for a code this
    /// instance does not offer) and read; whether a code's rate moves with the
    /// core's, and to what; whether it starts by itself in Stop.
    { C::kernel_default } -> std::convertible_to<typename C::KernelClock>;
    { C::template kernel_clock<1>(k) } -> std::same_as<bool>;
    { C::template kernel_clock<1>() } -> std::same_as<typename C::KernelClock>;
    { C::kernel_moves(k) } -> std::same_as<bool>;
    { C::kernel_hz_at(k, hz) } -> std::same_as<uint32_t>;
    { C::kernel_wakes(k) } -> std::same_as<bool>;
    /// The implementation table's two rows that differ between instances: the
    /// SMBus half, and the wake from Stop with its EXTI line (0xFF: none).
    { C::template smbus<1>() } -> std::same_as<bool>;
    { C::template wakes<1>() } -> std::same_as<bool>;
    { C::template exti_line<1>() } -> std::same_as<uint8_t>;
    C::template wake_line<1>(on);
    /// Whether a pad carries a signal of the instance, and whether it has the
    /// 20 mA drive.
    { C::pad_carries(uint8_t{1}, StI2cSignal::scl, sel) } -> std::same_as<bool>;
    { C::pad_fast_plus(uint8_t{1}, sel) } -> std::same_as<bool>;
    /// The DMA's words: the owner its channels are claimed for, and the two
    /// request numbers.
    { C::dma_periph } -> std::convertible_to<DmaPeriph>;
    { C::template dma_rx_request<1>() } -> std::convertible_to<uint8_t>;
    { C::template dma_tx_request<1>() } -> std::convertible_to<uint8_t>;
};

// =============================================================================
// The resource
// =============================================================================

/**
 * One instance's registers as verbs: a family's I2c<n>. Each verb checks the
 * gate the register description puts on its field (the file header) and
 * answers false when the silicon would ignore the write. They are register
 * accesses a program makes from setup or from the active object that owns the
 * instance, never from two contexts at once. None waits but disable() and
 * cycle() (PE reading back, bounded).
 */
template <I2cV2Chip C, uint8_t n>
struct I2cV2 {
    static_assert(C::template present<n>(),
                  "brio I2c: this device has no such I2C instance, or its reference manual was not read "
                  "(the family's device_tables.hpp says which)");

    I2cV2() = delete;

    using Chip = C;
    using Regs = typename C::Regs;
    using Cr1 = typename Regs::Cr1;
    using Cr2 = typename Regs::Cr2;
    using Oar1 = typename Regs::Oar1;
    using Oar2 = typename Regs::Oar2;
    using Timeoutr = typename Regs::Timeoutr;
    using Isr = typename Regs::Isr;
    using KernelClock = typename C::KernelClock;

    static constexpr uint8_t index = n;
    static constexpr typename C::Irq event_irq = C::template event_irq<n>();
    static constexpr typename C::Irq error_irq = C::template error_irq<n>();
    /// One line carries the events and the errors (32.6 leaves it to the
    /// chip): isr() then answers for both.
    static constexpr bool one_line = event_irq == error_irq;
    /// The implementation table's rows (32.3).
    static constexpr bool has_smbus = C::template smbus<n>();
    static constexpr bool wakes_from_stop = C::template wakes<n>();
    static constexpr uint8_t exti_line = C::template exti_line<n>();
    static constexpr bool has_auto_clear = StI2cAutoClears<Regs>;

    [[gnu::always_inline]] static auto& regs() { return C::template regs<n>(); }
    static constexpr uint8_t dma_rx_request() { return C::template dma_rx_request<n>(); }
    static constexpr uint8_t dma_tx_request() { return C::template dma_tx_request<n>(); }
    static volatile void* tx_address() { return &regs().TXDR; }
    static volatile void* rx_address() { return &regs().RXDR; }

    // ---- the gate, the reset, the kernel clock ---------------------------------
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    /// The RCC's pulse: every register at its reset value.
    static void reset() { C::template reset<n>(); }
    /// False, nothing written, for a code this instance does not offer.
    static bool kernel_clock(KernelClock k) { return C::template kernel_clock<n>(k); }
    static KernelClock kernel_clock() { return C::template kernel_clock<n>(); }

    // ---- the enable (32.4.6) ----------------------------------------------------
    static bool enabled() { return (regs().CR1 & Cr1::pe) != 0u; }
    static void enable() { regs().CR1 = regs().CR1 | Cr1::pe; }
    /// 32.4.6's first two steps: PE written 0 and read back 0 (at most `spins`
    /// reads), which also keeps it low the three APB cycles the chapter asks.
    /// Releases both lines and resets the state machines and every flag;
    /// keeps the configuration. False when PE would not read back clear.
    static bool disable(uint32_t spins = 1000u) {
        regs().CR1 = regs().CR1 & ~Cr1::pe;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().CR1 & Cr1::pe) == 0u) {
                return true;
            }
        }
        return false;
    }
    /// 32.4.6's whole sequence: write 0, read 0, write 1.
    static bool cycle() {
        const bool ok = disable();
        enable();
        return ok;
    }

    /// The RCC's reset with the configuration written back: what cycle() does,
    /// and the DMA requests the block still holds taken away with it, which PE
    /// does not do. PE ends as it was.
    static void restart() {
        const uint32_t control = regs().CR1;
        const uint32_t times = regs().TIMINGR;
        const uint32_t own = regs().OAR1;
        const uint32_t second = regs().OAR2;
        const uint32_t limits = has_smbus ? uint32_t{regs().TIMEOUTR} : 0u;
        reset();
        regs().TIMINGR = times;
        // The fields first, each enable after the fields it locks.
        regs().OAR1 = own & ~Oar1::oa1en;
        regs().OAR1 = own;
        regs().OAR2 = second & ~Oar2::oa2en;
        regs().OAR2 = second;
        if constexpr (has_smbus) {
            regs().TIMEOUTR = limits & ~(Timeoutr::timouten | Timeoutr::texten);
            regs().TIMEOUTR = limits;
        }
        regs().CR1 = control & ~Cr1::pe;
        regs().CR1 = control;
    }

    // ---- configuration (PE-gated) -------------------------------------------------
    /// TIMINGR and CR1's configuring bits in two stores, the enables and PE
    /// kept at zero. False, nothing written, with PE set, for a configuration
    /// the chapter or this version refuses, and for the SMBus bits or WUPEN on
    /// an instance without that half, which holds them at 0 (32.9.1).
    static bool configure(const StI2cConfig& c) {
        if (enabled() || !st_i2c_config_valid(c)) {
            return false;
        }
        if (!has_auto_clear && (c.addr_auto_clear || c.stop_auto_clear)) {
            return false;
        }
        if (!StI2cOwnFmPlus<Regs> && c.fast_plus) {
            return false;
        }
        if (!has_smbus && (c.smbus_host || c.smbus_device || c.smbus_alert || c.pec)) {
            return false;
        }
        if (!wakes_from_stop && c.wake_from_stop) {
            return false;
        }
        regs().TIMINGR = st_i2c_timingr(c.timing);
        regs().CR1 = st_i2c_cr1(c);
        return true;
    }
    static bool timing(const StI2cTiming& t) {
        if (enabled() || !st_i2c_timing_valid(t)) {
            return false;
        }
        regs().TIMINGR = st_i2c_timingr(t);
        return true;
    }
    static StI2cTiming timing() { return st_i2c_timing_of(regs().TIMINGR); }
    static uint32_t timing_reg() { return regs().TIMINGR; }
    static bool filters(const StI2cFilters& f) {
        if (enabled() || !st_i2c_filters_valid(f)) {
            return false;
        }
        uint32_t v = regs().CR1 & ~(Cr1::anfoff | Cr1::dnf);
        v |= Cr1::dnf.of(f.digital);
        if (!f.analog) {
            v |= Cr1::anfoff;
        }
        regs().CR1 = v;
        return true;
    }
    static StI2cFilters filters() {
        const uint32_t v = regs().CR1;
        return StI2cFilters{(v & Cr1::anfoff) == 0u, static_cast<uint8_t>(Cr1::dnf.in(v))};
    }
    static bool no_stretch(bool on) {
        if (enabled()) {
            return false;
        }
        bit(Cr1::nostretch, on);
        return true;
    }
    static bool no_stretch() { return (regs().CR1 & Cr1::nostretch) != 0u; }
    /// FMP (RM0481 53.9.1): the 20 mA drive on the pads this instance uses.
    /// False, nothing written, with PE set: the silicon keeps the bit as it is
    /// then, up or down (measured on an STM32H562; 53.9.1 does not say it).
    static bool fast_plus(bool on)
        requires StI2cOwnFmPlus<Regs>
    {
        if (enabled()) {
            return false;
        }
        bit(Cr1::fmp, on);
        return true;
    }
    static bool fast_plus()
        requires StI2cOwnFmPlus<Regs>
    {
        return (regs().CR1 & Cr1::fmp) != 0u;
    }

    // ---- configuration (not PE-gated) ----------------------------------------------
    /// SBC: 32.4.8 allows it with PE clear, the target not addressed, or at
    /// ADDR; refused with NOSTRETCH set (its caution).
    static bool byte_control(bool on) {
        if (on && no_stretch()) {
            return false;
        }
        bit(Cr1::sbc, on);
        return true;
    }
    static bool byte_control() { return (regs().CR1 & Cr1::sbc) != 0u; }
    static void general_call(bool on) { bit(Cr1::gcen, on); }
    static bool general_call() { return (regs().CR1 & Cr1::gcen) != 0u; }
    /// ADDRACLR and STOPFACLR (RM0481 53.9.1): ADDR, STOPF kept clear by
    /// hardware.
    static void auto_clear(bool addr, bool stop)
        requires has_auto_clear
    {
        uint32_t v = regs().CR1 & ~(Cr1::addraclr | Cr1::stopfaclr);
        if (addr) {
            v |= Cr1::addraclr;
        }
        if (stop) {
            v |= Cr1::stopfaclr;
        }
        regs().CR1 = v;
    }
    static bool addr_auto_clear()
        requires has_auto_clear
    {
        return (regs().CR1 & Cr1::addraclr) != 0u;
    }
    static bool stop_auto_clear()
        requires has_auto_clear
    {
        return (regs().CR1 & Cr1::stopfaclr) != 0u;
    }
    /// WUPEN and the instance's EXTI line. False, nothing written, on an
    /// instance that does not wake, and while one of 32.4.16's three
    /// conditions is missing: a kernel clock that starts in Stop, DNF = 0000
    /// (which the silicon enforces, 32.9.1), stretching on.
    static bool wake_from_stop(bool on) {
        if constexpr (!wakes_from_stop) {
            (void)on;
            return false;
        } else {
            if (on && ((regs().CR1 & (Cr1::dnf | Cr1::nostretch)) != 0u || !C::kernel_wakes(kernel_clock()))) {
                return false;
            }
            bit(Cr1::wupen, on);
            C::template wake_line<n>(on);
            return true;
        }
    }
    static bool wake_from_stop() {
        if constexpr (!wakes_from_stop) {
            return false;
        } else {
            return (regs().CR1 & Cr1::wupen) != 0u;
        }
    }

    // ---- own addresses (32.9.3, 32.9.4) --------------------------------------------
    /// OAR1 and OAR2, each with its enable taken down alone first (its fields
    /// are writable only with the enable clear), then written, then enabled as
    /// asked.
    static bool addresses(const StI2cAddressConfig& c) {
        if (!st_i2c_address_config_valid(c)) {
            return false;
        }
        regs().OAR1 = regs().OAR1 & ~Oar1::oa1en;
        regs().OAR2 = regs().OAR2 & ~Oar2::oa2en;
        const uint32_t o1 = c.mode == StI2cAddressMode::ten_bit
                                ? (Oar1::oa1.of(c.own) | Oar1::oa1mode)
                                : Oar1::oa1.of(static_cast<uint32_t>(c.own) << 1);
        regs().OAR1 = o1;
        if (c.enable) {
            regs().OAR1 = o1 | Oar1::oa1en;
        }
        const uint32_t o2 = Oar2::oa2.of(c.second) | Oar2::oa2msk.of(static_cast<uint32_t>(c.second_mask));
        regs().OAR2 = o2;
        if (c.second_enable) {
            regs().OAR2 = o2 | Oar2::oa2en;
        }
        return true;
    }
    static uint32_t oar1() { return regs().OAR1; }
    static uint32_t oar2() { return regs().OAR2; }
    static uint8_t own_address() { return static_cast<uint8_t>((regs().OAR1 >> 1) & 0x7Fu); }
    static uint16_t own_address10() { return static_cast<uint16_t>(Oar1::oa1.in(regs().OAR1)); }
    /// Whether the block is configured as a target: an own address enabled or
    /// the general call answered, three bits a controller leaves at their reset
    /// value of zero. The one way a host and a client on one instance are told
    /// apart.
    static bool holds_target() {
        return (regs().OAR1 & Oar1::oa1en) != 0u || (regs().OAR2 & Oar2::oa2en) != 0u || general_call();
    }

    // ---- the controller's transfer (32.4.9, 32.9.2) ----------------------------------
    /// The CR2 word for one transfer, nullopt when the chapter refuses it:
    /// nothing of CR2 moves while START stands (32.9.2's notes), an address
    /// must fit its mode, and AUTOEND has no effect under RELOAD (32.4.7's
    /// caution) so the pair is a caller's mistake.
    [[gnu::always_inline]] static std::optional<uint32_t> cr2_word(
        uint16_t addr, bool read, uint8_t nbytes, bool auto_end, bool reload = false,
        StI2cAddressMode mode = StI2cAddressMode::seven_bit, bool head10_read_only = false) {
        if (starting()) {
            return {};
        }
        if (!st_i2c_address_valid(addr, mode) || (reload && auto_end)) {
            return {};
        }
        uint32_t v = Cr2::nbytes.of(nbytes);
        if (mode == StI2cAddressMode::ten_bit) {
            v |= Cr2::sadd.of(addr) | Cr2::add10;
            if (head10_read_only) {
                v |= Cr2::head10r;
            }
        } else {
            v |= Cr2::sadd.of(static_cast<uint32_t>(addr) << 1);
        }
        if (read) {
            v |= Cr2::rd_wrn;
        }
        if (auto_end) {
            v |= Cr2::autoend;
        }
        if (reload) {
            v |= Cr2::reload;
        }
        return v;
    }
    /// The word without START, for a caller that launches later.
    static bool transfer(uint16_t addr, bool read, uint8_t nbytes, bool auto_end, bool reload = false,
                         StI2cAddressMode mode = StI2cAddressMode::seven_bit, bool head10_read_only = false) {
        const auto v = cr2_word(addr, read, nbytes, auto_end, reload, mode, head10_read_only);
        if (!v) {
            return false;
        }
        regs().CR2 = *v;
        return true;
    }
    /// The same word with START in ONE store: the only correct repeated
    /// START. At TC the transfer is complete and unterminated (32.4.7), and
    /// a store raising AUTOEND before START would ask for its end (32.9.2:
    /// AUTOEND sends a STOP once NBYTES are transferred, and they are).
    [[gnu::always_inline]] static bool transfer_now(uint16_t addr, bool read, uint8_t nbytes, bool auto_end,
                                                    bool reload = false,
                                                    StI2cAddressMode mode = StI2cAddressMode::seven_bit,
                                                    bool head10_read_only = false) {
        const auto v = cr2_word(addr, read, nbytes, auto_end, reload, mode, head10_read_only);
        if (!v) {
            return false;
        }
        regs().CR2 = *v | Cr2::start;
        return true;
    }
    static void start() { regs().CR2 = regs().CR2 | Cr2::start; }
    [[gnu::always_inline]] static bool starting() { return (regs().CR2 & Cr2::start) != 0u; }
    static void stop() { regs().CR2 = regs().CR2 | Cr2::stop; }
    /// A controller transfer's end moved to its next byte: NBYTES 1 with
    /// AUTOEND and STOP in one CR2 store, RELOAD cleared, the address and the
    /// direction kept. Legal once START has cleared (32.9.2: NBYTES may not
    /// change while START is set). In a read the byte then received is the
    /// last: NACKed and followed by the STOP (32.9.2's NACK bit,
    /// "automatically generated after last byte preceding STOP").
    static void end_after_next_byte() {
        regs().CR2 = (regs().CR2 & ~(Cr2::nbytes | Cr2::reload | Cr2::start)) | Cr2::nbytes.of(1u) | Cr2::autoend |
                     Cr2::stop;
    }
    /// NBYTES rewritten (with RELOAD and AUTOEND): what clears TCR (32.4.7).
    static bool reload(uint8_t nbytes, bool more, bool auto_end) {
        if (nbytes == 0u || (more && auto_end)) {
            return false;
        }
        uint32_t v = regs().CR2 & ~(Cr2::nbytes | Cr2::reload | Cr2::autoend);
        v |= Cr2::nbytes.of(nbytes);
        if (more) {
            v |= Cr2::reload;
        }
        if (auto_end) {
            v |= Cr2::autoend;
        }
        regs().CR2 = v;
        return true;
    }
    static uint8_t nbytes() { return static_cast<uint8_t>(Cr2::nbytes.in(regs().CR2)); }
    static uint32_t cr2() { return regs().CR2; }
    /// CR2.NACK (target mode): a NACK after the byte being received. A bit
    /// software sets and the hardware clears: false writes nothing.
    static void nack_next(bool on) {
        if (on) {
            regs().CR2 = regs().CR2 | Cr2::nack;
        }
    }
    /// CR2.PECBYTE, cleared by the hardware too. Refused under RELOAD, where
    /// it has no effect (32.9.2), and on an instance without SMBus.
    static bool pec_byte(bool on) {
        if (on && (!has_smbus || (regs().CR2 & Cr2::reload) != 0u)) {
            return false;
        }
        if (on) {
            regs().CR2 = regs().CR2 | Cr2::pecbyte;
        }
        return true;
    }
    static uint8_t pec() { return static_cast<uint8_t>(regs().PECR & Regs::Pecr::pec); }
    /// ES0298 2.12.1: in 10-bit controller mode a first address byte nobody
    /// acknowledges leaves START standing beside NACKF, and no new transfer can
    /// be launched. The escape is the erratum's: wait for STOPF, then cycle().
    /// The host's Request is 7-bit and cannot reach it.
    static bool ten_bit_nack_stuck() { return flag(Isr::nackf) && starting(); }

    // ---- data -----------------------------------------------------------------------
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().RXDR); }
    /// TXDR may be written only with TXE set (32.9.11).
    [[gnu::always_inline]] static void data(uint8_t v) { regs().TXDR = v; }
    /// TXE written to one: TXDR flushed (32.9.7).
    [[gnu::always_inline]] static void flush_tx() { regs().ISR = Isr::txe; }
    /// TXIS written to one, which the silicon takes with NOSTRETCH set
    /// alone (32.9.7): a TXIS event for a NOSTRETCH target's first byte.
    static void raise_txis() { regs().ISR = Isr::txis | Isr::txe; }

    // ---- flags and enables -----------------------------------------------------------
    [[gnu::always_inline]] static uint32_t flags() { return regs().ISR; }
    [[gnu::always_inline]] static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    [[gnu::always_inline]] static void clear(uint32_t icr_mask) { regs().ICR = icr_mask; }
    [[gnu::always_inline]] static bool busy() { return flag(Isr::busy); }
    static bool host_reads() { return flag(Isr::dir); }
    /// ADDCODE: the matched address, 7-bit (in 10-bit mode the header and
    /// the address's two MSBs, 32.9.7).
    static uint8_t matched_address() { return static_cast<uint8_t>(Isr::addcode.in(regs().ISR)); }
    static void interrupt(uint32_t mask, bool on) { bit(mask & StI2cInterrupt::all, on); }
    static uint32_t interrupts() { return regs().CR1 & StI2cInterrupt::all; }
    /// The seven interrupt enables and the two DMA enables as one word in
    /// one store, every one of the nine not named going down; none is gated
    /// by PE (32.9.1), and the rest of CR1 is kept as it reads.
    [[gnu::always_inline]] static void enables(uint32_t word) {
        constexpr uint32_t mine = StI2cInterrupt::all | StI2cDmaEnable::both;
        regs().CR1 = (regs().CR1 & ~mine) | (word & mine);
    }
    /// The event line's pending status: the flags whose enables are up.
    [[gnu::always_inline]] static uint32_t pending_events() {
        const uint32_t en = regs().CR1;
        const uint32_t st = regs().ISR;
        return st & event_mask(en);
    }
    /// The error line's pending status: the six errors while ERRIE is up.
    [[gnu::always_inline]] static uint32_t pending_errors() {
        return (regs().CR1 & Cr1::errie) != 0u ? (regs().ISR & StI2cFlag::errors) : 0u;
    }
    /// Both, for the one line of a chip that has one.
    [[gnu::always_inline]] static uint32_t pending() {
        const uint32_t en = regs().CR1;
        const uint32_t st = regs().ISR;
        return st & (event_mask(en) | ((en & Cr1::errie) != 0u ? StI2cFlag::errors : 0u));
    }

    // ---- DMA (32.7) -------------------------------------------------------------------
    static void dma_transmit(bool on) { bit(Cr1::txdmaen, on); }
    static void dma_receive(bool on) { bit(Cr1::rxdmaen, on); }
    static bool dma_transmit() { return (regs().CR1 & Cr1::txdmaen) != 0u; }
    static bool dma_receive() { return (regs().CR1 & Cr1::rxdmaen) != 0u; }

    // ---- SMBus time-outs (32.9.6) --------------------------------------------------------
    /// TIMEOUTR whole: TIMEOUTA with TIDLE and its enable, TIMEOUTB with its
    /// enable. The fields are written with both enables down first (each is
    /// writable only with its enable clear), then the enables. False, nothing
    /// written, on an instance without SMBus, whose TIMEOUTR is "forced by
    /// hardware to 0", and for a code of more than twelve bits.
    static bool timeouts(uint16_t code_a, bool idle, bool enable_a, uint16_t code_b, bool enable_b) {
        if (!has_smbus || code_a > 0xFFFu || code_b > 0xFFFu) {
            return false;
        }
        const uint32_t fields = Timeoutr::timeouta.of(code_a) | (idle ? Timeoutr::tidle.mask : 0u) |
                                Timeoutr::timeoutb.of(code_b);
        regs().TIMEOUTR = regs().TIMEOUTR & ~(Timeoutr::timouten | Timeoutr::texten);
        regs().TIMEOUTR = fields;
        regs().TIMEOUTR = fields | (enable_a ? Timeoutr::timouten.mask : 0u) | (enable_b ? Timeoutr::texten.mask : 0u);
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

    /// The flags an enable word lets through to the event line. TXIE, RXIE,
    /// ADDRIE, NACKIE, STOPIE and TCIE sit at the positions of the flags they
    /// gate (32.9.1, 32.9.7), and TCIE also gates TCR one bit up, so the
    /// enables are the mask.
    [[gnu::always_inline]] static uint32_t event_mask(uint32_t en) {
        constexpr uint32_t in_place = StI2cInterrupt::all & ~StI2cInterrupt::error;
        static_assert(in_place == (Isr::txis | Isr::rxne | Isr::addr | Isr::nackf | Isr::stopf | Isr::tc),
                      "the six enables sit where their flags sit");
        static_assert((Cr1::tcie << 1) == Isr::tcr, "TCR sits one above TC");
        return (en & in_place) | ((en & Cr1::tcie) << 1);
    }
};

/// A DMA transfer error mid-tenure, or a receive channel found short at the
/// STOP, as a BusDone status: the code after i2c_bus.hpp's four wire codes.
inline constexpr uint8_t st_i2c_dma_fault = bus_engine_status + 4;

/// How a task sets its port up, for the init() that takes it all at once; the
/// other init() takes the first two and the last by position.
template <typename C>
struct StI2cSetup {
    /// The clock TIMINGR is solved against.
    typename C::KernelClock kernel = C::kernel_default;
    StI2cFilters filters{};
    /// The pads' own pull-ups, some 40 kOhm: enough for a short wire at the
    /// standard speed, and no substitute for a bus's resistors. init() turns
    /// them on and does not wait for the wires to rise, some microseconds on a
    /// short one: a request made before that finds a line low and is answered
    /// i2c_line_held.
    bool internal_pull_up = false;
    /// The bus's edges and measured tSYNC; nullopt means the standard's limits,
    /// and each speed a ceiling.
    std::optional<StI2cBusTiming> bus{};
};

/// The two engines on two channels - two streams, on a controller that has
/// them.
template <typename Tx, typename Rx>
constexpr bool st_i2c_engines_distinct() {
    if constexpr (!Tx::present || !Rx::present) {
        return true;
    } else if constexpr (requires { Tx::stream != Rx::stream; }) {
        return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
    } else {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    }
}

// =============================================================================
// The host task
// =============================================================================

/**
 * A family's I2cHost<n, pins, TxEngine, RxEngine>: the transfer task
 * util/i2c_bus.hpp drives (which owns arbitration, the pending queue, replies
 * and the per-bus timeout). This task owns the wire: the address phase, the
 * repeated START of a write-then-read, the byte pump and the status
 * vocabulary. One request is one tenure:
 *
 *   write            tx set, rx_len 0    S addr+W data... P
 *   read             tx_len 0, rx set    S addr+R data... P
 *   write-then-read  both                S addr+W tx... Sr addr+R rx... P
 *   probe            both empty          S addr+W P
 *
 * Always asynchronous when the wire moves: start() returns false and a
 * TransferDone follows from a vector.
 *
 * THE STATE MACHINE IS 32.4.9's and the flags do most of it. A write half
 * that a read half follows runs with AUTOEND = 0, so TC rises with SCL
 * stretched and START set there is the repeated START (32.9.2); every
 * other shape runs with AUTOEND = 1 and the hardware sends the STOP. The
 * completion edge is STOPF in every shape, the NACKs included: a controller
 * transmitter that receives a NACK sends a STOP by itself (32.4.9), so one
 * exit path serves the whole vocabulary.
 *
 * WHAT A BYTE COSTS. The block has one TXDR and one RXDR and no FIFO, so the
 * pump is one interrupt a data byte; the byte counter and AUTOEND frame the
 * tenure, so the frame costs no interrupt but the STOP's. Around the byte:
 *   - THE FIRST BYTE IS LOADED BEFORE THE START, under either engine. TXDR
 *     takes a write only with TXE set (32.9.11) and moves to the shifter at
 *     the address's acknowledge (32.4.7), so start() flushes TXDR and stores a
 *     write half's first byte: the TXIS that would have asked for it never
 *     rises. The store also takes down a TXIS a failed tenure left standing.
 *   - THE LAST BYTE IS READ AT THE STOP. RXIE goes down once the second-to-
 *     last byte is taken; the last one, which the controller NACKs and
 *     follows with the STOP under AUTOEND, waits in RXDR for the STOPF entry.
 *   - THE NACK IS READ AT THE STOP. NACKIE stays down: the STOP after every
 *     NACK is the tenure's edge anyway.
 * So a write of N bytes takes N interrupts (N - 1 TXIS and STOPF), a read of
 * N takes N, a write of M then a read of N takes M + N (M - 1 TXIS, TC,
 * N - 1 RXNE, STOPF), a register read of one byte two, a probe one.
 *
 * THE VOCABULARY, produced on the wire and read at STOPF:
 *   i2c_nack_addr   NACKF with nothing of the half's data gone out: a read
 *                   half's always (a controller receiver is never NACKed
 *                   on data), a write half's when the first byte never left
 *                   TXDR and nothing followed it
 *   i2c_nack_data   NACKF after a data byte went to the shifter
 *   i2c_arb_lost    ARLO: the silicon has released the bus and switched to
 *                   target mode (32.4.17), no STOP is ours and none comes
 *   i2c_bus_error   start()'s synchronous answer for a START still standing
 *   i2c_dma_fault   a DMA channel reported an error mid-tenure (the tenure
 *                   ended on the wire, completing at STOPF), or the receive
 *                   channel stood short of the read at STOPF
 *
 * THE ENABLES ARE THE TENURE'S, ONE STORE EACH WAY: start() writes the
 * interrupt and DMA enables the tenure's shape asks for in a single CR1
 * store, finish() puts them back to ERRIE alone.
 *
 * THE TWO OPTIONAL ENGINE SLOTS default to the empty engine and every DMA
 * branch folds away. With engines named, the data may ride the DMA - the
 * transmit channel feeds TXDR on TXIS, the receive channel empties RXDR on
 * RXNE (32.7) - while the address, the repeated START and the end stay on the
 * interrupt. The program names the mechanism per Request (util/i2c_bus.hpp):
 * `interrupt`, the default, puts both halves on the pump; `dma` puts every
 * half the engines can carry on them at any length, but a write's first byte
 * and a half with no buffer. `dma` with no engines bound is refused,
 * i2c_rejected with nothing on the wire. Both engines are armed for their
 * errors alone: STOPF is the edge, so a tenure costs the I2C's interrupts and
 * no DMA one. Both arm at the level of a channel that only slows when starved
 * (docs/design/dma.md): a byte the receive channel has not taken leaves RXNE
 * up and the next one waits in the shifter with SCL stretched (32.4.7), over
 * every byte but the read's last. That one has no next byte to stretch for,
 * and the STOPF entry settles it (settle_late_read()).
 *
 * A CLOCK SWITCH: TIMINGR is solved against the kernel clock, so a host on a
 * clock that moves with the core is re-solved by commit() and one on an
 * independent clock is not.
 */
template <I2cV2Chip C, uint8_t n, StI2cPinsOf<C> pins, typename TxEngine = typename C::NoEngine,
          typename RxEngine = typename C::NoEngine>
class I2cV2Host {
    using S = I2cV2<C, n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine from the "
                  "family's dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read tenure needs "
                  "both directions inside one tenure");
    static_assert(st_i2c_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    static_assert([] {
        if constexpr (TxEngine::present && RxEngine::present) {
            return C::template engine_carries<TxEngine, true>() && C::template engine_carries<RxEngine, false>();
        } else {
            return true;
        }
    }(), "brio I2cHost: an engine cannot carry this I2C's request - its beats must be bytes and, on a "
         "controller whose requests are wired to its channels, its place must be the request's own");
    static_assert(C::template engine_claimed<TxEngine, DmaOwner<C::dma_periph, n, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<RxEngine, DmaOwner<C::dma_periph, n, DmaSignal::rx>>());
    static_assert(st_i2c_pins_valid<C>(n, pins),
                  "brio I2cHost: these pads are not this I2C's bus - SCL and SDA must both be named, and they and "
                  "an SMBA when named must be bonded pads that carry the signal, no two of them one pad");

    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;
    using SmbaPin = typename C::template Pad<(pins.has_alert() ? pins.smba : pins.scl)>;
    using EventLine = StLine<typename C::Chip, S::event_irq>;
    using ErrorLine = StLine<typename C::Chip, S::error_irq>;

public:
    I2cV2Host() = delete;

    using Resource = S;
    using KernelClock = typename C::KernelClock;
    using Setup = StI2cSetup<C>;

    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. A foreign START taken
    /// between start()'s read of BUSY and the START this host sets parks
    /// that START behind the other tenure, BUSY standing, until a STOP
    /// (docs/design/i2c-bus.md, "The per-bus timeout"): a tenure that never
    /// ends leaves the request to the arbiter's timeout.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr StI2cPinsOf<C> pin_pads = pins;
    /// Are DMA engines bound (both slots name one)?
    static constexpr bool has_engines = TxEngine::present;
    /// Can this host run a request on the engines? The contract's name for
    /// has_engines: `dma` on a host where this is false is answered
    /// i2c_rejected by start().
    static constexpr bool has_dma = has_engines;
    /// Looks at the receive channel the STOPF entry gives a beat already under
    /// way (settle_late_read()). A beat in flight is one read of RXDR and one
    /// write into memory, and what can hold it is the other channels' beats
    /// ahead of it. A look costs C::poll_turn_cycles core cycles at least, so 64
    /// are 192 or more; fifteen other channels, each with eight cycles of
    /// burst ahead of the beat, are 120, an estimate the code does not enforce:
    /// a channel starved longer answers i2c_dma_fault, never a short buffer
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
        StI2cSpeed speed = StI2cSpeed::standard_100k;
        /// Which mechanism moves the data halves (util/i2c_bus.hpp): the
        /// interrupt by default, the engines under `dma`; `dma` on a host with
        /// no engines is answered i2c_rejected. In the padding after `speed`.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(void*) != 4u || sizeof(Request) == 28u, "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------------

    /**
     * Bring the instance up as a bus host. Main context, after the clock
     * task's init(); it leaves the instance's lines enabled with ERRIE alone
     * armed, the pads open drain in their alternate function. It waits for
     * nothing but an oscillator the kernel clock needs and nobody runs.
     *
     * The three speeds' TIMINGR values are resolved here (and at
     * commit()); Fm or Fm+ when the kernel clock cannot produce it is
     * marked unreachable, and a Request naming it is answered i2c_rejected
     * (speed_ok() says which). Sm is the Request's default speed, so a
     * kernel clock that cannot produce Sm is refused here, where the choice
     * is made, rather than at every request that leaves `speed` alone. Above
     * 204.8 MHz Sm needs a bus that states its edges: against the standard's
     * worst rise time the setup condition asks 1250 ns of tSCLDEL, and the
     * field holds 16 x 16 kernel periods. False when Sm is not reachable, the
     * instance does not offer the kernel clock, or the clock does not run.
     */
    template <typename Clock>
    static bool init(Clock clock, const Setup& setup) {
        static_assert(StChipClock<C, Clock>);
        static_assert(clock_follows<Clock, I2cV2Host>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it among its "
                      "Users: its TIMINGR table would go stale on a clock change");
        wait_ = C::template delay_bound<Clock>;         // unstick()'s half bits, on this clock's own record
        st_.fall_per_us = delay_fall_per_us<Clock>();   // judge_wire()'s floor through a crystal's fall
        st_.phase = Phase::idle;                        // from here on a vector of a former life ends nothing
        const uint32_t kernel_hz = C::template kernel_begin<n>(clock, setup.kernel);
        if (kernel_hz == 0u) {
            return false;
        }
        S::bus_clock(true);
        S::reset();
        if (!S::kernel_clock(setup.kernel)) {
            return false;
        }
        st_.setup = setup;
        st_.core_hz = clock_hz(clock);
        st_.core_rate = delay_rate(st_.core_hz);
        solve(kernel_hz);
        if (!speed_ok(StI2cSpeed::standard_100k)) {
            return false;
        }
        st_.applied = StI2cSpeed::standard_100k;
        st_.unanswered = false;
        StI2cConfig c{};
        c.timing = timing_of(StI2cSpeed::standard_100k);
        c.filters = setup.filters;
        if (!S::configure(c)) {
            return false;
        }
        // The pads before PE: a line the block sees low while its pads are still
        // someone else's would read as a START, and BUSY would stand with no
        // STOP to come.
        claim_pads();
        S::enable();
        if constexpr (has_dma) {
            C::template arm_engine<TxEngine>(S::tx_address(), S::dma_tx_request(), C::dma_level_waits, C::dma_irq_error);
            C::template arm_engine<RxEngine>(S::rx_address(), S::dma_rx_request(), C::dma_level_waits, C::dma_irq_error);
        }
        st_.status = i2c_ok;
        st_.berr = 0;
        st_.late = 0;
        S::enables(idle_enables);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq)> event_vector{};
        EventLine::take(st_.event_line);
        if constexpr (!S::one_line) {
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq)> error_vector{};
            ErrorLine::take(st_.error_line);
        }
        return true;
    }
    template <typename Clock>
    static bool init(Clock clock, KernelClock kernel = C::kernel_default, const StI2cFilters& f = {},
                     std::optional<StI2cBusTiming> bus = {}) {
        return init(clock, Setup{.kernel = kernel, .filters = f, .bus = bus});
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock
    /// lists. What a rate moves is the core rate the time-outs count in and,
    /// on a kernel clock that moves with the core, the three speeds' TIMINGR
    /// values. On any other, commit() writes no register and cycles no PE.
    ///
    /// serves() is true for every rate: a speed the new rate cannot make
    /// is marked unreachable and refused per request afterwards
    /// (speed_ok()), Sm included. prepare() answers busy while a tenure is in
    /// flight and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; ready also for a host
    /// that does not hold the block (never brought up, released, or the
    /// instance an I2cClient's), whose commit() and fail_over() touch neither
    /// the block nor a figure.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return holds_block() && !idle() ? ClockReady::busy : ClockReady::ready; }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed its requester the
    /// answer clock_lost_status, told once by clock_lost(); then commit(),
    /// which now finds the bus idle. Main context; recover()'s own bounded
    /// waits.
    static bool fail_over(uint32_t hz) {
        if (!holds_block()) {
            return true;   // not running: nothing to cut, nothing to follow
        }
        bool cut = false;
        {
            // The decision under the mask, the work after it: the vector tests
            // the state before it ends a transfer, so the transfer gets one
            // answer, never two.
            typename C::Guard guard;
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
    /// The core has reached `hz`: on a kernel clock that moves with it, the
    /// three speeds solved again and the one in force applied - a PE cycle,
    /// which is why the bus must be idle (prepare()'s ready). Main context;
    /// speed_ok() answers afterwards.
    static void commit(uint32_t hz) {
        if (!holds_block()) {
            return;
        }
        st_.core_hz = hz;
        st_.core_rate = delay_rate(hz);
        if (!C::kernel_moves(st_.setup.kernel)) {
            return;
        }
        solve(C::kernel_hz_at(st_.setup.kernel, hz));
        if (st_.applied != none_applied && speed_ok(st_.applied)) {
            change_speed(st_.applied);
        } else {
            st_.applied = none_applied;
        }
    }

    /// Can this kernel clock produce that speed at all?
    static bool speed_ok(StI2cSpeed s) { return st_.valid[static_cast<uint8_t>(s)]; }
    /// What a speed runs at on this bus by the arithmetic: exact on a bus
    /// whose tSYNC init() was told, on an unmeasured one the fastest any
    /// wire makes.
    static uint32_t scl_hz(StI2cSpeed s) {
        return st_i2c_scl_hz(C::analog_filter, st_.ker_hz, timing_of(s), st_.setup.filters,
                             st_.setup.bus ? *st_.setup.bus : st_i2c_bus_timing(s));
    }
    static StI2cTiming timing_of(StI2cSpeed s) { return st_.table[static_cast<uint8_t>(s)]; }
    /// The rate the arithmetic divides: the kernel clock.
    static uint32_t kernel_hz() { return st_.ker_hz; }
    /// The rate of the bus the registers are on, at the core rate the host was
    /// last given: with kernel_hz(), st_i2c_transmit_stall_risk()'s question.
    static uint32_t reference_hz() { return C::bus_hz(st_.core_hz); }

    /// The Fm+ drive: the pads' 20 mA sink, which a bus of strong pull-ups
    /// needs to reach a low level (docs/st/i2c_v2.md says when). The program's
    /// to raise, from the main context after init() (which starts with it down)
    /// and between tenures: on version 3 the bit is the block's own and takes a
    /// PE cycle, so a call with a tenure in flight changes nothing. On a pad
    /// pair without the drive the call changes nothing either.
    /// fast_plus_drive() reads what it left.
    static void fast_plus_drive(bool on) {
        if constexpr (StI2cOwnFmPlus<typename S::Regs>) {
            const bool up = on && fast_plus_drive_offered;
            if (!idle() || up == S::fast_plus()) {
                return;
            }
            const bool enabled = S::enabled();
            (void)S::disable();
            (void)S::fast_plus(up);
            if (enabled) {
                S::enable();
            }
        } else if constexpr (fast_plus_drive_offered) {
            C::template fast_plus<n, pins.scl, pins.sda>(on);
        } else {
            (void)on;
        }
    }
    static bool fast_plus_drive() {
        if constexpr (StI2cOwnFmPlus<typename S::Regs>) {
            return S::fast_plus();
        } else if constexpr (fast_plus_drive_offered) {
            return C::template fast_plus<n, pins.scl, pins.sda>();
        } else {
            return false;
        }
    }
    /// Whether both lines sit on pads with the 20 mA drive.
    static constexpr bool fast_plus_drive_offered = C::pad_fast_plus(n, pins.scl) && C::pad_fast_plus(n, pins.sda);

    /// Between tenures. The arbiter serializes; this is for suites.
    static bool idle() { return st_.phase == Phase::idle; }
    /// The spurious BERRs swept since init(): a counter.
    static uint16_t spurious_bus_errors() { return st_.berr; }
    /// Reads whose receive channel was still running at the STOPF entry
    /// since init() (settle_late_read()): a counter.
    static uint16_t late_reads() { return st_.late; }
    /// How many times start() has cleared a BUSY standing over an idle wire
    /// (judge_wire()): a counter.
    static uint16_t unwedges() { return unwedged_; }

    /// Hand the SMBA pad to the peripheral, for a program that has put the
    /// resource in SMBus alert mode; the host's tenures never use it.
    static void claim_smba_pad(bool on) {
        if constexpr (pins.has_alert()) {
            if (on) {
                SmbaPin::function(pins.smba.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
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
    /// free (i2c_line_held), both before anything is written; and a START
    /// still standing (i2c_bus_error), which only a program's own use of the
    /// resource leaves. The Request's buffers stay loans until the reply; the
    /// other fields are copied, so the Request may go once this returns.
    static bool start(const Request& r) {
        st_.tx = r.tx;
        st_.rx = r.rx;
        st_.addr = r.addr;
        st_.tx_len = r.tx_len;
        st_.rx_len = r.rx_len;
        // One compare refuses both `dma` with no engines and a value
        // outside the enumeration.
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) || static_cast<uint8_t>(r.engine) > engine_last) {
            return refuse(i2c_rejected);
        }
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held). BUSY rises on a START on the wire and falls on a
        // STOP or with PE (32.9.7). Standing here it is judged over a bound
        // (judge_wire()); BUSY clear, both pads must read high: a line low on a
        // bus the block reads free - a client holding SDA, a clock held across
        // a PE cycle, which clears BUSY - is one no START can move, and a START
        // into it is a tenure only the arbiter's timeout ends. A free bus costs
        // three loads, nothing written.
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = judge_wire();
            if (wire != i2c_ok) {
                return refuse(wire);
            }
        }
        apply(r.speed);
        st_.status = i2c_ok;
        S::clear(StI2cClear::all);
        const bool opens_read = (r.tx_len == 0u && r.rx_len != 0u);
        st_.phase = opens_read ? Phase::reading : Phase::writing;
        const bool two_phase = (r.tx_len != 0u && r.rx_len != 0u);
        const uint8_t nbytes = opens_read ? r.rx_len : r.tx_len;
        // STOPF every shape's edge, ERRIE stays, TC for the write-then-read
        // alone (every other shape ends on AUTOEND's STOP and never raises it).
        uint32_t en = StI2cInterrupt::stop | StI2cInterrupt::error;
        if (two_phase) {
            en |= StI2cInterrupt::transfer_complete;
        }
        st_.pos = 0;
        if (r.tx_len != 0u) {
            // A byte a failed tenure left in TXDR would refuse this one
            // (32.9.11) and go out in its place.
            S::flush_tx();
            S::data(r.tx.get() != nullptr ? r.tx.get()[0] : uint8_t{0xFF});
            st_.pos = 1;
        }
        if constexpr (has_dma) {
            en |= launch_dma(r.engine);
        }
        if (r.tx_len > 1u && !(has_dma && st_.tx_dma)) {
            en |= StI2cInterrupt::tx;
        }
        // The last byte of a pumped read is the STOPF entry's: a read of one
        // arms no RXIE.
        if (r.rx_len > 1u && !(has_dma && st_.rx_dma)) {
            en |= StI2cInterrupt::rx;
        }
        S::enables(en);
        if (!S::transfer_now(r.addr, opens_read, nbytes, !two_phase)) {
            S::enables(idle_enables);
            engines_back();
            return refuse(i2c_bus_error);   // START stood: the peripheral is not ours
        }
        return false;
    }

    /// The completion status, read by the glue for TransferDone.
    static uint8_t status() { return st_.status; }

    /// Both lines read high at their pads, whoever drives them. start() asks it
    /// before a START; a program may ask it from any context.
    static bool lines_high() { return SclPin::read() && SdaPin::read(); }

    /// The EVENT line's body, and the only one of a chip that gives the block
    /// one line. True when the tenure just completed.
    [[gnu::always_inline]] static bool isr() {
        const uint32_t p = S::one_line ? S::pending() : S::pending_events();
        if (p == 0u) {
            return false;
        }
        if constexpr (S::one_line) {
            if ((p & StI2cFlag::errors) != 0u) {
                return errors(p);   // an event beside them holds the line up and enters again
            }
        }
        if (st_.phase == Phase::idle) {
            return stray();
        }
        // THE DATA BEFORE THE END: a byte in RXDR is cleared by reading it
        // and by nothing else. RXNE is behind RXIE only for the bytes before
        // the last, whose reading lets SCL go on (32.4.7), so no STOPF stands
        // beside one.
        if ((p & StI2cFlag::rxne) != 0u) {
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
                S::interrupt(StI2cInterrupt::rx, false);   // the last waits for STOPF
            }
            return false;
        }
        // THE END BEFORE A BYTE NOBODY WANTS: after a NACK the controller
        // sends the STOP by itself, and a late entry can find the TXIS of the
        // byte before standing beside STOPF; a store there would only be
        // flushed again.
        if ((p & StI2cFlag::stop) != 0u) {
            return stopped();
        }
        if ((p & StI2cFlag::txis) != 0u) {
            const uint8_t pos = st_.pos;
            S::data(pos < st_.tx_len && st_.tx.get() != nullptr ? st_.tx.get()[pos] : uint8_t{0xFF});
            st_.pos = static_cast<uint8_t>(pos + 1u);
            return false;
        }
        if ((p & StI2cFlag::transfer_complete) != 0u) {
            // The write half is done and a read half follows: the repeated
            // START in one CR2 store (transfer_now()).
            st_.phase = Phase::reading;
            st_.pos = 0;
            (void)S::transfer_now(st_.addr, true, st_.rx_len, true);
            return false;
        }
        // THE LAST RESORT: on a level-driven line an unexpected flag is an
        // endless handler. Left in `p` is ADDR, NACKF or TCR behind an enable
        // this host never arms, so a program armed it: the enables go down.
        // NACKF keeps standing for the STOPF entry; ADDRCF is not written,
        // since it would clear the START of the tenure that runs (32.9.8).
        S::interrupt(StI2cInterrupt::addr | StI2cInterrupt::nack, false);
        if ((p & StI2cFlag::transfer_reload) != 0u) {
            S::interrupt(StI2cInterrupt::transfer_complete, false);
        }
        return false;
    }

    /// The ERROR line's body, on a chip that gives the block two. True when the
    /// tenure just completed. The two lines race without nesting
    /// (docs/design/kernel.md): whichever runs second finds the phase idle and
    /// ends nothing.
    [[gnu::always_inline]] static bool error_isr() {
        const uint32_t p = S::pending_errors();
        return p != 0u && errors(p);
    }

    /// The DMA channels' body - call from both channels' vectors. Compiles
    /// away on a host with no engines. The engines are armed for their errors
    /// alone, so all this ever finds is a transfer error, and then the tenure
    /// is ended ON THE WIRE (dma_fault()): it completes i2c_dma_fault at its
    /// STOPF entry, the bus released and the target told, never before. Always
    /// false: the completion is the event line's.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint8_t tx = TxEngine::service();
            const uint8_t rx = RxEngine::service();
            if (((tx & TxEngine::flag_error) | (rx & RxEngine::flag_error)) != 0u && st_.phase != Phase::idle) {
                dma_fault();
            }
        }
        return false;
    }

    /// The bus unstick: nine SCL pulses and a STOP by hand, open drain, the
    /// pads reclaimed for the duration. recover() fixes the peripheral, this
    /// the wire. Main context, no tenure in flight; it spins (5 us a half
    /// bit) with the block's interrupts disabled at the block. Returns the
    /// pulses a stuck client took to release SDA (0: never stuck, and then
    /// nothing is pulsed), i2c_unstick_clock_held when SCL read low before a
    /// pulse or at a release (nothing driven), i2c_unstick_short when SDA is
    /// still low after nine and a STOP, or i2c_unstick_untimed when a half bit
    /// could not be timed (util/i2c_bus.hpp): judged before the pads move, and
    /// again at every half bit, a refusal there stopping the pulses with both
    /// pads released.
    static uint8_t unstick() {
        if (!wait_(half_bit_us, false)) {
            return i2c_unstick_untimed;   // judged before anything moves
        }
        S::enables(0u);
        SclPin::output(true, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        SdaPin::output(true, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        const uint8_t answer = unstick_wire();
        claim_pads();
        S::clear(StI2cClear::all);
        S::enables(idle_enables);
        return answer;
    }

    /// Back to where start() is legal - the verb a timed I2cBus calls on a
    /// tenure that never answered. Main context; the tenure is dropped without
    /// a TransferDone and its channels stopped. It is 32.4.6's PE cycle and
    /// nothing more, the chapter's own way out (32.4.9): the lines released,
    /// the flags cleared, the configuration kept. A DMA request the tenure
    /// leaves unanswered is the next start()'s (engines_back()). False when PE
    /// would not read back clear.
    static bool recover() {
        st_.phase = Phase::idle;
        S::enables(0u);
        engines_back();
        const bool ok = S::cycle();
        S::clear(StI2cClear::all);
        S::enables(idle_enables);
        return ok;
    }

    /// Everything given back: the lines, the engines, the block (disabled,
    /// gated) and the pads to analog. Main context, no tenure in flight.
    static void release() {
        st_.phase = Phase::idle;
        EventLine::give(st_.event_line);
        if constexpr (!S::one_line) {
            ErrorLine::give(st_.error_line);
        }
        if constexpr (has_dma) {
            TxEngine::stop();
            RxEngine::stop();
            st_.tx_dma = false;
            st_.rx_dma = false;
        }
        if (S::bus_clock()) {
            if (fast_plus_drive()) {
                fast_plus_drive(false);
            }
            S::release();
        }
        SclPin::release();
        SdaPin::release();
        if constexpr (pins.has_alert()) {
            SmbaPin::release();
        }
    }

private:
    enum class Phase : uint8_t { idle, writing, reading };
    using PinPull = typename C::PinPull;

    /// The block is this host's: brought up (a core rate recorded), its bus
    /// clock open and no target configured in it.
    static bool holds_block() { return st_.core_hz != 0u && S::bus_clock() && !S::holds_target(); }

    static PinPull pull() { return st_.setup.internal_pull_up ? PinPull::up : PinPull::none; }
    static void claim_pads() {
        SclPin::function(pins.scl.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        SdaPin::function(pins.sda.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
    }

    /// The three speeds' TIMINGR values at a kernel clock of `hz`.
    static void solve(uint32_t hz) {
        st_.ker_hz = hz;
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto s = static_cast<StI2cSpeed>(i);
            const auto t = st_i2c_timing_for(C::analog_filter, hz, s, st_.setup.filters,
                                             st_.setup.bus ? *st_.setup.bus : st_i2c_bus_timing(s));
            st_.valid[i] = t.has_value();
            st_.table[i] = t.value_or(StI2cTiming{});
        }
    }

    static bool refuse(uint8_t status) {
        st_.status = status;
        st_.phase = Phase::idle;
        return true;
    }

    // ---- the wire before a START ----------------------------------------------------

    /// The watch judge_wire() keeps over a standing BUSY: twenty half bits of
    /// standard mode (docs/design/i2c-bus.md, "A wire that is not free").
    static constexpr uint32_t watch_us = 100;
    /// The least a poll of that watch can take: a turn of a polling loop, and
    /// two more loads for the two pads.
    static constexpr uint32_t watch_poll_min_cycles = C::poll_turn_cycles + 2u;
    /// The watch as a count of polls: at least watch_us whatever a poll costs
    /// above its minimum, counted at the faster of the core rate last
    /// committed and the rate a crystal's failure drops the core to
    /// (util/delay_rate.hpp's delay_fall_per_us(); 0 for a static clock).
    /// Between a fall and the forced commit the recorded rate is the
    /// crystal's, and neither rate can run the count out early. The product
    /// stays under 32 bits for any rate.
    static uint32_t watch_polls() {
        const uint32_t cpu = st_.core_rate.cycles_per_us > st_.fall_per_us ? st_.core_rate.cycles_per_us : st_.fall_per_us;
        return watch_us * cpu / watch_poll_min_cycles + 1u;
    }

    /**
     * BUSY standing, or a pad read low, at start(): judged over a bound with
     * both lines watched. With BUSY clear the pads alone answer. With BUSY
     * standing, 100 us are watched: BUSY falling in them - this host's own
     * STOP landing after a tenure a transfer error ended before STOPF, or a
     * foreign tenure's STOP - lets the START go, the pads read again; the
     * lines moving, or one held low, answer i2c_bus_busy (another controller's
     * clock, or a held SDA the block took for a START); the lines standing
     * still and high for all of it are a BUSY no tenure explains - a glitch
     * read as a START, a line that went low and back with no STOP - which only
     * PE clears (32.9.7): the PE cycle is taken here, in place, and the START
     * goes. Left standing, that BUSY would answer every request i2c_bus_busy,
     * since a synchronous answer arms no timeout and no recover() would come.
     * A still, high SCL for 100 us is no tenure's: SMBus calls a bus free after
     * 50 us of it (tHIGH:MAX). Cold; it writes nothing but that PE cycle.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t judge_wire() {
        const auto bits = [] { return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u); };
        const uint32_t first = bits();
        bool moved = false;
        // Counted in polls, no timer read: a tickless platform's may be off.
        for (uint32_t polls = watch_polls(); polls != 0u; --polls) {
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
        S::clear(StI2cClear::all);
        unwedged_ = static_cast<uint16_t>(unwedged_ + 1u);
        return i2c_ok;
    }

    /// unstick()'s walk of the wire, the pads already open-drain outputs with
    /// both released, its answer returned with both released again.
    static uint8_t unstick_wire() {
        // THE CLOCK FIRST: both pads released, half a bit for the pull-up, then
        // SCL read - low, it is held by something no pulse of ours moves, and
        // nothing is driven.
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SclPin::read()) {
            return i2c_unstick_clock_held;
        }
        if (SdaPin::read()) {
            return 0u;   // nothing stuck: no pulse
        }
        uint8_t released_at = 0;
        for (uint8_t pulses = 1; pulses <= 9u && released_at == 0u; ++pulses) {
            SclPin::clear();
            const bool low = half_bit();
            SclPin::set();
            if (!low || !half_bit()) {
                return i2c_unstick_untimed;
            }
            if (!SclPin::read()) {   // held at a release: not ours to clock
                return i2c_unstick_clock_held;
            }
            if (SdaPin::read()) {
                released_at = pulses;
            }
        }
        // The STOP, with SCL high throughout: SDA pulled low, then let go. No
        // clock is given for it. The pulses end at the first high SDA, which may
        // be a one inside the byte the target was left in, and one more fall of
        // SCL would have it drive its next bit: a zero there holds SDA low where
        // the STOP should rise. To the target this is a START and a STOP out of
        // place, at which it lets both lines go.
        SdaPin::clear();
        const bool data_low = half_bit();
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        SdaPin::set();
        if (!data_low) {
            return i2c_unstick_untimed;
        }
        if (held) {
            return i2c_unstick_clock_held;
        }
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        return SdaPin::read() ? released_at : i2c_unstick_short;
    }

    /// Half a standard-mode bit, unstick()'s unit, through the wait init()
    /// bound to the program's clock.
    static constexpr uint32_t half_bit_us = 5;
    static bool half_bit() { return wait_(half_bit_us, true); }

    // ---- the ends of a tenure ---------------------------------------------------------

    /// The errors among `p`. A bus error does not end a tenure (the file
    /// header: cleared, counted). Lost arbitration ends it, the hardware having
    /// released the bus. OVR, PECERR, TIMEOUT and ALERT cannot arise in a
    /// controller tenure that armed no time-out and no PEC: swept.
    static bool errors(uint32_t p) {
        S::clear(p & StI2cFlag::errors);   // each clear bit sits where its flag does
        if ((p & StI2cFlag::bus_error) != 0u) {
            st_.berr = static_cast<uint16_t>(st_.berr + 1u);
        }
        return (p & StI2cFlag::arb_lost) != 0u && st_.phase != Phase::idle && finish(i2c_arb_lost);
    }
    static_assert(StI2cFlag::errors == StI2cClear::errors);

    /// A flag behind an enable no tenure armed: a program's own use of the
    /// resource, or a vector of a tenure already dropped. TC, TCR, TXIS and
    /// RXNE have no clear bit (32.9.8): RXNE is cleared by reading RXDR, and
    /// what no access may clear with no tenure in flight is disarmed.
    [[gnu::noinline, gnu::cold]] static bool stray() {
        S::clear(StI2cClear::all);
        if (S::flag(StI2cFlag::rxne)) {
            (void)S::data();
        }
        S::enables(idle_enables);
        return false;
    }

    /**
     * A channel's transfer error mid-tenure, from dma_isr(). The controller is
     * left where the error found it: a write stretching SCL on an empty TXDR, a
     * read receiving on with no channel to empty RXDR - a byte standing in RXDR,
     * the next in the shifter, and SCL stretched once it is whole (32.4.7).
     *
     * A WRITE ends with STOP alone: with TXDR empty the controller sends the
     * STOP after the byte in flight.
     *
     * A READ IS ENDED BY ITS BYTE COUNTER. STOP alone does not end it while
     * NBYTES still counts (measured, docs/st/i2c_v2.md). So the count is
     * moved to the next byte (end_after_next_byte()), and a byte standing in
     * RXDR is read away, which lets the byte in the shifter complete as the
     * last: NACKed and followed by the STOP (32.9.2). RXIE stays up for the
     * rest of the tenure, so every byte that lands after this is read away by
     * the event line (the buffer let go and the length zeroed, so nothing is
     * stored and the enable is never dropped) and none can stretch SCL behind
     * an unread RXDR: the exit does not depend on how late the vector came.
     *
     * A WRITE HALF WITH A READ BEHIND IT has no AUTOEND, and its STOP is this
     * one too.
     *
     * Either way the status is set and the phase kept: the tenure completes at
     * its STOPF entry, the wire free and the target having seen its STOP. A
     * STOPF that never comes (a target holding the wire) is the per-bus
     * timeout's, as for any tenure.
     */
    [[gnu::noinline, gnu::cold]] static void dma_fault() {
        st_.status = st_i2c_dma_fault;
        const bool reading = st_.phase == Phase::reading;
        S::enables(StI2cInterrupt::stop | StI2cInterrupt::error | (reading ? StI2cInterrupt::rx : 0u));
        engines_back();
        st_.tx = {};
        st_.rx = {};
        st_.rx_len = 0;
        if (reading) {
            S::end_after_next_byte();
            if (S::flag(StI2cFlag::rxne)) {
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
        if (has_dma && st_.rx_dma) {
            if constexpr (has_dma) {
                // A receive channel that failed on the read's last beat: the
                // controller had already NACKed that byte and sent the STOP, so
                // this entry can run before the channel's vector and the error is
                // read here, or the read would end i2c_ok with its last byte
                // missing. (A transmit channel cannot race so: its failed read
                // leaves TXDR empty and SCL stretched, and no STOPF comes first.)
                if ((RxEngine::service() & RxEngine::flag_error) != 0u ||
                    ((f & StI2cFlag::nack) == 0u && !C::template engine_done<RxEngine>() && !settle_late_read())) {
                    st_.status = st_i2c_dma_fault;
                }
            }
        } else if ((f & StI2cFlag::rxne) != 0u) {
            const uint8_t v = S::data();
            if (st_.phase == Phase::reading && st_.rx.get() != nullptr && st_.pos < st_.rx_len) {
                st_.rx.get()[st_.pos] = v;
            }
        }
        // A NACK names the tenure's end unless a channel's fault ended it.
        if ((f & StI2cFlag::nack) != 0u && st_.status != st_i2c_dma_fault) {
            st_.status = nacked_address(f) ? i2c_nack_addr : i2c_nack_data;
        }
        return finish(st_.status);
    }

    /**
     * A receive channel still running at STOPF: channels above it hold its
     * beats, and nothing stretches SCL for the last byte. True when every
     * byte reached the buffer; the channel stopped either way.
     *
     * RXDMAEN down first (no request after this), then the bytes the channel
     * has still to read from RXDR. RXNE up: the last byte still stands, and
     * goes where that count says, read by hand. RXNE down with bytes unread: a
     * beat under way, waited for, or a byte gone where this host did not send
     * it - i2c_dma_fault, never i2c_ok. Then the bytes the channel did read are
     * let reach memory before the stop. Every wait is bounded by
     * late_beat_turns.
     */
    [[gnu::noinline, gnu::cold]] static bool settle_late_read() {
        st_.late = static_cast<uint16_t>(st_.late + 1u);
        S::dma_receive(false);
        uint16_t unread = C::template engine_unread<RxEngine>();
        uint16_t want = st_.rx_len;   // the bytes the channel itself must land
        if (S::flag(StI2cFlag::rxne)) {
            const uint8_t v = S::data();
            if (unread == 1u) {
                st_.rx.get()[st_.rx_len - 1u] = v;
                unread = 0;
                want = static_cast<uint16_t>(want - 1u);
            }
        } else {
            for (uint32_t turns = late_beat_turns; turns != 0u && unread != 0u; --turns) {
                unread = C::template engine_unread<RxEngine>();
            }
        }
        const bool landed = unread == 0u && C::template engine_drained<RxEngine>(want, late_beat_turns);
        RxEngine::stop();
        return landed;
    }

    /// Was the NACK the address's? A read half's always (a controller
    /// receiver is never refused a data byte), a probe's always. A write
    /// half's when none of its data went to the shifter, which takes two
    /// facts, since the first byte waiting in TXDR behind a refused address
    /// looks like the next byte waiting there behind a refused first one:
    /// TXE clear (a byte stands in TXDR, 32.9.7), and no TXIS served - the
    /// pump's position still one, or the transmit channel's count still where
    /// launch_dma() put it.
    static bool nacked_address(uint32_t f) {
        if (st_.phase == Phase::reading || st_.tx_len == 0u) {
            return true;
        }
        if ((f & StI2cFlag::txe) != 0u) {
            return false;
        }
        if constexpr (has_dma) {
            if (st_.tx_dma) {
                return C::template engine_unsent<TxEngine>() == st_.tx_len - 1u;
            }
        }
        return st_.pos <= 1u;
    }

    /// The one exit of every tenure: the status set, the phase idled, the
    /// enables back in one store, the channels completed or stopped, every
    /// flag swept, an unwanted byte read away and one left in TXDR flushed.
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
                if (st == st_i2c_dma_fault) {
                    // A channel that failed on the last byte asks for its STOP
                    // (dma_fault()) when the wire may already have had one: the
                    // bit would stand into the next tenure, and only a STOP or
                    // PE clears it (32.9.2).
                    (void)S::cycle();
                }
            }
        }
        S::clear(StI2cClear::all);
        const uint32_t f = S::flags();
        if ((f & StI2cFlag::rxne) != 0u) {
            (void)S::data();
        }
        if ((f & StI2cFlag::txe) == 0u) {
            S::flush_tx();
        }
        return true;
    }

    /// The tenure's channels put away: a block cut short, or one a transfer
    /// error disabled, is stopped with its binding kept, and nothing is
    /// counted - a NACK's untransmitted tail is the wire's answer. TXIS or
    /// RXNE still up is a request no channel answered, which the block will not
    /// forget (the file header): the next start() finds no speed applied, and
    /// change_speed() restarts the block once the wire is judged free.
    static void engines_back() {
        if constexpr (has_dma) {
            const uint32_t f = S::flags();
            if ((st_.tx_dma && (f & StI2cFlag::txis) != 0u) || (st_.rx_dma && (f & StI2cFlag::rxne) != 0u)) {
                st_.unanswered = true;
                st_.applied = none_applied;
            }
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

    /// The halves the engines carry this tenure, started, and the DMA
    /// enables start() writes with the rest: under `dma` a read half with a
    /// buffer, and a write half with a buffer past its first byte. The receive
    /// start's answer is not read: the channel is this host's alone and its
    /// last block ended with its last tenure (finish(), recover()).
    [[gnu::always_inline]] static uint32_t launch_dma(I2cEngine e) {
        uint32_t en = 0;
        st_.tx_dma = false;
        st_.rx_dma = false;
        if (e != I2cEngine::dma) {
            return en;
        }
        if (st_.rx_len != 0u && st_.rx.get() != nullptr) {
            (void)RxEngine::start(std::span<uint8_t>(st_.rx.get(), st_.rx_len));
            st_.rx_dma = true;
            en |= StI2cDmaEnable::rx;
        }
        if (st_.tx_len > 1u && st_.tx.get() != nullptr) {
            C::template engine_start<TxEngine>(std::span<const uint8_t>(st_.tx.get() + 1, st_.tx_len - 1u));
            st_.tx_dma = true;
            en |= StI2cDmaEnable::tx;
        }
        return en;
    }

    /// TIMINGR is PE-gated, so a change of speed is a PE cycle - cached, so a
    /// run of requests at one speed costs a compare, inline in start(). The
    /// same compare finds the block to restart after a channel's failure.
    [[gnu::always_inline]] static void apply(StI2cSpeed s) {
        if (s != st_.applied) {
            change_speed(s);
        }
    }
    [[gnu::noinline]] static void change_speed(StI2cSpeed s) {
        st_.applied = s;
        if constexpr (has_dma) {
            if (st_.unanswered) {
                st_.unanswered = false;
                S::restart();
            }
        }
        (void)S::disable();
        (void)S::timing(timing_of(s));
        S::enable();
    }

    static constexpr uint32_t idle_enables = StI2cInterrupt::error;
    static constexpr uint8_t engine_last = static_cast<uint8_t>(has_dma ? I2cEngine::dma : I2cEngine::interrupt);
    /// No speed's: the next request applies its own.
    static constexpr StI2cSpeed none_applied = static_cast<StI2cSpeed>(0xFFu);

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
        bool unanswered;   ///< a DMA request stands in the block, no channel behind it
        // Written by the vectors, read by the thread (status(), idle()):
        // volatile, or a caller that polls may be handed a cached value.
        volatile Phase phase;
        volatile uint8_t status;
        volatile uint16_t berr;
        volatile uint16_t late;
        StI2cSpeed applied;
        bool event_line;   ///< StLine's marks: this host holds the line
        bool error_line;
        bool valid[3];
        StI2cTiming table[3];
        Setup setup;
        uint32_t core_hz;
        uint32_t ker_hz;
        DelayRate core_rate;
        uint32_t fall_per_us;
    };
    static inline State st_{};
    /// unstick()'s half-bit wait, bound by init() to its clock; every wait
    /// refused until then.
    static inline DelayBound wait_ = &delay_unbound;
    static inline uint16_t unwedged_ = 0;
    static inline bool clock_lost_ = false;
};

// =============================================================================
// The client task
// =============================================================================

/// What a client's service() found: one event a call.
enum class StI2cClientEvent : uint8_t {
    none,            ///< nothing armed is up
    addressed,       ///< the address matched; the clock released, the direction in host_reads_last()
    byte_received,   ///< a byte waits for take()
    byte_wanted,     ///< the controller waits for give()
    nacked,          ///< the controller refused the last byte sent
    stop,            ///< the tenure ended
    error,           ///< one of the six errors, all of them cleared
};

/**
 * A family's I2cClient<n, pins>: the target role, the polled surface and the
 * ISR body, thin on purpose - a client is a protocol and the protocol is the
 * application's. What it adds over the raw resource is the address machinery
 * and two rules:
 *
 *  - AN ADDRESS MATCH HOLDS THE BUS. With NOSTRETCH clear (the default,
 *    and the one mode a wake from Stop accepts) SCL is low from the match
 *    until ADDR is cleared (32.4.8), and the address is not yet
 *    acknowledged (measured on an STM32H562: SCL is held after the eighth
 *    bit), so answer_address() gives the acknowledge and releases the wire.
 *  - WITH NOSTRETCH SET NOTHING WAITS (32.4.8): a transmitted byte must be
 *    in TXDR before the first SCL pulse of its own transfer, or OVR and
 *    0xFF on the wire (32.4.17: TXDR's content goes out when TXE is clear,
 *    0xFF when it is set); a received byte read before the ninth pulse of
 *    the next. While STOPF of the last tenure stands, OVR also rises on
 *    the next tenure's first transmitted byte, yet a byte loaded in TXDR
 *    goes out.
 */
template <I2cV2Chip C, uint8_t n, StI2cPinsOf<C> pins>
class I2cV2Client {
    using S = I2cV2<C, n>;

    static_assert(st_i2c_pins_valid<C>(n, pins),
                  "brio I2cClient: these pads are not this I2C's bus - SCL and SDA must both be named, and they and "
                  "an SMBA when named must be bonded pads that carry the signal, no two of them one pad");

    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;
    using PinPull = typename C::PinPull;
    using EventLine = StLine<typename C::Chip, S::event_irq>;
    using ErrorLine = StLine<typename C::Chip, S::error_irq>;

public:
    I2cV2Client() = delete;

    using Resource = S;
    using KernelClock = typename C::KernelClock;
    using Setup = StI2cSetup<C>;
    static constexpr StI2cPinsOf<C> pin_pads = pins;

    /**
     * Bring the instance up as a bus target. Main context, after the clock
     * task's; it waits for nothing but an oscillator the kernel clock needs
     * and nobody runs. False when the kernel clock is not offered or does not
     * run, the speed cannot be produced at it, or the configuration or the
     * addresses are refused. On success the pads are the peripheral's and the
     * instance's lines are enabled with nothing armed: the program arms what
     * its protocol needs.
     *
     * A target needs TIMINGR too: SDADEL and SCLDEL are the hold and setup
     * delays it applies, and they set the minimum stretch after every
     * falling edge (32.4.5's note). SCLL and SCLH are the controller's and
     * ignored here. So `speed` names the fastest bus the target expects to
     * sit on, the row the delays are solved against, not a rate.
     *
     * Under a DynamicClock the client must be one of the clock's Users (a
     * compile error otherwise): its delays follow the rate (prepare(),
     * commit() below).
     */
    template <typename Clock>
    static bool init(Clock clock, const StI2cAddressConfig& addr, StI2cSpeed speed, const Setup& setup,
                     bool no_stretch = false) {
        static_assert(clock_follows<Clock, I2cV2Client>(),
                      "this I2cClient is initialized with a DynamicClock that does not list it among its "
                      "Users: its TIMINGR delays would go stale on a clock change");
        const uint32_t kernel_hz = C::template kernel_begin<n>(clock, setup.kernel);
        if (kernel_hz == 0u) {
            return false;
        }
        S::bus_clock(true);
        S::reset();
        if (!S::kernel_clock(setup.kernel)) {
            return false;
        }
        ker_hz_ = kernel_hz;
        speed_ = speed;
        setup_ = setup;
        const auto t = timing_at(kernel_hz);
        if (!t) {
            return false;
        }
        StI2cConfig c{};
        c.timing = *t;
        c.filters = setup.filters;
        c.no_stretch = no_stretch;
        if (!S::configure(c) || !S::addresses(addr)) {
            return false;
        }
        const PinPull pull = setup.internal_pull_up ? PinPull::up : PinPull::none;
        SclPin::function(pins.scl.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        SdaPin::function(pins.sda.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        S::enable();
        EventLine::take(event_line_);
        if constexpr (!S::one_line) {
            ErrorLine::take(error_line_);
        }
        return true;
    }
    template <typename Clock>
    static bool init(Clock clock, const StI2cAddressConfig& addr, StI2cSpeed speed = StI2cSpeed::standard_100k,
                     KernelClock kernel = C::kernel_default, const StI2cFilters& f = {}, bool no_stretch = false) {
        return init(clock, addr, speed, Setup{.kernel = kernel, .filters = f}, no_stretch);
    }

    /// The kernel rate the delays are solved against: init()'s, then each
    /// commit()'s on a kernel clock that moves with the core.
    static uint32_t kernel_hz() { return ker_hz_; }

    // ---- the clock round -------------------------------------------------------------

    /// The ClockUser verbs (util/clock.hpp), for a client a DynamicClock
    /// lists. What the rate decides is TIMINGR's SDADEL and SCLDEL, solved
    /// against the kernel clock for the row init() was given. A client on a
    /// kernel clock that does not move with the core has nothing to follow:
    /// prepare() is ready and commit() cycles nothing.
    ///
    /// serves() is true for every rate: the row and the kernel are run-time
    /// choices of init(), so whether a rate can make them is prepare()'s
    /// question.
    static constexpr bool serves(uint32_t) { return true; }
    /// Whether the core may move to `hz` now: `cannot` when the row has no
    /// TIMINGR value there; `busy` while the bus is busy, while an event the
    /// program has not taken stands or, with NOSTRETCH set, while a byte waits
    /// in TXDR (the byte 32.4.8 has a target load before its tenure), because
    /// commit()'s PE cycle clears every one of them; `ready` otherwise, and
    /// always for a client not running or with nothing to follow. A `busy`
    /// lasts while the program leaves an event unread or the bus held: a round
    /// then fails at its deadline. Never waits, writes nothing; main context.
    static ClockReady prepare(uint32_t hz) {
        if (!follows_rate()) {
            return ClockReady::ready;
        }
        if (!timing_at(C::kernel_hz_at(S::kernel_clock(), hz))) {
            return ClockReady::cannot;
        }
        const uint32_t f = S::flags();
        const bool byte_waiting = S::no_stretch() && (f & StI2cFlag::txe) == 0u;
        return (f & unread_events) == 0u && !byte_waiting ? ClockReady::ready : ClockReady::busy;
    }
    /// The core has reached `hz`: TIMINGR solved for it, then 32.4.6's
    /// sequence around the write 32.9.5 allows only with PE clear, and CR2's
    /// NACK, which PE = 0 clears, put back as found: a client the program told
    /// to refuse the next byte still refuses it. The rest of CR1, the own
    /// addresses and TIMEOUTR survive the cycle (32.4.6); a byte waiting in
    /// TXDR does not. A client not running, or with nothing to follow, is left
    /// as it is; at a rate whose row has no value (a forced commit no prepare()
    /// asked about) TIMINGR is kept. While PE is down the client does not
    /// answer its address: a START that lands between prepare() and commit() is
    /// cut, the controller's to retry. Main context.
    static void commit(uint32_t hz) {
        if (!follows_rate()) {
            return;
        }
        ker_hz_ = C::kernel_hz_at(S::kernel_clock(), hz);
        const auto t = timing_at(ker_hz_);
        if (!t) {
            return;
        }
        const bool refusing = (S::cr2() & S::Cr2::nack) != 0u;
        if (S::disable()) {
            (void)S::timing(*t);
        }
        S::enable();
        S::nack_next(refusing);
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): commit() with no prepare() - an event the program had
    /// not read is lost to the PE cycle - and whether the row has a value at
    /// `hz`. Main context.
    static bool fail_over(uint32_t hz) {
        const bool follows = !follows_rate() || timing_at(C::kernel_hz_at(S::kernel_clock(), hz)).has_value();
        commit(hz);
        return follows;
    }

    /// The general call (GCEN), after init(): not PE-gated.
    static void general_call(bool on) { S::general_call(on); }
    /// Target byte control (SBC); refused with NOSTRETCH (32.4.8's caution).
    static bool byte_control(bool on) { return S::byte_control(on); }
    /// Version 3's two automatic clears (RM0481 53.9.1), not PE-gated. `addr`
    /// takes the address match's stretch away, at the price of the matched
    /// address and the direction no handler can read any more; the manual
    /// gives it to a target with one address (no second one, no general call:
    /// the program's duty, not checked) whose data move by DMA alone. `stop`
    /// keeps OVR from rising on a NOSTRETCH target's first byte while STOPF of
    /// the tenure before still stands, at the price of an end no handler sees.
    static void auto_clear(bool addr, bool stop)
        requires S::has_auto_clear
    {
        S::auto_clear(addr, stop);
    }

    // ---- the protocol surface ------------------------------------------------------

    static bool addressed() { return S::flag(StI2cFlag::addr); }
    /// The matched tenure's direction, valid at ADDR: true when the
    /// controller reads, so this target transmits.
    static bool host_reads() { return S::host_reads(); }
    static uint8_t matched_address() { return S::matched_address(); }
    /// Answer the match: the acknowledge goes out and the clock is released.
    /// ADDR rises at the address's last bit, before its acknowledge, which the
    /// block gives once ADDR is cleared; but nothing here turns it into a NACK
    /// (CR2.NACK refuses the first data byte), so refusing a tenure is a
    /// data-phase act.
    static void answer_address() { S::clear(StI2cClear::addr); }

    static bool data_ready() { return S::flag(StI2cFlag::rxne); }
    static uint8_t take() { return S::data(); }
    static bool data_wanted() { return S::flag(StI2cFlag::txis); }
    static void give(uint8_t v) { S::data(v); }
    /// Throw away a byte loaded for a tenure that is over (32.4.8: TXE set).
    static void flush() { S::flush_tx(); }
    /// Under byte control: acknowledge or refuse the byte just taken, then
    /// release the stretch by re-arming NBYTES (32.4.8).
    static bool answer_byte(bool ack) {
        S::nack_next(!ack);
        return S::reload(1, true, false);
    }
    static bool stop_seen() { return S::flag(StI2cFlag::stop); }
    static void clear_stop() { S::clear(StI2cClear::stop); }
    /// The controller refused a byte this target sent: the tenure is over
    /// and the lines released (32.4.8).
    static bool host_nacked() { return S::flag(StI2cFlag::nack); }
    static void clear_nack() { S::clear(StI2cClear::nack); }
    /// NOSTRETCH's failure (the class comment). ES0298 2.12.7: on an STM32F446
    /// an underrun can send 0xFF with no flag at all.
    static bool overrun() { return S::flag(StI2cFlag::overrun); }
    static void clear_overrun() { S::clear(StI2cClear::overrun); }
    static uint32_t flags() { return S::flags(); }
    static void clear(uint32_t icr_mask) { S::clear(icr_mask); }

    /**
     * ES0565 2.14.3's workaround, for a program that arms the SMBus time-outs
     * on a target: after a TIMEOUT, once the frame is expected to have ended, a
     * STOPF still clear means SDA may be held, and a PE cycle frees it. True
     * when it cycled.
     */
    static bool smbus_timeout_release() {
        if (stop_seen()) {
            return false;
        }
        (void)S::cycle();
        return true;
    }

    // ---- the wake from Stop ---------------------------------------------------------

    /// Arm the address-match wake (32.4.16): ADDRIE up, WUPEN and the EXTI
    /// line, which the resource refuses when one of the chapter's conditions
    /// is missing. The program owes the rest: a Stop mode the I2C wakes from
    /// (docs/st/i2c_v2.md), and no tenure in flight when it is entered - only
    /// an address match wakes the device.
    static bool wake_from_stop(bool on) {
        if (!S::wake_from_stop(on)) {
            return false;
        }
        if (on) {
            S::interrupt(StI2cInterrupt::addr, true);
        }
        return true;
    }
    static bool wake_from_stop() { return S::wake_from_stop(); }

    // ---- the ISR bodies ---------------------------------------------------------------

    /// The event line's pending status (I2cFlag bits), 0 when nothing armed
    /// is up; with the errors in it on a chip that gives the block one line.
    /// Unlike the host's isr(), a word of flags, not "the tenure ended": the
    /// protocol is the glue's to run.
    [[gnu::always_inline]] static uint32_t isr() { return S::one_line ? S::pending() : S::pending_events(); }
    /// The error line's pending status.
    [[gnu::always_inline]] static uint32_t error_isr() { return S::pending_errors(); }
    static void interrupt(uint32_t mask, bool on) { S::interrupt(mask, on); }

    /// The same body as one event a call, the flag consumed where the
    /// chapter's sequence consumes it: ADDR, NACKF, STOPF and the errors here,
    /// RXNE by take() and TXIS by give(), which the program owes. A program
    /// late enough to find the end of one tenure beside the match of the next is
    /// told the end first.
    [[gnu::always_inline]] static StI2cClientEvent service() {
        const uint32_t p = isr();
        if ((p & StI2cFlag::rxne) != 0u) {
            return StI2cClientEvent::byte_received;
        }
        if ((p & StI2cFlag::nack) != 0u) {
            clear_nack();
            return StI2cClientEvent::nacked;
        }
        if ((p & StI2cFlag::stop) != 0u) {
            clear_stop();
            return StI2cClientEvent::stop;
        }
        if ((p & StI2cFlag::addr) != 0u) {
            host_reads_ = S::host_reads();
            answer_address();
            return StI2cClientEvent::addressed;
        }
        if ((p & StI2cFlag::txis) != 0u) {
            return StI2cClientEvent::byte_wanted;
        }
        if constexpr (S::one_line) {
            return failed(p);
        } else {
            return StI2cClientEvent::none;
        }
    }
    /// The error line's body, one event too. A client's BERR is reported,
    /// unlike a controller's: a misplaced START or STOP inside a tenure it was
    /// part of.
    [[gnu::always_inline]] static StI2cClientEvent error_service() { return failed(error_isr()); }
    /// The direction of the tenure the last `addressed` opened.
    static bool host_reads_last() { return host_reads_; }

    /// Everything given back: the lines, the block (disabled, gated) and
    /// the pads to analog. Main context.
    static void release() {
        EventLine::give(event_line_);
        if constexpr (!S::one_line) {
            ErrorLine::give(error_line_);
        }
        if (S::bus_clock()) {
            S::release();
        }
        SclPin::release();
        SdaPin::release();
    }

private:
    [[gnu::always_inline]] static StI2cClientEvent failed(uint32_t p) {
        if ((p & StI2cFlag::errors) == 0u) {
            return StI2cClientEvent::none;
        }
        S::clear(StI2cClear::errors);
        return StI2cClientEvent::error;
    }

    /// Whether this client's delays move with the rate: brought up, the block
    /// gated, enabled and holding a target configuration, on a kernel clock
    /// that moves with the core.
    static bool follows_rate() {
        return ker_hz_ != 0u && S::bus_clock() && S::enabled() && S::holds_target() && C::kernel_moves(S::kernel_clock());
    }
    /// The solver at kernel rate `hz`, for the row, the filters and the bus
    /// init() kept.
    static std::optional<StI2cTiming> timing_at(uint32_t hz) {
        return st_i2c_timing_for(C::analog_filter, hz, speed_, setup_.filters,
                                 setup_.bus ? *setup_.bus : st_i2c_bus_timing(speed_));
    }

    /// Every flag commit()'s PE cycle would clear while it still asks for
    /// the program (32.4.6's list), BUSY with them.
    static constexpr uint32_t unread_events = StI2cFlag::txis | StI2cFlag::rxne | StI2cFlag::addr | StI2cFlag::nack |
                                              StI2cFlag::stop | StI2cFlag::transfer_complete |
                                              StI2cFlag::transfer_reload | StI2cFlag::errors | StI2cFlag::busy;

    static inline uint32_t ker_hz_ = 0;
    static inline StI2cSpeed speed_ = StI2cSpeed::standard_100k;
    static inline Setup setup_{};
    static inline volatile bool host_reads_ = false;
    static inline bool event_line_ = false;
    static inline bool error_line_ = false;
};

// =============================================================================
// Compile-time pins of the chapter's arithmetic
// =============================================================================

namespace st_i2c_checks {

/// An analog filter of 50 to 260 ns, a chip's of the version.
inline constexpr StI2cAnalogFilter af{50, 260};

// Tables 172 and 173, cell by cell, each at its own kernel clock with its
// own footnoted tSYNC budget: every example word prices out at its column's
// frequency. Table 172 (8 MHz): Sm 10 kHz and 100 kHz, Fm 400 kHz, and its
// fourth column, 500 kHz with a 655 ns budget.
static_assert(st_i2c_scl_hz(8'000'000UL, StI2cTiming{0x1, 0xC7, 0xC3, 2, 4}, 1000u) == 10'000);
static_assert(st_i2c_scl_hz(8'000'000UL, StI2cTiming{0x1, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(st_i2c_scl_hz(8'000'000UL, StI2cTiming{0x0, 0x9, 0x3, 1, 3}, 750u) == 400'000);
static_assert(st_i2c_scl_hz(8'000'000UL, StI2cTiming{0x0, 0x6, 0x3, 0, 1}, 655u) == 500'000);
// Table 173 (16 MHz): the same three, and Fm+ 1000 kHz with 500 ns.
static_assert(st_i2c_scl_hz(16'000'000UL, StI2cTiming{0x3, 0xC7, 0xC3, 2, 4}, 1000u) == 10'000);
static_assert(st_i2c_scl_hz(16'000'000UL, StI2cTiming{0x3, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(st_i2c_scl_hz(16'000'000UL, StI2cTiming{0x1, 0x9, 0x3, 2, 3}, 750u) == 400'000);
static_assert(st_i2c_scl_hz(16'000'000UL, StI2cTiming{0x0, 0x4, 0x2, 0, 2}, 500u) == 1'000'000);
// Table 174 (48 MHz), whose Fm+ column has a 250 ns budget.
static_assert(st_i2c_scl_hz(48'000'000UL, StI2cTiming{0xB, 0xC7, 0xC3, 2, 4}, 1000u) == 10'000);
static_assert(st_i2c_scl_hz(48'000'000UL, StI2cTiming{0xB, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(st_i2c_scl_hz(48'000'000UL, StI2cTiming{0x5, 0x9, 0x3, 3, 3}, 750u) == 400'000);
static_assert(st_i2c_scl_hz(48'000'000UL, StI2cTiming{0x5, 0x3, 0x1, 0, 1}, 250u) == 1'000'000);
// The register word and its inverse, on table 173's Sm 100 kHz column, and the
// field times of it; SDADEL has no +1.
static_assert(st_i2c_timingr(StI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 0x30420F13u);
static_assert(st_i2c_timingr(st_i2c_timing_of(0x30420F13u)) == 0x30420F13u);
static_assert(st_i2c_scll_ns(16'000'000UL, StI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 5000);
static_assert(st_i2c_sclh_ns(16'000'000UL, StI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 4000);
static_assert(st_i2c_scldel_ns(16'000'000UL, StI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 1250);
static_assert(st_i2c_sdadel_ns(16'000'000UL, StI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 500);
// And the chooser, handed a column's bus and budget, reproduces the times
// of both Sm columns (8 and 16 MHz) and tSCLL and tSCLH of table 173's Fm
// column; its tSCLDEL there is the inequality's 437.5 ns, not the table's
// 500. Table 172's Fm and 500 kHz columns and table 173's Fm+ fall under
// the errata's floor and are refused.
static_assert(st_i2c_scll_ns(8'000'000UL, *st_i2c_timing_for(af, 8'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                       StI2cBusTiming{1000, 300, 250, 1000})) == 5000);
static_assert(st_i2c_sclh_ns(8'000'000UL, *st_i2c_timing_for(af, 8'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                       StI2cBusTiming{1000, 300, 250, 1000})) == 4000);
static_assert(st_i2c_scldel_ns(8'000'000UL, *st_i2c_timing_for(af, 8'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                         StI2cBusTiming{1000, 300, 250, 1000})) == 1250);
static_assert(st_i2c_scll_ns(16'000'000UL, *st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                        StI2cBusTiming{1000, 300, 250, 1000})) == 5000);
static_assert(st_i2c_sclh_ns(16'000'000UL, *st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                        StI2cBusTiming{1000, 300, 250, 1000})) == 4000);
static_assert(st_i2c_scldel_ns(16'000'000UL, *st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                                          StI2cBusTiming{1000, 300, 250, 1000})) == 1250);
static_assert(!st_i2c_timing_for(af, 8'000'000UL, StI2cSpeed::fast_400k).has_value());
static_assert(!st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::fast_plus_1m).has_value());
static_assert(st_i2c_scll_ns(16'000'000UL, *st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::fast_400k, StI2cFilters{},
                                                        StI2cBusTiming{300, 300, 100, 750})) == 1250);
static_assert(st_i2c_sclh_ns(16'000'000UL, *st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::fast_400k, StI2cFilters{},
                                                        StI2cBusTiming{300, 300, 100, 750})) == 500);

// The chooser at 32 MHz and at 250 MHz, with the standard's numbers and no measured tSYNC: each
// lands at the speed asked and never above it, the speed a ceiling.
static_assert(st_i2c_scl_hz(af, 32'000'000UL, *st_i2c_timing_for(af, 32'000'000UL, StI2cSpeed::standard_100k), StI2cFilters{},
                         st_i2c_bus_timing(StI2cSpeed::standard_100k)) <= 100'000);
static_assert(st_i2c_scl_hz(af, 32'000'000UL, *st_i2c_timing_for(af, 32'000'000UL, StI2cSpeed::fast_400k), StI2cFilters{},
                         st_i2c_bus_timing(StI2cSpeed::fast_400k)) <= 400'000);
static_assert(st_i2c_scl_hz(af, 32'000'000UL, *st_i2c_timing_for(af, 32'000'000UL, StI2cSpeed::fast_plus_1m), StI2cFilters{},
                         st_i2c_bus_timing(StI2cSpeed::fast_plus_1m)) <= 1'000'000);
// At 250 MHz Sm against the standard's worst edges does not fit: the setup
// condition wants tr(max) + tSU;DAT(min) = 1250 ns of tSCLDEL, and the
// longest the field holds is 16 x 16 kernel periods, 1024 ns - so init()
// refuses a kernel clock above 256 / 1250 ns = 204.8 MHz with the standard's
// bus. A bus that states its rise time (300 ns here) gets Sm there.
static_assert(!st_i2c_timing_for(af, 250'000'000UL, StI2cSpeed::standard_100k).has_value());
static_assert(!st_i2c_timing_for(af, 205'000'000UL, StI2cSpeed::standard_100k).has_value());
static_assert(st_i2c_timing_for(af, 204'000'000UL, StI2cSpeed::standard_100k).has_value());
static_assert(st_i2c_scl_hz(af, 250'000'000UL,
                         *st_i2c_timing_for(af, 250'000'000UL, StI2cSpeed::standard_100k, StI2cFilters{},
                                         StI2cBusTiming{300, 300, 250, 0}),
                         StI2cFilters{}, StI2cBusTiming{300, 300, 250, 0}) <= 100'000);
static_assert(st_i2c_scl_hz(af, 250'000'000UL, *st_i2c_timing_for(af, 250'000'000UL, StI2cSpeed::fast_400k), StI2cFilters{},
                         st_i2c_bus_timing(StI2cSpeed::fast_400k)) <= 400'000);
static_assert(st_i2c_scl_hz(af, 250'000'000UL, *st_i2c_timing_for(af, 250'000'000UL, StI2cSpeed::fast_plus_1m), StI2cFilters{},
                         st_i2c_bus_timing(StI2cSpeed::fast_plus_1m)) <= 1'000'000);
// The chosen values meet 32.4.5's two lower bounds.
static_assert(st_i2c_setup_ok(32'000'000UL, *st_i2c_timing_for(af, 32'000'000UL, StI2cSpeed::fast_400k),
                           st_i2c_bus_timing(StI2cSpeed::fast_400k)));
static_assert(st_i2c_hold_ok(af, 32'000'000UL, *st_i2c_timing_for(af, 32'000'000UL, StI2cSpeed::fast_400k), StI2cFilters{},
                          st_i2c_bus_timing(StI2cSpeed::fast_400k)));
static_assert(st_i2c_setup_ok(250'000'000UL, *st_i2c_timing_for(af, 250'000'000UL, StI2cSpeed::fast_plus_1m),
                           st_i2c_bus_timing(StI2cSpeed::fast_plus_1m)));

// The errata's floors as refusals: 4 MHz holds Sm alone, 16
// MHz holds Sm and Fm, 2 MHz none.
static_assert(st_i2c_timing_for(af, 4'000'000UL, StI2cSpeed::standard_100k).has_value());
static_assert(!st_i2c_timing_for(af, 4'000'000UL, StI2cSpeed::fast_400k).has_value());
// The floors themselves, a clock at each and one hertz under it.
static_assert(!st_i2c_timing_for(af, 3'999'999UL, StI2cSpeed::standard_100k).has_value());
static_assert(st_i2c_timing_for(af, 10'000'000UL, StI2cSpeed::fast_400k).has_value());
static_assert(!st_i2c_timing_for(af, 9'999'999UL, StI2cSpeed::fast_400k).has_value());
static_assert(st_i2c_timing_for(af, 20'000'000UL, StI2cSpeed::fast_plus_1m).has_value());
static_assert(!st_i2c_timing_for(af, 19'999'999UL, StI2cSpeed::fast_plus_1m).has_value());
static_assert(st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::fast_400k).has_value());
static_assert(!st_i2c_timing_for(af, 16'000'000UL, StI2cSpeed::fast_plus_1m).has_value());
static_assert(!st_i2c_timing_for(af, 2'000'000UL, StI2cSpeed::standard_100k).has_value());
// A digital filter deep enough to eat the low period is refused by 32.4.3.
static_assert(!st_i2c_timing_for(af, 20'000'000UL, StI2cSpeed::fast_plus_1m, StI2cFilters{true, 15}).has_value());

// The SMBus time-outs against tables 177, 178 and 179. Table 178's 16 MHz
// row prints 0x3F (64 units, 8.192 ms) where 8 ms needs 62.5 units: the
// tightest code that covers it is 0x3E, one below the table.
static_assert(*st_i2c_timeout_code_for(8'000'000UL, 25'000u, false) == 0x61);
static_assert(*st_i2c_timeout_code_for(16'000'000UL, 25'000u, false) == 0xC3);
static_assert(*st_i2c_timeout_code_for(8'000'000UL, 8'000u, false) == 0x1F);
static_assert(*st_i2c_timeout_code_for(16'000'000UL, 8'000u, false) == 0x3E);
static_assert(*st_i2c_timeout_code_for(8'000'000UL, 50u, true) == 0x63);
static_assert(*st_i2c_timeout_code_for(16'000'000UL, 50u, true) == 0xC7);
static_assert(st_i2c_timeout_us(16'000'000UL, 0xC7, true) == 50);

} // namespace st_i2c_checks

} // namespace brio
