/*
 * i2c.hpp
 *
 * The I2C of the STM32F4 (RM0090 ch. 27, RM0390 ch. 24, RM0383 ch. 18 -
 * one chapter, three manuals, the same registers) as a bus for a
 * program: a sensor, a touch controller or a converter on two wires,
 * this chip the controller, or this chip answering as a target. Up to
 * three instances of the F1 lineage's event machine, in the layers
 * every brio bus driver has (docs/design/i2c-bus.md):
 *
 *  I2c<n>                the resource: the register block, its APB1 gate
 *                        and its reset, its two vectors, and the whole
 *                        register description as verbs - the clock
 *                        arithmetic (FREQ, CCR under F/S and DUTY, TRISE),
 *                        the noise filters, 7- and 10-bit own addresses
 *                        with the dual address and the general call, the
 *                        control bits (START, STOP, ACK, POS), every flag
 *                        with the sequence that clears it, SMBus and PEC,
 *                        the DMA requests with LAST. It decides nothing.
 *  I2cHost<n, pins, ...> the engine util/i2c_bus.hpp's I2cBus drives (the
 *                        arbiter, an active object that takes one request
 *                        at a time and replies with an event): one Request
 *                        is one tenure, the time the controller holds the
 *                        bus from START to STOP. The Request is
 *                        {addr, tx, tx_len, rx, rx_len, reply, speed}, the
 *                        tenure shape util/i2c_bus.hpp describes, the
 *                        speed an I2cSpeed of this block's two rows
 *                        (standard_100k, fast_400k; no Fast-mode Plus): a
 *                        program written over I2cBus compiles against this
 *                        engine unchanged as long as it names no speed
 *                        this block lacks.
 *  I2cClient<n, pins>    the target side, a thin polled surface with two
 *                        ISR bodies: a client is a protocol and which one
 *                        is the application's.
 *
 * The smallest use, a bus with one device driven from the loop
 * (docs/stm32f4/i2c.md's opening, on the STM32F429I-DISC1):
 *
 *     constexpr brio::I2cPins pins{.scl = {'A', 8, brio::PinFunction::af4},
 *                                  .sda = {'C', 9, brio::PinFunction::af4}};
 *     using Bus = brio::I2cHost<3, pins>;
 *     Bus::init(clock);   // after the clock task: both rows solved for PCLK1
 *     extern "C" void I2C3_EV_IRQHandler() { if (Bus::isr()) { done = true; } }
 *     extern "C" void I2C3_ER_IRQHandler() { if (Bus::error_isr()) { done = true; } }
 *     ...
 *     // r: one Request. True: already complete, read Bus::status(), no vector follows.
 *     // False: r's buffers lent until done.
 *     if (Bus::start(r)) { done = true; }
 *
 * and under the arbiter the vectors post the completion instead:
 * `if (Bus::isr()) { post<Arb>(TransferDone{Bus::status()}); }`.
 *
 * Who calls what, and from where. init(), commit(), unstick(), recover()
 * and release() are main-context verbs: init(), unstick() and recover()
 * take the instance's two NVIC lines down while they work and enable them
 * again, release() leaves them down, commit() touches neither, and none
 * of them masks interrupts globally. init()
 * computes the timing from the APB1 rate the clock type claims, so it
 * runs after the clock task's init(); it answers false when not even
 * standard mode can be solved for that rate. start() is the arbiter's,
 * from its dispatch (main context), one tenure at a time - it does not
 * check that the previous tenure has completed, I2cBus is what
 * serializes. It waits in its caller, bounded and timed on the DWT's
 * cycle counter, which init() turns on: stop_drain_us (5 ms) for the last
 * tenure's STOP to leave the wire and bus_free_us (100 us) for BUSY to
 * fall; a STOP still standing past the first bound is answered there,
 * i2c_timeout with no START, whatever the arbiter's per-bus timeout, and
 * BUSY standing past the second is judged by what the lines did over it
 * (wait_bus_free()): answered i2c_bus_busy or i2c_line_held with no START,
 * or reset in place (SWRST) when it stood over two still, high lines, after
 * which the START goes.
 * release() waits the same way, bounded by stop_drain_us, for that STOP
 * before it disables the block. The counter counts core CYCLES, so each
 * bound is counted at the faster of the core rate the last commit recorded
 * and the rate a crystal's failure drops the core to (poll_for_us()). A probe
 * that stopped the counter makes each wait some two and a half times as long
 * (poll_for_us()). isr(), error_isr() and dma_isr() are the bodies the
 * program's handlers for the event vector, the error vector and the two
 * DMA streams call, and nothing else calls them; each runs to completion
 * like every interrupt handler in brio. The one wait inside them: on the
 * last byte of a read of three or more, isr() polls RxNE up to 400 000
 * times and, if that bound runs out, reads DR regardless and reports
 * i2c_ok with what it holds (receive_step(); docs/stm32f4/i2c.md lists
 * it as open). The Request's two buffers are lent from the post (or from
 * start()) to the completion: untouched and in scope until then, which
 * the Borrowed type records and nothing checks. The resource's verbs
 * have no guard of their own: a program that drives I2c<n> by hand owns
 * the sequencing.
 *
 * The machine this chapter prescribes is a set of software sequences,
 * each stretching SCL low until it completes (27.3.2 and 27.3.3): EV5 (SB
 * up: read SR1, write the address into DR), EV6 (ADDR up: read SR1 then
 * SR2), EV8 (TxE: write DR), EV8_2 (TxE and BTF: the last byte is out,
 * STOP or repeated START), EV7 (RxNE: read DR) - and a receive procedure
 * that depends on the count: one byte wants ACK cleared before ADDR is
 * cleared and STOP set right after; two bytes want POS set with ACK, ACK
 * cleared after ADDR, and the pair read after one BTF; three or more run
 * on RxNE until three remain, then wait for BTF twice - the first clears
 * ACK and reads N-2, the second sets STOP and reads N-1 and N. All of it
 * is in `isr()`, phase by phase, and it is the reason ITBUFEN is switched
 * on and off during a tenure: TxE and RxNE interrupt only while the byte
 * pump needs them, BTF (under ITEVTEN alone) carries the rest. ITEVTEN
 * itself is on from start() to the completion and off between tenures,
 * because the flags that end a tenure are levels that outlive it - BTF
 * stands until the STOP requested on it is on the wire - and a vector left
 * on re-enters for all that time (isr() says what was measured). A phase on
 * the DMA streams keeps it down too, from ADDR's entry to the stream's
 * completion: a late stream holds BTF up with nothing for the vector to do.
 *
 * What the engine takes from the chapter beyond the sequences, each
 * measured on the STM32F429I-DISC1 (docs/stm32f4/i2c.md has the
 * inventory and the numbers): the entry that clears ADDR loads the first
 * two bytes itself (the data register and the shifter, TxE rising within
 * twenty cycles of each store), so a write of one or two bytes and a
 * register index take no per-byte interrupt at all; the repeated START
 * of a write-then-read is requested while the last written byte shifts
 * (27.3.3's note), with a dummy store into DR that keeps BTF down until
 * the Sr; CR2's enables move in one store each time (control2()).
 *
 * A refused last byte is closed from the Sr, not at the NACK. The NACK of
 * the byte behind which the repeated START was requested arrives with
 * START standing, and 27.6.1 forbids any CR1 access until the hardware
 * clears that bit ("a risk of setting a second STOP, START or PEC
 * request"), while 27.3.4 lets a NACKed controller answer with a repeated
 * START. So the engine writes nothing at the NACK: the controller sends
 * the Sr, and its SB is answered with the address and the write bit and a
 * STOP behind it - a void write - the tenure reporting i2c_nack_data once
 * that address is acknowledged or refused. A CR1 store that withdrew the
 * START and requested the STOP at the NACK left the event vector
 * re-entering for ever with SB standing, the core at 48 MHz and the bus at
 * 400 kHz (measured on the Nucleo-F446RE's self-link, docs/stm32f4/i2c.md).
 *
 * The rate is the instance's own APB1 clock, never SYSCLK, and this
 * chapter needs it stated three times over: FREQ carries it in whole
 * megahertz (2 to 50 - 27.6.2; below 2 MHz no speed is legal and below
 * 4 MHz Fm mode is not: init() refuses the first and marks the fast row
 * unreachable for the second, speed_ok()), CCR divides it into the
 * SCL period, and TRISE bounds the SCL feedback loop. The CCR arithmetic
 * is the F1 lineage's: standard mode divides by 2 x CCR, fast mode by
 * 3 x CCR at DUTY 2 and by 25 x CCR at DUTY 16/9, rounded up here so a bus
 * never runs faster than asked. TRISE is an argument and not an
 * assumption, as the bus edges are on the AVR's TWI: it is the wire's
 * maximum rise time in nanoseconds - the specification's own 1000 ns in Sm
 * and 300 ns in Fm by default - converted to APB periods and incremented
 * by one, which is what 27.6.9 asks for.
 *
 * The noise filters are not on every part. I2C_FLTR - the analog filter's
 * off switch and the digital filter's length in APB periods - exists on
 * every part of the pack but the F405 class, and the reserve (the table
 * of what each part has, read off the device header) asks the header for
 * it (stm32f4/device_tables.hpp's `i2c_has_filter()`); the verb refuses
 * where the register is not there. Table 122's ceiling on the digital
 * filter is published as `i2c_digital_filter_max()` and is advice, not a
 * refusal: it is the bound that keeps the data hold time inside the bus
 * specification with the analog filter off, and the chapter itself allows
 * higher values to a system that can take the violation.
 *
 * Three errata of this chapter shape the code (ES0206 2.10, ES0298 2.11,
 * ES0287 2.9 - the same six items on all three parts):
 *  - A bus error can be detected spuriously in controller mode, and
 *    "detection of bus error has no effect on the I2C-bus transfer in
 *    controller mode". The manual says as much of a real one (27.3.4: in
 *    controller mode the lines are not released and the transfer is
 *    unaffected), so BERR is never a reason to abort a tenure here: the
 *    error body clears it, counts it - `spurious_bus_errors()` - and lets
 *    the transfer run on. This is where this family's engine differs from
 *    the CH32V00x's, whose chapter has no such erratum.
 *  - A START cannot be generated after a misplaced STOP, and the
 *    workaround is SWRST. That is exactly what `recover()` does, so a
 *    tenure that never answers and is timed out by the arbiter comes back
 *    through the errata's own escape.
 *  - The repeated START's setup time can be violated in standard mode
 *    between 88 and 100 kHz. A write-then-read Request is a repeated
 *    start, so the fact is published rather than hidden -
 *    `repeated_start_setup_at_risk(speed)` - and the workaround (Fm, or a
 *    slower Sm) is the application's to take.
 * Three more are the application's and live in docs/stm32f4/i2c.md: SMBus
 * 2.0 is not fully supported, a target transmitter with NOSTRETCH can
 * violate the data valid time, and a 5 V bus violates the rise times.
 *
 * Two optional DMA engine slots, the shape every brio bus task has: name
 * a stm32f4/dma.hpp DmaTxEngine and DmaRxEngine and the data phases of a
 * Request that names `dma` move without the CPU but for a read of two (I2cHost's comment);
 * name neither (the default) and every engine branch disappears. A stream and a channel are not free - the request
 * mapping gives an instance one, two or three (controller, stream,
 * channel) cells and no others, all of them on DMA1 - so a slot is checked
 * against the reserve's I2C slice of those tables at compile time, and
 * refused on a part class whose manual was not read.
 *
 * The pads are the application's, as `SpiPins` has them: SCL, SDA and the
 * optional SMBus alert as `PinSel`s, each with the alternate function the
 * datasheet gives that signal on that pad - AF4 for I2C1, I2C2 and I2C3,
 * with AF9 on the handful of pads (PB3, PB4, PB8, PB9 on some parts) that
 * only the datasheet's table can settle. The device header carries no pin
 * table at all, so nothing here can check an AF: the bench is the check.
 * Both lines go out open drain - that is the bus - and the pull-ups are
 * external.
 *
 * Not covered yet is at the end of docs/stm32f4/i2c.md.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>
#include <type_traits>

#include "stm32f4xx.h"

#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// The SR1 bits, spelled once for the handlers and the suites (27.6.6).
struct I2cFlag {
    I2cFlag() = delete;
    static constexpr uint32_t start_bit = I2C_SR1_SB;
    static constexpr uint32_t address = I2C_SR1_ADDR;
    static constexpr uint32_t byte_finished = I2C_SR1_BTF;
    static constexpr uint32_t header10 = I2C_SR1_ADD10;
    static constexpr uint32_t stop = I2C_SR1_STOPF;
    static constexpr uint32_t rx_not_empty = I2C_SR1_RXNE;
    static constexpr uint32_t tx_empty = I2C_SR1_TXE;
    static constexpr uint32_t bus_error = I2C_SR1_BERR;
    static constexpr uint32_t arbitration_lost = I2C_SR1_ARLO;
    static constexpr uint32_t ack_failure = I2C_SR1_AF;
    static constexpr uint32_t overrun = I2C_SR1_OVR;
    static constexpr uint32_t pec_error = I2C_SR1_PECERR;
    static constexpr uint32_t timeout = I2C_SR1_TIMEOUT;
    static constexpr uint32_t smb_alert = I2C_SR1_SMBALERT;
    /// What ITERREN puts on the error vector - the seven rc_w0 bits.
    static constexpr uint32_t errors = bus_error | arbitration_lost | ack_failure | overrun |
                                       pec_error | timeout | smb_alert;
};

/// The CR1 bits a PE clear takes down that are the PROGRAM'S SETTINGS
/// rather than one transfer's. 27.6.1 names five bits the hardware clears
/// when PE=0 - ALERT, PEC, POS, ACK and START. ACK decides whether the
/// next address match and the bytes received after it are answered, and
/// ALERT holds the SMBA pad low until the program lets it go: those two
/// are settings. START and PEC are requests of the transfer under way,
/// and POS is, by 27.6.1's own note, for a controller's two-byte receive
/// alone, written at each: a PE cycle may drop those three. A PE cycle
/// (I2c::pe_cycle()) puts the two settings back as it found them.
inline constexpr uint32_t i2c_pe_settings = I2C_CR1_ACK | I2C_CR1_ALERT;

/// The two speeds 27.1 names. This block has no Fm+: 400 kHz is the top.
enum class I2cSpeed : uint8_t { standard_100k = 0, fast_400k = 1 };

inline constexpr uint8_t i2c_speed_count = 2;

constexpr uint32_t i2c_speed_hz(I2cSpeed s) {
    return s == I2cSpeed::fast_400k ? 400'000UL : 100'000UL;
}

/// Fast mode's two duty shapes (CCR.DUTY): Tlow/Thigh = 2, or 16/9.
enum class I2cDuty : uint8_t { ratio_2 = 0, ratio_16_9 = 1 };

/// What the three timing registers hold for one speed at one APB1 clock.
struct I2cTiming {
    uint8_t freq_mhz = 0;   ///< CR2.FREQ, the APB1 clock in whole MHz
    uint16_t ccr = 0;       ///< CCR with F/S and DUTY
    uint8_t trise = 0;      ///< TRISE, the rise time in APB periods plus one
};

/// 27.6.2's window for FREQ, and 27.3.2's floor per mode.
inline constexpr uint32_t i2c_min_pclk_hz = 2'000'000UL;
inline constexpr uint32_t i2c_min_fast_pclk_hz = 4'000'000UL;
inline constexpr uint32_t i2c_max_pclk_hz = 50'000'000UL;

/// CCR is twelve bits with a floor of 4 in Sm and 1 in Fm (27.6.8);
/// TRISE is six.
inline constexpr uint16_t i2c_ccr_mask = 0x0FFFu;
inline constexpr uint16_t i2c_ccr_min_standard = 4;
inline constexpr uint16_t i2c_ccr_min_fast = 1;
inline constexpr uint8_t i2c_trise_mask = 0x3Fu;

/// The I2C specification's maximum SCL rise times, which are what TRISE
/// is programmed from when the application states nothing else.
inline constexpr uint16_t i2c_standard_rise_ns = 1000;
inline constexpr uint16_t i2c_fast_rise_ns = 300;

/**
 * The chapter's arithmetic (27.6.8): standard mode SCL = pclk / (2 x CCR),
 * fast mode pclk / (3 x CCR) at DUTY 2 and pclk / (25 x CCR) at DUTY 16/9,
 * with CCR ROUNDED UP - a bus at most as fast as asked - and clamped to
 * the chapter's floor, which inside FREQ's own window never binds. TRISE
 * is `rise_ns` in whole APB periods plus one (27.6.9).
 *
 * Nullopt outside FREQ's window (2 to 50 MHz, and 4 MHz for Fm), when CCR
 * would not fit its twelve bits, or when TRISE would not fit its six -
 * every one of them a refusal rather than a value the register cannot
 * hold.
 */
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed,
                                                  I2cDuty duty = I2cDuty::ratio_2,
                                                  uint16_t rise_ns = 0) {
    if (pclk < i2c_min_pclk_hz || pclk > i2c_max_pclk_hz) {
        return {};
    }
    const bool fast = speed == I2cSpeed::fast_400k;
    if (fast && pclk < i2c_min_fast_pclk_hz) {
        return {};
    }
    if (rise_ns == 0u) {
        rise_ns = fast ? i2c_fast_rise_ns : i2c_standard_rise_ns;
    }
    const uint32_t hz = i2c_speed_hz(speed);
    const uint32_t div = fast ? (duty == I2cDuty::ratio_16_9 ? 25UL : 3UL) * hz : 2UL * hz;
    uint32_t ccr = (pclk + div - 1UL) / div;
    const uint32_t floor = fast ? i2c_ccr_min_fast : i2c_ccr_min_standard;
    if (ccr < floor) {
        ccr = floor;   // slower than asked, never faster
    }
    if (ccr > i2c_ccr_mask) {
        return {};
    }
    // The product is nanoseconds times hertz: 1000 x 50e6 overflows 32
    // bits, so the accumulator names its width.
    const uint32_t trise =
        static_cast<uint32_t>((static_cast<uint64_t>(rise_ns) * pclk) / 1'000'000'000ULL) + 1UL;
    if (trise > i2c_trise_mask) {
        return {};
    }
    uint16_t bits = static_cast<uint16_t>(ccr);
    if (fast) {
        bits = static_cast<uint16_t>(bits | I2C_CCR_FS);
        if (duty == I2cDuty::ratio_16_9) {
            bits = static_cast<uint16_t>(bits | I2C_CCR_DUTY);
        }
    }
    return I2cTiming{static_cast<uint8_t>(pclk / 1'000'000UL), bits,
                     static_cast<uint8_t>(trise)};
}

/// What a timing really produces, for the record - the arithmetic's own
/// answer, which the rise time and the input filters lengthen a little on
/// the wire (27.6.8's closing note).
constexpr uint32_t i2c_scl_hz(uint32_t pclk, I2cTiming t) {
    const uint32_t ccr = t.ccr & i2c_ccr_mask;
    if (ccr == 0u) {
        return 0;
    }
    if ((t.ccr & I2C_CCR_FS) == 0u) {
        return pclk / (2UL * ccr);
    }
    return pclk / (((t.ccr & I2C_CCR_DUTY) != 0u ? 25UL : 3UL) * ccr);
}

/**
 * ES0206 2.10.4 (ES0298 2.11.4, ES0287 2.9.4): the setup time of a
 * REPEATED START can be violated in controller standard mode between
 * 88 and 100 kHz - independently of the APB clock, and only when the
 * target stretches the clock or the SCL rise time is above 300 ns. The
 * workaround is Fm mode or a standard-mode rate below 88 kHz. A
 * write-then-read Request is a repeated start, so the answer belongs
 * beside the bus and not only in a document.
 */
constexpr bool i2c_repeated_start_at_risk(I2cSpeed speed, uint32_t scl_hz_in_force) {
    return speed == I2cSpeed::standard_100k && scl_hz_in_force > 88'000UL;
}

/// The analog filter's off switch and the digital filter's length in APB
/// periods (27.6.10). Absent on the F405 class: every verb that writes it
/// refuses there.
struct I2cFilter {
    bool analog = true;     ///< ANOFF inverted: the reset state has it on
    uint8_t digital = 0;    ///< DNF[3:0], 0 = off
};

/**
 * Table 122's ceiling on DNF - the largest digital filter that keeps the
 * data hold time inside the bus specification with the analog filter off,
 * per APB1 band and mode. It is ADVICE and not a refusal: 27.3.5's own
 * note allows more "if the system can support maximum hold time
 * violation". Zero below the band the table starts at.
 */
constexpr uint8_t i2c_digital_filter_max(uint32_t pclk, I2cSpeed speed) {
    const bool fast = speed == I2cSpeed::fast_400k;
    if (pclk < 2'000'000UL) {
        return 0;
    }
    if (pclk <= 5'000'000UL) {
        return fast ? 0 : 2;
    }
    if (pclk <= 10'000'000UL) {
        return fast ? 0 : 12;
    }
    if (pclk <= 20'000'000UL) {
        return fast ? 1 : 15;
    }
    if (pclk <= 30'000'000UL) {
        return fast ? 7 : 15;
    }
    if (pclk <= 40'000'000UL) {
        return fast ? 13 : 15;
    }
    return 15;
}

/// A target's addresses (27.3.2): one 7- or 10-bit own address, an
/// optional second 7-bit one (ENDUAL), the general call.
struct I2cAddressConfig {
    uint16_t own = 0;                 ///< 7 bits, or 10 with ten_bit
    bool ten_bit = false;
    std::optional<uint8_t> second{};  ///< OAR2: a second 7-bit address
    bool general_call = false;
};

constexpr bool i2c_address_config_valid(const I2cAddressConfig& a) {
    if (a.ten_bit) {
        return a.own <= 0x3FFu && !a.second;   // ENDUAL is a 7-bit arrangement
    }
    return a.own <= 0x7Fu && (!a.second || *a.second <= 0x7Fu);
}

/// SMBus, as 27.3.7 configures it: the mode, which of the two device
/// types this side is, and the address resolution protocol.
struct I2cSmbusConfig {
    bool enabled = false;
    bool host = false;   ///< SMBTYPE: false = SMBus device, true = SMBus host
    bool arp = false;    ///< ENARP
};

/**
 * The pads an I2C link claims, each with the alternate function the
 * DATASHEET gives that signal on that pad (AF4 for the three instances,
 * with AF9 on a handful of pads). SMBA is optional and only means
 * anything in SMBus mode.
 */
struct I2cPins {
    PinSel scl{};
    PinSel sda{};
    PinSel smba{};
};

/// A bus needs both lines, and no two signals may name the same pad.
constexpr bool i2c_pins_valid(const I2cPins& p) {
    if (!p.scl.valid() || !p.sda.valid()) {
        return false;
    }
    const PinSel all[] = {p.scl, p.sda, p.smba};
    for (uint8_t i = 0; i < 3u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 3u; ++j) {
            if (all[i].valid() && all[j].valid() && all[i].port == all[j].port &&
                all[i].pin == all[j].pin) {
                return false;
            }
        }
    }
    return true;
}

// =============================================================================
// I2c<n>: the resource
// =============================================================================

/**
 * One I2C instance, register by register. Every verb stores what it names
 * and nothing else; a verb whose combination the chapter declares wrong,
 * or whose register this part has not, refuses (false, nothing written).
 * The tasks below are written on these verbs; a program that wants the
 * chapter beyond a bus transaction - SMBus, PEC, a 10-bit target - reaches
 * them here.
 */
template <uint8_t n>
struct I2c {
    static_assert(i2c_present(n),
                  "brio I2c: this device has no I2C instance of that number (the device "
                  "header declares no I2Cn_BASE for it; I2C1 and I2C2 are on every part of "
                  "this family, I2C3 on every one but the F410)");

    I2c() = delete;

    static constexpr uint8_t number = n;
    /// Every I2C of this family is APB1's - asked of the enable bit's own
    /// register (stm32f4/device_tables.hpp), not written down as a rule.
    static constexpr bool on_apb2 = i2c_on_apb2(n);
    static constexpr IRQn_Type event_irq = i2c_event_irq(n);
    static constexpr IRQn_Type error_irq = i2c_error_irq(n);
    /// Whether I2C_FLTR's fields exist on this part at all.
    static constexpr bool has_filter = i2c_has_filter();

    static I2C_TypeDef& regs() { return *reinterpret_cast<I2C_TypeDef*>(i2c_base(n)); }

    // ---- the gate and the reset ------------------------------------------------
    static void bus_clock(bool on) {
        if constexpr (on_apb2) {
            Rcc::apb2_clock(i2c_clock_mask(n), on);
        } else {
            Rcc::apb1_clock(i2c_clock_mask(n), on);
        }
    }
    static bool bus_clock() {
        if constexpr (on_apb2) {
            return Rcc::apb2_clock(i2c_clock_mask(n));
        } else {
            return Rcc::apb1_clock(i2c_clock_mask(n));
        }
    }
    /// Every register to its reset value through the RCC's reset line.
    static void reset() {
        if constexpr (on_apb2) {
            Rcc::apb2_reset(i2c_clock_mask(n));
        } else {
            Rcc::apb1_reset(i2c_clock_mask(n));
        }
    }

    // ---- the timing -----------------------------------------------------------
    /**
     * FREQ, CCR and TRISE, with PE clear on the way in: all three "must be
     * configured only when the I2C is disabled" (27.6.8, 27.6.9), and the
     * peripheral enable is left DOWN - the caller raises it when the whole
     * configuration stands.
     */
    static void timing(I2cTiming t) {
        I2C_TypeDef& r = regs();
        r.CR1 &= ~I2C_CR1_PE;
        r.CR2 = (r.CR2 & ~I2C_CR2_FREQ_Msk) | (static_cast<uint32_t>(t.freq_mhz) & I2C_CR2_FREQ_Msk);
        r.CCR = t.ccr;
        r.TRISE = t.trise;
    }
    static I2cTiming timing() {
        const I2C_TypeDef& r = regs();
        return I2cTiming{static_cast<uint8_t>(r.CR2 & I2C_CR2_FREQ_Msk),
                         static_cast<uint16_t>(r.CCR),
                         static_cast<uint8_t>(r.TRISE & i2c_trise_mask)};
    }

    /**
     * The two noise filters (27.3.5). Refused where the part has no FLTR
     * register at all, where the length would not fit its four bits, and
     * while PE stands - "DNF[3:0] must only be configured when the I2C is
     * disabled".
     */
    /// The register is not merely unwritten where the part has not got it:
    /// its FIELD IS NOT IN THE HEADER'S I2C_TypeDef at all on the F405
    /// class, so the two accesses are selected by the preprocessor - the
    /// one question only it can ask - while `has_filter` above is the
    /// VALUE a caller and a static_assert read (the reserve's rule).
    static bool filter(const I2cFilter& f) {
#if defined(I2C_FLTR_ANOFF)
        if (f.digital > 15u || enabled()) {
            return false;
        }
        regs().FLTR = (f.analog ? 0u : I2C_FLTR_ANOFF) | static_cast<uint32_t>(f.digital);
        return true;
#else
        (void)f;
        return false;
#endif
    }
    static I2cFilter filter() {
#if defined(I2C_FLTR_ANOFF)
        const uint32_t v = regs().FLTR;
        return I2cFilter{(v & I2C_FLTR_ANOFF) == 0u, static_cast<uint8_t>(v & I2C_FLTR_DNF)};
#else
        return I2cFilter{};
#endif
    }

    // ---- the own addresses ------------------------------------------------------
    /**
     * OAR1 and OAR2, refused by i2c_address_config_valid()'s rules. Bit 14
     * of OAR1 "should always be kept at 1 by software" (27.6.3) and every
     * write here keeps it.
     */
    static bool addresses(const I2cAddressConfig& a) {
        if (!i2c_address_config_valid(a)) {
            return false;
        }
        uint32_t o1 = 1u << 14;
        if (a.ten_bit) {
            o1 |= I2C_OAR1_ADDMODE | (static_cast<uint32_t>(a.own) & 0x3FFu);
        } else {
            o1 |= (static_cast<uint32_t>(a.own) & 0x7Fu) << 1;
        }
        regs().OAR1 = o1;
        regs().OAR2 = a.second ? (I2C_OAR2_ENDUAL | ((static_cast<uint32_t>(*a.second) & 0x7Fu) << 1))
                               : 0u;
        general_call(a.general_call);
        return true;
    }

    /// Whether the block holds a configured TARGET: an own address in OAR1
    /// (bit 14 alone already makes it non-zero), a second one (OAR2's
    /// ENDUAL) or the general call (CR1's ENGC). addresses() alone writes
    /// the three, and each resets to zero (27.6.3, 27.6.4, 27.6.1), so a
    /// block a controller configured from the reset line reads all three
    /// as zero - as does a block whose bus clock is gated. The one fact
    /// I2cHost and I2cClient of one instance tell each other apart by.
    static bool holds_target() {
        const I2C_TypeDef& r = regs();
        return r.OAR1 != 0u || (r.OAR2 & I2C_OAR2_ENDUAL) != 0u || (r.CR1 & I2C_CR1_ENGC) != 0u;
    }

    // ---- the peripheral -----------------------------------------------------------
    static void enable() { regs().CR1 |= I2C_CR1_PE; }
    /// 27.6.1: "in controller mode, this bit must not be reset before the
    /// end of the communication" - and every bit PE clears takes effect at
    /// the end of the current transfer.
    static void disable() { regs().CR1 &= ~I2C_CR1_PE; }
    static bool enabled() { return (regs().CR1 & I2C_CR1_PE) != 0u; }

    /// A PE CYCLE THAT KEEPS THE PROGRAM'S SETTINGS: PE cleared, held down
    /// across three reads of CR1, set again, and then the bits of
    /// i2c_pe_settings (ACK, ALERT) written back as they stood before. With
    /// PE down the state machines and the status flags are reset while
    /// CR2, OAR1, OAR2, CCR and TRISE are untouched (27.6.1; measured, the
    /// address and the timing surviving, docs/stm32f4/i2c.md). THE THREE
    /// READS ARE THE WINDOW, and both of its bounds are measured
    /// (docs/stm32f4/i2c.md): two adjacent stores are one bus cycle, which
    /// the block does not always see as a level, and a window a microsecond
    /// wide makes a target deaf to a controller that opens its next tenure
    /// at once. So the window - PE's read-modify-write down, the three
    /// reads, PE's read-modify-write up - and the settings' read-modify-write
    /// after it, nine accesses to the block, run with interrupts masked: a
    /// handler taken inside the window from main context would hold PE down
    /// for its own length, and one taken between PE's rise and the
    /// write-back would run with PE up and ACK still down (27.6.1 clears
    /// ACK with PE), the target refusing its address meanwhile. The
    /// settings' read before the masked span is not masked: a write to CR1
    /// from a vector between that read and the mask is undone, as with any
    /// read-modify-write of the register. Waits for nothing else. FOR A
    /// TARGET BETWEEN TENURES, AT A READ'S CLOSING NACK: never
    /// with a controller tenure of this block in flight (27.6.1: PE "must
    /// not be reset before the end of the communication" in master mode -
    /// the START and the state machine go, and the host's vector waits for
    /// events that will not come), and on a target it cuts whatever tenure
    /// is open, the lines released mid-byte.
    static void pe_cycle() {
        const uint32_t kept = regs().CR1 & i2c_pe_settings;
        InterruptGuard guard;   // the PE-low window and the write-back, nothing else
        disable();
        (void)enabled();
        (void)enabled();
        (void)enabled();
        enable();
        regs().CR1 |= kept;
    }

    /// SWRST: the state machines, the flags and the whole register file
    /// back to reset - the configuration included (measured, CCR, OAR1 and
    /// PE all read zero after it, docs/stm32f4/i2c.md), so a caller writes
    /// again everything it configured, as the host's recovery does -
    /// 27.6.1's own verb for a bus that shows BUSY with no STOP in sight,
    /// and the workaround ES0206 2.10.3 prescribes for a START that will
    /// not come out. Pulsed here: set, then cleared.
    static void software_reset() {
        regs().CR1 |= I2C_CR1_SWRST;
        regs().CR1 &= ~I2C_CR1_SWRST;
    }

    // ---- the control bits ---------------------------------------------------------
    [[gnu::always_inline]] static void start() { cr1(I2C_CR1_START, true); }
    [[gnu::always_inline]] static bool starting() { return (regs().CR1 & I2C_CR1_START) != 0u; }
    [[gnu::always_inline]] static void stop() { cr1(I2C_CR1_STOP, true); }
    [[gnu::always_inline]] static bool stopping() { return (regs().CR1 & I2C_CR1_STOP) != 0u; }
    [[gnu::always_inline]] static void ack(bool on) { cr1(I2C_CR1_ACK, on); }
    /// ACK as it stands: set and cleared by software, and cleared by the
    /// hardware whenever PE goes to 0 (27.6.1).
    static bool acknowledging() { return (regs().CR1 & I2C_CR1_ACK) != 0u; }
    /// POS: the ACK bit governs the NEXT byte to arrive rather than the
    /// current one - the two-byte receive's arrangement, and 27.6.1 says
    /// it is for that alone.
    [[gnu::always_inline]] static void pos(bool on) { cr1(I2C_CR1_POS, on); }
    static void general_call(bool on) { cr1(I2C_CR1_ENGC, on); }
    static void no_stretch(bool on) { cr1(I2C_CR1_NOSTRETCH, on); }

    // ---- SMBus and PEC (27.3.7, 27.3.9) --------------------------------------------
    static void smbus(const I2cSmbusConfig& s) {
        uint32_t v = regs().CR1 & ~(I2C_CR1_SMBUS | I2C_CR1_SMBTYPE | I2C_CR1_ENARP);
        if (s.enabled) { v |= I2C_CR1_SMBUS; }
        if (s.host) { v |= I2C_CR1_SMBTYPE; }
        if (s.arp) { v |= I2C_CR1_ENARP; }
        regs().CR1 = v;
    }
    static bool smbus() { return (regs().CR1 & I2C_CR1_SMBUS) != 0u; }
    /// ALERT: drives the SMBA pad low, and the alert response address is
    /// acknowledged.
    static void alert(bool on) { cr1(I2C_CR1_ALERT, on); }
    static void pec(bool on) { cr1(I2C_CR1_ENPEC, on); }
    static bool pec() { return (regs().CR1 & I2C_CR1_ENPEC) != 0u; }
    /// The frame after this one is the PEC: written after the TxE of the
    /// last byte in transmission, after the RxNE of the last byte in
    /// reception.
    static void pec_transfer() { cr1(I2C_CR1_PEC, true); }
    static bool pec_pending() { return (regs().CR1 & I2C_CR1_PEC) != 0u; }
    /// The internal PEC, in SR2's upper half.
    static uint8_t pec_value() {
        return static_cast<uint8_t>((regs().SR2 & I2C_SR2_PEC_Msk) >> I2C_SR2_PEC_Pos);
    }

    // ---- DMA ------------------------------------------------------------------------
    /// DMAEN with LAST: LAST makes the block NACK the byte after EOT_1, so
    /// a controller receiver's last byte is refused without the CPU
    /// (27.3.8). It must be set before the ADDR event, or during it.
    static void dma(bool on, bool last = false) {
        uint32_t v = regs().CR2 & ~(I2C_CR2_DMAEN | I2C_CR2_LAST);
        if (on) { v |= I2C_CR2_DMAEN; }
        if (last) { v |= I2C_CR2_LAST; }
        regs().CR2 = v;
    }
    static volatile void* data_address() { return &regs().DR; }

    // ---- data and status -------------------------------------------------------------
    [[gnu::always_inline]] static void data(uint8_t v) { regs().DR = v; }
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().DR); }
    [[gnu::always_inline]] static uint32_t status1() { return regs().SR1; }
    [[gnu::always_inline]] static uint32_t status2() { return regs().SR2; }
    [[gnu::always_inline]] static bool flag(uint32_t mask) { return (regs().SR1 & mask) != 0u; }
    [[gnu::always_inline]] static bool busy() { return (regs().SR2 & I2C_SR2_BUSY) != 0u; }
    /// MSL: this side is the bus controller in the tenure under way.
    static bool host() { return (regs().SR2 & I2C_SR2_MSL) != 0u; }
    /// TRA: this side is transmitting in the tenure under way.
    static bool transmitting() { return (regs().SR2 & I2C_SR2_TRA) != 0u; }
    static bool second_address_matched() { return (regs().SR2 & I2C_SR2_DUALF) != 0u; }
    static bool general_call_matched() { return (regs().SR2 & I2C_SR2_GENCALL) != 0u; }
    static bool smbus_host_matched() { return (regs().SR2 & I2C_SR2_SMBHOST) != 0u; }
    static bool smbus_default_matched() { return (regs().SR2 & I2C_SR2_SMBDEFAULT) != 0u; }

    /// EV6/EV1: ADDR is cleared by reading SR1 then SR2, in that order.
    /// Returns SR2, which tells the direction (TRA) and which address
    /// matched. 27.6.7 warns that SR2 must be read ONLY when ADDR is found
    /// set or after STOPF is cleared, which is what the phases guarantee.
    [[gnu::always_inline]] static uint32_t clear_addr() {
        (void)regs().SR1;
        return regs().SR2;
    }
    /// EV4: STOPF is cleared by reading SR1 then WRITING CR1.
    static void clear_stopf() {
        (void)regs().SR1;
        regs().CR1 = regs().CR1;
    }
    /// The seven error flags are rc_w0: a zero written into the bit.
    static void clear_errors(uint32_t mask) {
        regs().SR1 = ~(mask & I2cFlag::errors);
    }

    // ---- interrupts (27.4) --------------------------------------------------------------
    static void event_interrupt(bool on) { cr2(I2C_CR2_ITEVTEN, on); }
    /// ITBUFEN: TxE and RxNE reach the event vector too. 27.3.8 forbids it
    /// while a DMA request serves the same direction.
    static void buffer_interrupt(bool on) { cr2(I2C_CR2_ITBUFEN, on); }
    static void error_interrupt(bool on) { cr2(I2C_CR2_ITERREN, on); }

    /// CR2 in ONE store: FREQ as the timing in force states it, and the
    /// three interrupt enables with DMAEN and LAST as `enables` names them
    /// (the I2C_CR2_IT* and DMA bits). What an engine switches inside a
    /// tenure is three of these bits at once, and three read-modify-writes
    /// over APB1 would be six bus accesses where this is one.
    [[gnu::always_inline]] static void control2(uint8_t freq_mhz, uint32_t enables) {
        regs().CR2 = (static_cast<uint32_t>(freq_mhz) & I2C_CR2_FREQ_Msk) |
                     (enables & (I2C_CR2_ITERREN | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN |
                                 I2C_CR2_DMAEN | I2C_CR2_LAST));
    }

private:
    [[gnu::always_inline]] static void cr1(uint32_t bit, bool on) {
        if (on) { regs().CR1 |= bit; } else { regs().CR1 &= ~bit; }
    }
    static void cr2(uint32_t bit, bool on) {
        if (on) { regs().CR2 |= bit; } else { regs().CR2 &= ~bit; }
    }
};

// =============================================================================
// The engine slots
// =============================================================================

/// Two engines on one bus must not name the same STREAM: a stream moves
/// data one way and has one FIFO.
template <typename Tx, typename Rx>
constexpr bool i2c_engines_distinct() {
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
constexpr bool i2c_engine_placed() {
    if constexpr (!E::present) {
        return true;
    } else {
        return i2c_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
}

/// A DMA block the engines could not finish: the engine's own status code,
/// in the range util/bus_master.hpp leaves to engines and above the four
/// i2c_bus.hpp holds.
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/// What init() takes besides the clock: the shape of fast mode's duty
/// cycle, the wire's rise times (which is what TRISE is), and the noise
/// filters. Every field has the value a plain 100 kHz bus wants.
struct I2cHostConfig {
    I2cDuty duty = I2cDuty::ratio_2;
    uint16_t standard_rise_ns = i2c_standard_rise_ns;
    uint16_t fast_rise_ns = i2c_fast_rise_ns;
    I2cFilter filter{};
};

// =============================================================================
// I2cHost: the bus engine
// =============================================================================

/**
 * I2cHost<n, pins, TxEngine, RxEngine>
 *
 * The engine I2cBus (util/i2c_bus.hpp = BusMaster) drives. One Request is
 * one bus tenure: START, the address, tx_len bytes written, then - if
 * rx_len is not zero - a repeated START, the address again with the read
 * bit and rx_len bytes taken with the last one NACKed, then STOP. Both
 * spans empty is the PROBE: START, address, STOP - the ACK on the address
 * is the answer. Every outcome the wire can give comes back as
 * i2c_bus.hpp's codes through TransferDone{status()}.
 *
 * `speed` names a row of the timing table init() solves for the APB1
 * clock; a speed the clock cannot produce, an address outside 0x08..0x77
 * (util/i2c_bus.hpp), and `engine = I2cEngine::dma` on a host with no
 * engines bound are answered i2c_rejected inside start(), no byte moved -
 * one of the two synchronous completions of an I2C engine, the other being
 * a STOP held past stop_drain_us, i2c_timeout; the arbiter replies with status()
 * for both.
 *
 * THE PROGRAM NAMES THE ENGINE of every Request (Request::engine,
 * util/i2c_bus.hpp). `interrupt`, the default, runs both phases on the
 * vectors at any length. `dma` puts every phase with a length and a
 * buffer on the engine slots, ONE BYTE INCLUDED both ways: 24.3.8 (RM0090
 * 27.3.8) has the transmit stream fed on TxE whatever the count, and
 * gives a one-byte receive its own sequence - ACK cleared before ADDR is
 * cleared, which prime_receive() does at the read's SB for the pump as
 * well, the STOP programmed after ADDR's clear - while CR2.LAST makes the
 * block NACK the last byte of a longer receive run. A read of two alone
 * takes no stream: 24.3.3's two-byte procedure on the event vector, because
 * LAST acts only once the stream has taken the first byte (launch_rx()).
 * The same late stream costs a read of three or more one byte clocked off
 * the target, at its last two bytes (docs/stm32f4/i2c.md). A stream is this
 * host's alone (the ownership rule, docs/design/dma.md), so its start is not
 * asked whether it took: the transmit stream's comes at the ADDR entry,
 * before ADDR's clear, the receive stream's at the read's SB, before the
 * address goes out. Both engines or neither: a write-then-read tenure needs both directions
 * inside one tenure.
 *
 * Which to name is the program's judgement; docs/stm32f4/i2c.md gives
 * each phase's figures, from which length the engines cost the core
 * fewer cycles at each speed, with the arithmetic.
 *
 * THE PADS GO OUT OPEN DRAIN at `very_high`, which is what an I2C pad is:
 * the peripheral drives the lines low and lets the external pull-ups
 * raise them, and the slew class only shapes the falling edge.
 */
template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine>
class I2cHost {
    using S = I2c<n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from stm32f4/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read "
                  "tenure needs both directions inside one tenure");
    static_assert(i2c_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the transmit and receive engines must use DIFFERENT DMA "
                  "streams - a stream carries one direction and has one FIFO");
    static_assert(i2c_engine_placed<n, TxEngine, true>(),
                  "brio I2cHost: the transmit engine's (controller, stream, channel) is not "
                  "a cell this instance's transmit request is wired to - RM0090 table 43 and "
                  "its RM0390 / RM0383 twins, keyed per part class in "
                  "stm32f4/device_tables.hpp (a part class whose manual was not read has no "
                  "table, and an engine is refused there rather than guessed)");
    static_assert(i2c_engine_placed<n, RxEngine, false>(),
                  "brio I2cHost: the receive engine's (controller, stream, channel) is not a "
                  "cell this instance's receive request is wired to - see the transmit "
                  "engine's message");
    // Each engine's stream is this instance's request's, for the whole
    // image (docs/design/dma.md, "The ownership rule"): another owner on
    // either stream, or this request on another stream, does not compile.
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>>());
    static_assert(i2c_pins_valid(pins),
                  "brio I2cHost: these I2C pads are not a bus - SCL and SDA must both be "
                  "named, must be real pins of ports this part bonds, and no two signals may "
                  "name the same pad");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;
    using SmbaPin = Pin<pins.smba.valid() ? pins.smba.port : pins.scl.port,
                        pins.smba.valid() ? pins.smba.pin : pins.scl.pin>;

public:
    I2cHost() = delete;

    using Resource = S;

    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. A foreign START taken
    /// between start()'s read of BUSY and CR1.START parks this host's START
    /// until the bus is free (docs/design/i2c-bus.md, "The per-bus
    /// timeout"'s table: it parks, a PE cycle not forgetting it): a tenure
    /// that never ends leaves the request to the arbiter's timeout.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr I2cPins pin_sel = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// Are DMA engines bound (both slots name one)? A Request's
    /// `engine = I2cEngine::dma` on a host where this is false is answered
    /// i2c_rejected by start(); a program that means to ask for the
    /// engines may static_assert it instead.
    static constexpr bool has_dma = has_engines;

    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (util/i2c_bus.hpp, i2c_address_in_range), any other
        /// answered i2c_rejected by start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START, LENT until the reply lands (may be
        /// null if tx_len == 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START+R land; LENT
        /// until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cSpeed speed = I2cSpeed::standard_100k;
        /// Which mechanism moves the data phases (util/i2c_bus.hpp): the
        /// vectors by default, the engines at any length when the program
        /// names `dma`; `dma` on a host with no engines bound is answered
        /// i2c_rejected with nothing on the wire. The byte sits in the
        /// padding after `speed`: the Request is 28 bytes with it and
        /// without it.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 28u,
                  "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------------

    /**
     * Bring the instance up as a bus host. `clock` is the app's Clock tag,
     * and the rate this chapter's three timing registers divide is THE
     * INSTANCE'S OWN APB1 CLOCK, never SYSCLK. Both speeds are solved here
     * and at commit(); one the clock cannot produce is marked unreachable
     * (speed_ok()) and a Request naming it is answered i2c_rejected. False
     * when not even standard_100k is legal - which is every APB1 clock
     * below 2 MHz (27.6.2).
     */
    template <typename Clock>
    static bool init(Clock clock, const I2cHostConfig& cfg = {}) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it "
                      "among its Users: its timing table would go stale on a clock change");
        wait_ = &delay_bound<Clock>;                 // unstick()'s half bits, on this clock's own record
        fall_per_us_ = delay_fall_per_us<Clock>();   // poll_for_us()'s floor through a crystal's fall
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        cfg_ = cfg;
        (void)CycleCounter::init();   // start()'s two bounds (wait_for_us())
        S::bus_clock(true);
        S::reset();
        solve_pclk(apb_hz(clock, S::on_apb2), clock_hz(clock));
        if (!valid_[0]) {
            return false;
        }
        // THE PADS GO OVER BEFORE ANYTHING IS CONFIGURED, and BUSY is the
        // reason. That flag is not a stored bit: it is set "on detection of
        // SDA or SCL low" and cleared only "on detection of a Stop
        // condition" (27.6.7) - and the level it watches is the
        // PERIPHERAL'S input, which reads LOW while the pad is not in its
        // alternate function. A block configured before its pads therefore
        // comes up BUSY over an idle wire, no STOP is ever going to arrive
        // to clear it, and 27.3.3's START - which waits for BUSY to fall -
        // never leaves. So: the pads first, then the software reset below
        // takes the state machine and BUSY with the lines already real.
        // OPEN DRAIN is the definition of the bus: the pull-ups own the
        // idle level (an internal one is far too weak for an I2C edge), and
        // a released alternate-function output drives nothing, so handing
        // the pads to a disabled peripheral cannot disturb the wire.
        claim_pads();
        applied_ = I2cSpeed::standard_100k;
        S::software_reset();
        write_row(I2cSpeed::standard_100k);
        (void)S::filter(cfg_.filter);   // refused where the part has no FLTR
        S::enable();
        S::ack(false);
        if constexpr (has_engines) {
            // BOTH AT HIGH (DmaPriority's rule): the host does not overrun.
            // A byte its transmit stream has not written leaves TxE up and
            // BTF rises, "stretching SCL low" until DR is written; a byte
            // its receive stream has not taken does the same until DR is
            // read (RM0090 27.3.3), so a late stream slows the bus and
            // loses no byte of the request (a read of three or more late across its last two
            // clocks more off the target, docs/stm32f4/i2c.md). A read of one has no next byte to hold: its wire ends
            // by itself and the answer follows when the stream is served, or the
            // arbiter's timeout answers for one never served (docs/stm32f4/i2c.md).
            TxEngine::arm(S::data_address(), DmaPriority::high);
            RxEngine::arm(S::data_address(), DmaPriority::high);
        }
        t_.status = i2c_ok;
        t_.phase = Phase::idle;
        // The error vector on, the event vector OFF until a tenure starts
        // (isr()'s comment says why).
        S::control2(t_.freq, idle_enables);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return true;
    }

    /// The core clock changed (a DynamicClock's commit): both rows solved
    /// again and the applied one rewritten. `hz` is SYSCLK, as every other
    /// task's commit takes it, and the APB1 rate is DERIVED from it
    /// (`apb_hz_at`, clock.hpp's one statement of the prescaler rule),
    /// never read back from the RCC. MEASURED the other way round: read
    /// back while the RCC still held the rate being left, a switch from 180
    /// to 48 MHz solved for 12 MHz of APB1 where 24 ran, and the bus went
    /// 1.9 times the rate asked. THE BUS MUST BE IDLE.
    /// The ClockUser trio (util/clock.hpp): serves() is true for every
    /// rate (a speed the new rate cannot make is refused per request
    /// afterwards); prepare() answers busy while a transfer is in flight
    /// on an engine and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; commit() is the body
    /// below, after the switch, and fail_over() the forced commit after a
    /// crystal's failure, which ends a transfer it finds. A host that does
    /// not hold the block (holds_block(): never brought up, released, or
    /// the instance an I2cClient's) is not running: prepare() answers ready,
    /// and commit() and fail_over() touch neither the block nor a figure,
    /// so a clock that lists both roles of one instance re-times only the
    /// one running.
    static constexpr bool serves(uint32_t) { return true; }
    /// Busy too while a STOP the tenure asked for is still to leave: CR1's
    /// STOP stands until the hardware has sent it (27.6.1), and commit()
    /// clears PE, which would cut it.
    static ClockReady prepare(uint32_t) {
        if (!holds_block()) {
            return ClockReady::ready;
        }
        return t_.phase != Phase::idle || S::stopping() ? ClockReady::busy : ClockReady::ready;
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
            cut = t_.phase != Phase::idle;
            if (cut) {
                // The event, buffer and error vectors down with the
                // claim, in one CR2 store: a flag the cut transfer
                // leaves standing (SB, BTF, TxE, RxNE) would otherwise
                // enter the vector before recover() disables the lines.
                t_.phase = Phase::idle;
                S::control2(t_.freq, 0u);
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
        if (!holds_block()) {
            return;
        }
        const uint32_t pclk = apb_hz_at(hz, S::on_apb2);
        const bool was_enabled = S::enabled();
        solve_pclk(pclk, hz);
        if (was_enabled && valid_[static_cast<uint8_t>(applied_)]) {
            // FREQ follows only with the row written: at a rate with no row
            // the register keeps the old value, and the copy every
            // control2() writes back keeps it too (docs/design/clock.md,
            // "A rate the driver cannot make is refused before the switch").
            write_row(applied_);
            S::enable();
        }
    }

    static bool speed_ok(I2cSpeed s) { return valid_[static_cast<uint8_t>(s)]; }
    static I2cTiming timing_of(I2cSpeed s) { return table_[static_cast<uint8_t>(s)]; }
    static uint32_t scl_hz(I2cSpeed s) {
        return i2c_scl_hz(pclk_hz_, table_[static_cast<uint8_t>(s)]);
    }
    /// The rate FREQ states and CCR divides: this instance's APB1 clock.
    static uint32_t reference_hz() { return pclk_hz_; }
    /// The largest digital filter table 122 allows at the clock in force.
    static uint8_t digital_filter_max(I2cSpeed s) { return i2c_digital_filter_max(pclk_hz_, s); }
    /// ES0206 2.10.4: whether a repeated START at this speed sits in the
    /// window where its setup time can be violated.
    static bool repeated_start_setup_at_risk(I2cSpeed s) {
        return i2c_repeated_start_at_risk(s, scl_hz(s));
    }
    /// How many BUS ERRORS this driver has seen and NOT acted on - every
    /// one of them, since a controller's tenure is never ended by one
    /// (27.3.4) and ES0206 2.10.1 says one can be raised where there was
    /// none. The count is what makes the difference visible at all.
    static uint32_t spurious_bus_errors() { return spurious_berr_; }
    static void clear_spurious_bus_errors() { spurious_berr_ = 0; }

    // ---- the transfer ---------------------------------------------------------------

    /// Begin a tenure (I2cBus calls it from main context). False whenever
    /// the wire moves: the tenure completes on the event vector and a
    /// TransferDone{status()} follows. True when nothing of it moves, with
    /// no vector to follow: i2c_rejected through status() for a speed the
    /// clock cannot produce, an address outside 0x08..0x77
    /// (i2c_address_in_range), or `engine = I2cEngine::dma` on a host with
    /// no engines bound; i2c_timeout for a STOP still standing when the
    /// drain below runs out; i2c_bus_busy or i2c_line_held for a bus not
    /// free for a START (BUSY still standing after bus_free_us, judged by
    /// the lines in wait_bus_free(); a line read low with BUSY clear), both
    /// before anything is written. The I2cHost contract is
    /// docs/design/i2c-bus.md.
    ///
    /// One tenure at a time: nothing here checks that the previous one has
    /// completed, the arbiter serializes. The Request's buffers stay lent
    /// until the completion. Waits in the caller, bounded (the STOP drain
    /// and the BUSY wait below).
    static bool start(const Request& r) {
        // One compare refuses both an engine this host has not got (`dma`
        // with no engines bound) and a value outside the enumeration.
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) ||
            static_cast<uint8_t>(r.engine) > engine_last) {
            t_.status = i2c_rejected;
            t_.phase = Phase::idle;
            return true;
        }
        // The fields a tenure walks, and nothing else of the Request: the
        // reply is the arbiter's, and a pointer and a count are what the
        // handlers advance.
        t_.addr = r.addr;
        t_.tx = r.tx.get();
        t_.tx_left = r.tx_len;
        t_.rx = r.rx.get();
        t_.rx_len = r.rx_len;
        t_.rx_left = r.rx_len;
        t_.dma = r.engine == I2cEngine::dma;   // never true here on an engineless host
        t_.tx_dma = false;
        t_.rx_dma = false;
        t_.status = i2c_ok;
        t_.phase = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        // The last tenure's STOP may still be on its way out: STOP stands
        // in CR1 until the condition is on the wire - about a bit period
        // after the completion edge, which comes when the STOP is
        // REQUESTED, and longer when a client stretches the clock after the
        // last acknowledge. 27.6.1 forbids any CR1 write while STOP stands
        // - a second STOP request otherwise - and no event marks a
        // controller's own STOP leaving (STOPF is the target half's), so
        // this block cannot queue the START behind it: it is waited for
        // here, before anything writes CR1, a speed change's PE cycle
        // included, BOUNDED IN TIME (stop_drain_us). A clock held past the
        // bound ends the wait: the requester is answered here, i2c_timeout,
        // CR1 untouched, so the STOP still goes out when the client lets go
        // and the next request finds it gone. What the wait costs a tenure
        // started at once is docs/stm32f4/i2c.md's figure.
        if (!wait_for_us([] { return !S::stopping(); }, stop_drain_us)) {
            t_.status = i2c_timeout;
            t_.phase = Phase::idle;
            return true;
        }
        // SR1 is read before SR2 and the CR1 store below: a STOPF or an
        // ADDR the target half raised while the event vector was off
        // between tenures is cleared by those two accesses - the chapter's
        // own sequences (27.6.6, 27.6.7) - instead of entering the vector
        // under the START.
        //
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held). BUSY clears a moment after our STOP is seen, so it
        // is given bus_free_us; standing past that it is judged by the lines
        // (wait_bus_free()), and 27.3.3's START, which waits for it to fall,
        // is never set into it. BUSY clear, both pads must read high (IDR,
        // the pads left in their function), i2c_line_held otherwise: the
        // line fallen in the instant BUSY has not yet followed. Nothing is
        // written either way; a free bus costs the BUSY load and one pad load.
        (void)S::status1();
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = wait_bus_free();
            if (wire != i2c_ok) {
                t_.status = wire;
                t_.phase = Phase::idle;
                return true;
            }
        }
        apply(r.speed);
        // The event vector on, the buffer vector and the DMA requests off:
        // one store. Then ACK and POS down and START up: one
        // read-modify-write.
        S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN);
        I2C_TypeDef& reg = S::regs();
        reg.CR1 = (reg.CR1 & ~(I2C_CR1_ACK | I2C_CR1_POS)) | I2C_CR1_START;
        return false;
    }

    /// The engine's completion status, for the TransferDone payload.
    static uint8_t status() { return t_.status; }

    /// Both lines read high at their pads (IDR, whoever drives them): one
    /// load when the two share a port. start() asks it before a START;
    /// a program may ask it from any context.
    static bool lines_high() { return line_bits() == line_bits_high; }

    /// How many times start() has reset a BUSY standing over an idle wire
    /// (wait_bus_free()): a count, what a suite prints to say whether the
    /// case was reached.
    static uint16_t unwedges() { return unwedged_; }

    /**
     * The EVENT vector's body - call from the instance's I2Cn_EV handler.
     * Returns true when the tenure just completed: the edge the app's glue
     * posts TransferDone on.
     *
     * THE EVENT VECTOR IS ON FROM start() TO THE COMPLETION AND OFF
     * BETWEEN TENURES. Its flags are levels, and the two that end a tenure
     * stand after it: BTF until the STOP requested at EV8_2 is on the wire
     * ("TxE and BTF are cleared by hardware by the stop condition",
     * figure 243), which on a vector left on re-entered the handler
     * without end - twenty entries a write tenure at 100 kHz, measured,
     * the thread starved for a bit period. finish() takes ITEVTEN down
     * with the buffer vector and the DMA requests in one CR2 store, and
     * start() raises it.
     *
     * A PHASE ON THE STREAMS RUNS WITH IT DOWN, from the entry that clears
     * ADDR to the stream's completion, which ends a read and raises it for
     * a write's last BTF. A stream that falls a byte behind leaves BTF up
     * until it is served, so with the vector on, a load that starved the
     * stream re-entered this handler for as long as it stood: a read
     * on the Nucleo-F446RE held the core here for good, the thread that
     * could lift the load never running again, and a write of eight took
     * BTF for its end and answered i2c_ok with four bytes on the wire
     * (docs/stm32f4/i2c.md).
     *
     * An address phase that finds no ADDR leaves the switch for
     * unserved(), which ends the tenure when ADD10, SB or BTF stands there
     * instead (address_strays) - a level that phase could otherwise
     * re-enter on for ever.
     */
    [[gnu::always_inline]] static bool isr() {
        const uint32_t s1 = S::status1();
        // STOPF is the TARGET half's flag - a STOP seen after a START this
        // host did not issue: another controller's, or the one unstick()
        // makes by hand - and left standing it re-enters this vector. Its
        // sequence ends in a CR1 write, which must not happen while START
        // or STOP stands (27.6.1), so it waits for them to leave.
        if ((s1 & I2cFlag::stop) != 0u && !S::starting() && !S::stopping()) {
            S::clear_stopf();
        }
        switch (t_.phase) {
            case Phase::idle:
                // Nothing in flight: an ADDR here is the target half's too,
                // and its sequence (SR1 read above, then SR2) writes
                // nothing. Whatever brought the vector here, the vector is
                // a tenure's and none is open: the event and buffer
                // enables go down to their rest (one CR2 store), since SB,
                // BTF, TxE and RxNE clear only by data-register accesses no
                // idle bus may make, and a level left armed re-enters for
                // ever.
                if ((s1 & I2cFlag::address) != 0u) {
                    (void)S::status2();
                }
                S::control2(t_.freq, idle_enables);
                return false;

            case Phase::start_tx:
                // EV5: SR1 read above, then the address into DR clears SB.
                if ((s1 & I2cFlag::start_bit) == 0u) {
                    return false;
                }
                S::data(static_cast<uint8_t>(t_.addr << 1));
                t_.phase = Phase::addr_tx;
                return false;

            case Phase::start_rx:
            case Phase::restart:
            case Phase::refused:
                if ((s1 & I2cFlag::start_bit) == 0u) {
                    return false;
                }
                if (t_.phase == Phase::refused ||
                    (t_.phase == Phase::restart && (s1 & I2cFlag::ack_failure) != 0u)) {
                    return close_refused();
                }
                launch_rx();
                prime_receive();
                S::data(static_cast<uint8_t>((t_.addr << 1) | 1u));
                t_.phase = Phase::addr_rx;
                return false;

            case Phase::addr_tx:
                if ((s1 & I2cFlag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                if (t_.tx_left == 0u) {
                    // The probe: acknowledged, and that was the question.
                    // SR1 was read above, so SR2 alone clears ADDR.
                    (void)S::status2();
                    S::stop();
                    return finish(i2c_ok);
                }
                if constexpr (has_engines) {
                    // The stream started first, DMAEN after it, both
                    // before the ADDR flag is cleared (24.3.8).
                    if (t_.dma) {
                        TxEngine::mark_busy();
                        (void)TxEngine::start_claimed(
                            std::span<const uint8_t>(t_.tx, t_.tx_left));
                        t_.tx_dma = true;
                        S::control2(t_.freq, idle_enables | I2C_CR2_DMAEN);
                        (void)S::status2();
                        t_.phase = Phase::tx_dma;
                        return false;
                    }
                }
                (void)S::status2();   // ADDR cleared: EV8_1 follows
                return first_bytes();

            case Phase::tx:
                return transmit_step(s1);

            case Phase::tx_dma:
                return transmit_dma_step(s1);

            case Phase::addr_rx:
                if ((s1 & I2cFlag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                return begin_receive();

            case Phase::rx:
                return receive_step(s1);

            case Phase::rx_dma:
                return false;   // dma_isr() ends it

            case Phase::closing:
                // The void write's address acknowledged: ADDR cleared (SR1
                // read above, then SR2), and the STOP requested behind it
                // goes out.
                if ((s1 & I2cFlag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                (void)S::status2();
                return finish(i2c_nack_data);
        }
        return unserved(s1);
    }

    /**
     * The ERROR vector's body - call from the instance's I2Cn_ER handler.
     * True when the tenure just completed.
     *
     * A NACK ends the tenure with i2c_nack_addr or i2c_nack_data by the
     * phase it landed in, and the STOP is ours to send (27.3.4). Lost
     * arbitration ends it with the hardware having released the bus. A BUS
     * ERROR does NOT end it: 27.3.4 says a controller's transfer is
     * unaffected by one, and ES0206 2.10.1 says one can be raised where
     * there was none - so the flag is cleared, counted and the tenure runs
     * on. Anything else (an overrun, a PEC error, an SMBus timeout or
     * alert) ends it as a bus error, because none of them can arise in a
     * plain I2C controller tenure.
     */
    [[gnu::always_inline]] static bool error_isr() {
        const uint32_t s1 = S::status1();
        const uint32_t errs = s1 & I2cFlag::errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if ((errs & I2cFlag::bus_error) != 0u) {
            spurious_berr_ = spurious_berr_ + 1u;
        }
        if (t_.phase == Phase::idle) {
            return false;
        }
        if ((errs & I2cFlag::ack_failure) != 0u && t_.phase == Phase::restart) {
            // The LAST WRITTEN byte refused, its repeated START already
            // requested (request_restart()): the NACK is the byte's, and
            // NOTHING IS WRITTEN HERE. START stands, and 27.6.1 forbids any
            // CR1 access until the hardware clears it - "a risk of setting a
            // second STOP, START or PEC request" - while 27.3.4 lets a
            // NACKed controller answer with a repeated START: the Sr the
            // controller generates is waited for, and its SB closes the
            // tenure (close_refused()).
            t_.phase = Phase::refused;
            return false;
        }
        if ((errs & I2cFlag::ack_failure) != 0u && t_.phase == Phase::closing) {
            // The void write's address refused too: its STOP is requested.
            return finish(i2c_nack_data);
        }
        if ((errs & I2cFlag::ack_failure) != 0u) {
            const bool on_address = t_.phase == Phase::addr_tx || t_.phase == Phase::addr_rx ||
                                    t_.phase == Phase::start_tx || t_.phase == Phase::start_rx;
            S::stop();   // 27.3.4: a controller that is NACKed sends the STOP
            if constexpr (has_engines) {
                put_engines_away();
            }
            return finish(on_address ? i2c_nack_addr : i2c_nack_data);
        }
        if ((errs & I2cFlag::arbitration_lost) != 0u) {
            if constexpr (has_engines) {
                put_engines_away();
            }
            return finish(i2c_arb_lost);   // the hardware released the bus already
        }
        if ((errs & ~(I2cFlag::bus_error)) != 0u) {
            S::stop();
            if constexpr (has_engines) {
                put_engines_away();
            }
            return finish(i2c_bus_error);
        }
        return false;   // a bus error alone: counted, and the tenure runs on
    }

    /// The DMA streams' interrupt body - call from BOTH streams' vectors
    /// (one vector per stream on this family, shared with nothing). The
    /// receive block completing ends a read phase (the STOP after it), and
    /// nothing else answers one short of an error: every byte is in memory
    /// when this says so (a transfer's store comes before its count, RM0390
    /// 9.3.3, and the count's zero raises the flag), a late stream stretches
    /// the bus or, on a read of one, finishes behind the wire, and a late
    /// entry here holds the bus with no further byte clocked
    /// (docs/stm32f4/i2c.md, "A read under `dma` ends on its stream"). The
    /// transmit block completing is 27.3.8's EOT: the DMA requests go off
    /// and the event vector waits for BTF (a plain write's end) or, with a
    /// read half to follow, the buffer vector for the TxE that says the
    /// last byte went into the shifter - where the repeated START is
    /// requested. A transfer error ends the tenure with i2c_dma_fault.
    /// True when the tenure just completed.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            // An error with no tenure in flight is not this host's to end:
            // a STOP requested then would stand until a tenure's STOP, and
            // start() would wait it out (27.6.1).
            if ((tx & TxEngine::flag_error) != 0u && t_.phase != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((tx & TxEngine::flag_complete) != 0u) {
                (void)TxEngine::complete();
                if (t_.phase == Phase::tx_dma) {
                    S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN |
                                           (t_.rx_len != 0u ? I2C_CR2_ITBUFEN : 0u));
                }
            }
            const uint8_t rx = RxEngine::service();
            if ((rx & RxEngine::flag_error) != 0u && t_.phase != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((rx & RxEngine::flag_complete) != 0u && t_.phase == Phase::rx_dma) {
                // A one-byte read's STOP was requested at ADDR's clear
                // (begin_receive()), and CR1 takes no second store while
                // it stands (24.6.1); a longer run's is requested here.
                if (t_.rx_len != 1u) {
                    S::stop();
                }
                return finish(i2c_ok);   // and the DMA requests off with the vectors
            }
        }
        return false;
    }

    /// The classic bus unstick: nine SCL pulses and a STOP, by hand,
    /// open-drain, with the pads reclaimed from the peripheral for the
    /// duration. RECOVER() FIXES THE PERIPHERAL, THIS FIXES THE WIRE.
    /// Returns the pulses it took a stuck client to release SDA (0 = the
    /// wire was never stuck), i2c_unstick_clock_held when SCL read low
    /// before a pulse or at a release (no STOP), i2c_unstick_short (0xFF) when
    /// nine pulses and a STOP left SDA low - a short, not a client - or
    /// i2c_unstick_untimed when a half bit could not be timed
    /// (util/i2c_bus.hpp). A healthy wire is left alone.
    ///
    /// THE HALF BIT IS delay_us(clock, 5) on the clock init() bound
    /// (half_bit()), the wait that starts again when a crystal's failure or a
    /// preempting round moves the rate under it; a half bit the wait refuses -
    /// SysTick not running, the rate not settled - is answered, not spent as
    /// a pulse of no length: judged before the pads move, the answer is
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
        SclPin::output(true, {.open_drain = true, .speed = PinSpeed::very_high});
        SdaPin::output(true, {.open_drain = true, .speed = PinSpeed::very_high});
        const uint8_t answer = unstick_wire();
        claim_pads();
        S::clear_errors(I2cFlag::errors);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return answer;
    }

    /// Put the ENGINE back where start() is legal - the verb a timed
    /// I2cBus calls on a tenure that never answered: the engines put away,
    /// SWRST pulsed (the chapter's own verb for a controller stuck BUSY,
    /// and ES0206 2.10.3's workaround for a START that will not come out),
    /// the timing and the filters rewritten, PE back. The WIRE stays the
    /// application's (unstick()).
    static bool recover() {
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        t_.phase = Phase::idle;   // before the streams stop: DmaStream::stop()'s order
        if constexpr (has_engines) {
            put_engines_away();
        }
        S::software_reset();
        write_row(applied_);
        (void)S::filter(cfg_.filter);
        S::enable();
        S::ack(false);
        S::control2(t_.freq, idle_enables);   // the event vector waits for start()
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return true;
    }

    /// Give the instance back: the streams stopped, the two interrupt lines
    /// off, the block disabled and its bus clock gated, the pads released
    /// (analog, no pull). Main context. It first waits, bounded by
    /// stop_drain_us as start() is, for the STOP the last tenure requested to
    /// reach the wire: a tenure is reported complete with its STOP still to
    /// go, and a clock gated or pads given back before the condition is out
    /// leave the far end no STOP (docs/stm32f4/i2c.md, "A tenure completes
    /// before its STOP is on the wire"). When the bound runs out - a client
    /// holding SCL low that long - the block is disabled anyway, against
    /// 27.6.1's two notes (no CR1 write while STOP stands, PE not cleared
    /// before a controller's communication ends), and that STOP never goes
    /// out; nothing reports it. A tenure still in flight is dropped before
    /// the streams stop - the two lines off, the phase idle - so no vector
    /// reports it.
    static void release() {
        (void)wait_for_us([] { return !S::stopping(); }, stop_drain_us);
        // Dropped first (DmaStream::stop()'s order): a stream's completion
        // that raced the stop then finds no tenure in its phase.
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        t_.phase = Phase::idle;
        if constexpr (has_engines) {
            TxEngine::stop();
            RxEngine::stop();
        }
        S::disable();
        // NO RESET PULSE HERE (docs/design/dma.md, the release contract): on
        // this family a raised request is held through a gated clock while
        // its enable stands - an abandoned tenure leaves DMAEN so - and a
        // stream on its cell would take a stray item (docs/stm32f4/dma.md,
        // "A released requester"); init() starts from the reset line, which
        // takes it away before the streams are armed again.
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
        if constexpr (pins.smba.valid()) {
            SmbaPin::release();
        }
    }

    /// Hand the SMBA pad to the peripheral - only for a program that has
    /// put the resource in SMBus mode. The task's own tenures never use it.
    static void claim_smba_pad(bool on) {
        if constexpr (pins.smba.valid()) {
            if (on) {
                SmbaPin::function(pins.smba.function,
                                  {.open_drain = true, .speed = PinSpeed::very_high});
            } else {
                SmbaPin::release();
            }
        } else {
            (void)on;
        }
    }

private:
    /// `restart`: the repeated START requested behind the last written
    /// byte, SB not yet seen - the phase in which a NACK is that byte's.
    /// `refused`: that NACK taken, the Sr still coming; `closing`: the void
    /// write that ends a refused tenure, its address out and its STOP
    /// requested (close_refused()).
    enum class Phase : uint8_t {
        idle, start_tx, start_rx, restart, refused, closing, addr_tx, addr_rx, tx, tx_dma, rx,
        rx_dma,
    };

    static_assert([] {
        if constexpr (TxEngine::present) {
            return std::is_same_v<typename TxEngine::element, uint8_t> &&
                   std::is_same_v<typename RxEngine::element, uint8_t>;
        } else {
            return true;
        }
    }(), "brio I2cHost: the DMA engines must carry uint8_t elements - this data register is "
         "one byte wide");

    /// What CR2 holds between tenures besides FREQ: the error vector
    /// alone. A tenure adds the event vector, and inside it the buffer
    /// vector or the DMA requests (control2(), one store each time).
    static constexpr uint32_t idle_enables = I2C_CR2_ITERREN;

    /// The last I2cEngine value this host takes: `dma` where engines are
    /// bound, `interrupt` where not, so that start()'s one compare refuses
    /// `dma` on an engineless host and anything past the enumeration.
    static constexpr uint8_t engine_last =
        static_cast<uint8_t>(has_engines ? I2cEngine::dma : I2cEngine::interrupt);

    /// How many SR1 reads the entry that cleared ADDR spends waiting for
    /// TxE before it leaves the byte to the buffer vector: about ten APB1
    /// reads, several times the 17 to 20 cycles measured.
    static constexpr uint8_t txe_polls = 10;

    /// The block is this host's: its bus clock open (init() opens it,
    /// release() closes it) and no target configured in it
    /// (I2c<n>::holds_target(): no own address, no ENDUAL, no ENGC). Every
    /// bit a controller sets - PE, FREQ, CCR, TRISE, ACK, the interrupt
    /// enables - a target sets too, so the host is told by what it leaves
    /// at their reset value of zero (27.6.1, 27.6.3, 27.6.4): init() starts
    /// from the RCC's reset line and writes none of the three, and an
    /// I2cClient of the same instance always writes OAR1's bit 14. A
    /// program that makes a host's block addressable by hand through the
    /// resource is taken for a target and not re-timed: it re-runs init()
    /// after a round.
    static bool holds_block() { return S::bus_clock() && !S::holds_target(); }

    static void claim_pads() {
        SclPin::function(pins.scl.function, {.open_drain = true, .speed = PinSpeed::very_high});
        SdaPin::function(pins.sda.function, {.open_drain = true, .speed = PinSpeed::very_high});
    }

    /// The tenure is over: the status, the phase, and CR2 back to the
    /// error vector alone - the event and buffer vectors and the DMA
    /// requests down in one store, so no flag a STOP or a repeated START
    /// leaves standing re-enters the vector.
    [[gnu::always_inline]] static bool finish(uint8_t st) {
        t_.status = st;
        t_.phase = Phase::idle;
        S::control2(t_.freq, idle_enables);
        return true;
    }

    /**
     * The event flags the address phases (addr_tx, addr_rx, closing) do
     * not serve. Under ITEVTEN alone - ITBUFEN is down from the START to
     * the ADDR, so TxE and RxNE do not interrupt there, and 27.6.6 says
     * neither is set during the address phase - the event vector is
     * entered by SB, ADDR, ADD10, STOPF and BTF (27.4, table 124). STOPF
     * is the target half's and is cleared above every phase; ADDR is the
     * answer the phase waits for. That leaves three: ADD10 (below), SB,
     * which the address store cleared before the phase began, and BTF,
     * which needs a data byte and none has moved. Any of them standing
     * here is a level this phase cannot clear, and on a vector left
     * waiting for ADDR it would re-enter the handler without end.
     */
    static constexpr uint32_t address_strays =
        I2cFlag::header10 | I2cFlag::start_bit | I2cFlag::byte_finished;

    /**
     * An entry of an address phase (addr_tx, addr_rx, closing) that found
     * no ADDR comes here, below isr()'s switch and out of line. Nothing of
     * address_strays standing is an entry to ignore, as it always was;
     * anything of it ends the tenure: i2c_bus_error, the STOP requested,
     * and the event, buffer and DMA enables down in finish()'s one CR2
     * store. The one engine block an address phase can hold is a read's,
     * started at its SB (launch_rx()) - a write's starts at its ADDR, and
     * has completed before the repeated START that leads to addr_rx - and
     * put_engines_away() takes it back.
     *
     * THE CASE IT EXISTS FOR IS ADD10. This machine has no addressing
     * mode of its own as a controller: the byte written at SB decides,
     * and one of the form 1111 0xx0 is sent as a 10-bit header - ADD10
     * where a 7-bit address raises ADDR, with the controller holding SCL
     * low until the second address byte is written (27.3.3, "Target
     * address transmission"; 27.6.6 ADD10, "not set after a NACK
     * reception": the header was acknowledged). That is a 7-bit address
     * of 0x78 to 0x7B. start() refuses those before the wire
     * (i2c_address_in_range), so this branch is the engine's own
     * guarantee and not the contract: whatever stands in the address
     * phase, the vector ends the tenure instead of spinning on it. The
     * STOP goes out at once - "after the current byte transfer or after
     * the current Start condition is sent" (27.6.1), and the header's
     * transfer is over.
     *
     * THE STOP DOES NOT CLEAR ADD10, and a DR store after it does, with
     * nothing on the wire. 27.6.6 clears the flag with an SR1 read (this
     * entry's first access) followed by a DR write, or with PE low.
     * Measured on the STM32F446RE, a peer acknowledging 0x7A: with the
     * STOP alone the flag stood on, and the next tenure's START never
     * came out (SR2 0: neither MSL nor BUSY) while its event vector
     * re-entered on ADD10 until the per-bus timeout's recover(); with the
     * STOP requested FIRST and the store behind it, ADD10 read 0 after,
     * the peer took no byte and saw one STOP, and the next tenures were
     * sound - every shape at both speeds. The stored byte stays in DR,
     * and the next tenure's address replaces it at SB.
     *
     * Out of line and cold, it costs a tenure's path nothing: in the
     * release listing every address phase's test of ADDR is the two
     * instructions it was, and the call is made only from an address-phase
     * entry that found no ADDR (docs/stm32f4/i2c.md, the cost).
     */
    [[gnu::noinline, gnu::cold]] static bool unserved(uint32_t s1) {
        if ((s1 & address_strays) == 0u) {
            return false;   // nothing standing: an entry the address phase ignores
        }
        S::stop();
        S::data(0x00);   // after the STOP request, never before: ADD10's clear
        if constexpr (has_engines) {
            put_engines_away();
        }
        return finish(i2c_bus_error);
    }

    /// TxE within a bound of SR1 reads.
    [[gnu::always_inline]] static bool txe_soon() {
        for (uint8_t i = 0; i < txe_polls; ++i) {
            if (S::flag(I2cFlag::tx_empty)) {
                return true;
            }
        }
        return false;
    }

    /// The repeated START of a write-then-read, requested while the last
    /// written byte is in the shifter: "setting the START bit causes the
    /// interface to generate a ReStart condition at the end of the current
    /// byte transfer" (27.3.3) - the peripheral turns the bus around with
    /// no stretch of its own. And a DUMMY BYTE stored into DR right after
    /// the request keeps TxE and BTF DOWN until SB: with the data register
    /// empty, BTF rises at the end of that byte and stands until the Sr
    /// is out - 2950 cycles at 100 kHz, 700 at 400, measured - and a level
    /// on the event vector re-enters it all that while (twenty entries a
    /// tenure at 100 kHz, measured). With the dummy in DR the byte ends,
    /// the Sr follows with exactly the index's nine clocks and its own one
    /// on the wire, SB comes at the same moment, and the address stored at
    /// SB replaces the dummy: the device reads the register asked for
    /// (measured; ST's library clears the same two flags with a store into
    /// DR, I2C_Flush_DR). `shifting` false is a TxE served after its
    /// byte's end, BTF already up: the Sr then leaves at once and no
    /// dummy is stored.
    [[gnu::always_inline]] static void request_restart(bool shifting) {
        S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN);
        t_.phase = Phase::restart;
        S::start();
        if (shifting) {
            S::data(0x00);
        }
    }

    /// EV5 of the Sr behind a refused last byte: the address with the
    /// WRITE bit into DR - which clears SB and takes the dummy's place - and
    /// STOP requested behind it, "after the current byte transfer" (27.6.1;
    /// START is down here, the hardware having cleared it as the Sr went
    /// out), so the wire carries a void write and the controller is left
    /// as a plain write leaves it. AF is cleared here too, for the case in
    /// which this vector saw it first.
    [[gnu::always_inline]] static bool close_refused() {
        S::clear_errors(I2cFlag::ack_failure);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        t_.phase = Phase::closing;
        return false;
    }

    /**
     * EV8_1, in the entry that cleared ADDR. TxE rises 17 cycles after the
     * clear and again 20 cycles after the first byte's store, as that byte
     * moves into the shifter (measured), so the data register and the
     * shifter take the first TWO bytes here with no interrupt for either,
     * and a one-byte index before a read has its repeated START requested
     * here too. What follows comes on TxE - one entry a byte, the
     * silicon's, the data register being one byte deep.
     */
    [[gnu::always_inline]] static bool first_bytes() {
        t_.phase = Phase::tx;
        if (!txe_soon()) {
            // Not seen in the bound: the buffer vector takes the byte.
            S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN);
            return false;
        }
        S::data(*t_.tx++);
        --t_.tx_left;
        if (t_.tx_left != 0u) {
            if (txe_soon()) {
                S::data(*t_.tx++);
                --t_.tx_left;
            }
        } else if (t_.rx_len != 0u && txe_soon()) {
            request_restart(true);
            return false;
        }
        if (t_.tx_left != 0u || t_.rx_len != 0u) {
            // TxE: the next byte, or the repeated START behind the last.
            S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN);
        }
        // Otherwise every byte is in and BTF (the event vector) ends it.
        return false;
    }

    /// EV8 on the buffer vector, and EV8_2 on the event vector.
    [[gnu::always_inline]] static bool transmit_step(uint32_t s1) {
        if ((s1 & I2cFlag::tx_empty) == 0u) {
            return false;   // BTF implies TxE
        }
        if (t_.tx_left != 0u) {
            S::data(*t_.tx++);
            --t_.tx_left;
            if (t_.tx_left == 0u && t_.rx_len == 0u) {
                // BTF carries the end.
                S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN);
            }
            return false;
        }
        if (t_.rx_len != 0u) {
            // The last byte is in the shifter - or, a TxE served after its
            // byte's end, out with BTF up.
            request_restart((s1 & I2cFlag::byte_finished) == 0u);
            return false;
        }
        if ((s1 & I2cFlag::byte_finished) != 0u) {
            S::stop();   // EV8_2
            return finish(i2c_ok);
        }
        return false;
    }

    /// The engine's write phase on the event vector: BTF, which proves the
    /// block's end as well as the last byte's, or - with a read half to
    /// follow, the buffer vector armed by the block's completion - the
    /// TxE of the last byte in the shifter.
    [[gnu::always_inline]] static bool transmit_dma_step(uint32_t s1) {
        if constexpr (has_engines) {
            if ((s1 & I2cFlag::tx_empty) == 0u) {
                return false;
            }
            const bool finished = (s1 & I2cFlag::byte_finished) != 0u;
            if (!finished && TxEngine::busy()) {
                return false;
            }
            (void)TxEngine::complete();
            if (t_.rx_len != 0u) {
                request_restart(!finished);
                return false;
            }
            if (finished) {
                S::stop();
                return finish(i2c_ok);
            }
        } else {
            (void)s1;
        }
        return false;
    }

    /// The ACK/POS arrangement the read phase's length wants, set BEFORE
    /// the address goes out (27.3.3's receive procedures), in one CR1
    /// read-modify-write (START is down: SB is what brought us here).
    [[gnu::always_inline]] static void prime_receive() {
        uint32_t bits = t_.rx_len != 1u ? I2C_CR1_ACK : 0u;
        if (t_.rx_len == 2u) {
            bits |= I2C_CR1_POS;
        }
        I2C_TypeDef& reg = S::regs();
        reg.CR1 = (reg.CR1 & ~(I2C_CR1_ACK | I2C_CR1_POS)) | bits;
    }

    /// EV6 on a read: the procedure by count. SR1 was read by the entry,
    /// so SR2 alone clears ADDR.
    [[gnu::always_inline]] static bool begin_receive() {
        if constexpr (has_engines) {
            if (dma_serves_rx()) {
                // The stream is running since the SB (launch_rx()); DMAEN
                // before ADDR's clear (24.3.8). LAST makes the block NACK
                // the run's last byte, and 24.3.8 gives it to runs of two
                // or more, here of three or more (launch_rx() says why
                // two is not on a stream); a run of one had ACK cleared at its SB
                // (prime_receive()) and takes 24.3.8's own sequence: the
                // STOP programmed after ADDR's clear.
                const uint32_t last = t_.rx_len != 1u ? I2C_CR2_LAST : 0u;
                S::control2(t_.freq, idle_enables | I2C_CR2_DMAEN | last);
                (void)S::status2();
                if (t_.rx_len == 1u) {
                    S::stop();
                }
                t_.phase = Phase::rx_dma;
                return false;
            }
        }
        t_.phase = Phase::rx;
        if (t_.rx_len == 1u) {
            // ACK is already clear (prime_receive): clear ADDR, then STOP at
            // once; the byte lands on RxNE.
            (void)S::status2();
            S::stop();
            S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN);
            return false;
        }
        if (t_.rx_len == 2u) {
            // POS and ACK were set: clear ADDR, then ACK off - the NACK
            // lands on the second byte; one BTF delivers both. POS stays up
            // until the next start() takes it down with ACK.
            (void)S::status2();
            S::ack(false);
            return false;
        }
        (void)S::status2();
        if (t_.rx_len > 3u) {
            // RxNE while more than three remain.
            S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN);
        }
        return false;
    }

    /// The receive pump, per the count's procedure.
    [[gnu::always_inline]] static bool receive_step(uint32_t s1) {
        if (t_.rx_len == 1u) {
            if ((s1 & I2cFlag::rx_not_empty) == 0u) {
                return false;
            }
            *t_.rx = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_len == 2u) {
            if ((s1 & I2cFlag::byte_finished) == 0u) {
                return false;
            }
            S::stop();
            t_.rx[0] = S::data();
            t_.rx[1] = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_left > 3u) {
            if ((s1 & I2cFlag::rx_not_empty) != 0u) {
                *t_.rx++ = S::data();
                --t_.rx_left;
                if (t_.rx_left == 3u) {
                    // BTF from here on.
                    S::control2(t_.freq, idle_enables | I2C_CR2_ITEVTEN);
                }
            }
            return false;
        }
        if ((s1 & I2cFlag::byte_finished) == 0u) {
            return false;
        }
        if (t_.rx_left == 3u) {
            // N-2 in DR, N-1 in the shifter: NACK the one to come, read
            // N-2, which lets N in.
            S::ack(false);
            *t_.rx++ = S::data();
            --t_.rx_left;
            return false;
        }
        // Two left: N-1 in DR, N in the shifter.
        S::stop();
        *t_.rx++ = S::data();
        // Bounded (wait_until's 400 000 polls): byte N is in the shifter
        // already (27.3.3), so a bound that runs out is a block that stopped
        // receiving - the tenure ends i2c_bus_error, the STOP requested above
        // and byte N not read.
        if (!wait_until([] { return S::flag(I2cFlag::rx_not_empty); })) {
            return finish(i2c_bus_error);
        }
        *t_.rx = S::data();
        return finish(i2c_ok);
    }

    /// The read phase is the receive engine's: its stream started at the
    /// read's SB (launch_rx()).
    static bool dma_serves_rx() {
        if constexpr (has_engines) {
            return t_.rx_dma;
        } else {
            return false;
        }
    }

    /// At the read's SB, before the address goes out: under `dma` the
    /// receive stream started on the read phase's buffer, the stream
    /// waiting for DMAEN (raised at ADDR, begin_receive()). The start's
    /// answer is not read: the stream is this host's alone, and its last
    /// block ended with its last tenure.
    ///
    /// A read of two starts none. 24.3.8's LAST acts after EOT_1, which
    /// comes when the stream takes the first byte: a stream late past the
    /// second byte's acknowledge leaves that byte acknowledged, BTF up,
    /// and its read of the first releases SCL for a third byte off the
    /// target, the one LAST then refuses. 24.3.3's two-byte procedure
    /// holds the wire at BTF for the STOP to go in ahead of the first
    /// read, whatever the load: the event vector takes it, one entry as
    /// the stream's completion was.
    [[gnu::always_inline]] static void launch_rx() {
        if constexpr (has_engines) {
            if (t_.dma && t_.rx_len != 2u) {
                (void)RxEngine::start(std::span<uint8_t>(t_.rx, t_.rx_len));
                t_.rx_dma = true;
            }
        }
    }
    /// A tenure ended by an error: an engine block this tenure started and
    /// still in flight is thrown away and its stream bound again. Only such
    /// a block: an idle stream needs nothing, and rebinding one waits for
    /// its EN and writes three registers (a NACKed probe took 573 cycles
    /// through the error vector with the rebinding unconditional,
    /// measured).
    static void put_engines_away() {
        if constexpr (has_engines) {
            if (t_.tx_dma) {   // started in the ADDR entry
                (void)TxEngine::abandon();   // false, and nothing done, once completed
                t_.tx_dma = false;
            }
            if (t_.rx_dma) {   // started at the read's SB, in addr_rx or rx_dma
                RxEngine::arm(S::data_address(), DmaPriority::high);   // init()'s level
                t_.rx_dma = false;
            }
            S::dma(false, false);
        }
    }

    /// A speed's row into FREQ, CCR and TRISE (S::timing(): PE left down),
    /// and FREQ's copy with it - the one every control2() writes back into
    /// CR2 - so the copy is always what the register holds.
    static void write_row(I2cSpeed s) {
        S::timing(table_[static_cast<uint8_t>(s)]);
        t_.freq = table_[static_cast<uint8_t>(s)].freq_mhz;
    }

    /// A speed CHANGE costs a PE cycle: FREQ, CCR and TRISE are all
    /// enable-protected. Paid only when the speed actually moves.
    static void apply(I2cSpeed s) {
        if (s == applied_) {
            return;
        }
        applied_ = s;
        write_row(s);
        S::enable();
    }

    static void solve_pclk(uint32_t pclk, uint32_t sysclk) {
        pclk_hz_ = pclk;
        for (uint8_t i = 0; i < i2c_speed_count; ++i) {
            const I2cSpeed s = static_cast<I2cSpeed>(i);
            const uint16_t rise =
                s == I2cSpeed::fast_400k ? cfg_.fast_rise_ns : cfg_.standard_rise_ns;
            const auto t = i2c_timing_for(pclk, s, cfg_.duty, rise);
            valid_[i] = t.has_value();
            // A row is stored only where the solver found one: at a rate with
            // none the old row stays, and recover()'s and start()'s rewrite
            // after SWRST puts back what the registers held, never a zero row.
            if (t) {
                table_[i] = *t;
            }
        }
        core_rate_ = delay_rate(sysclk);   // poll_for_us() counts CORE cycles
    }

    /// How long start() waits for the last tenure's STOP to leave the wire.
    /// A STOP takes a bit period; what can hold it longer is a slow client
    /// stretching the clock after the last acknowledge while it digests a
    /// write, and five milliseconds - a fifth of SMBus's 25 ms clock-low
    /// limit - is the bound. What start() spends here is the kernel
    /// dispatch's time, which is why it is bounded at all.
    static constexpr uint16_t stop_drain_us = 5'000;

    /// How long start() then waits for BUSY to clear: our STOP seen by the
    /// bus takes a moment, another controller's traffic takes longer.
    static constexpr uint16_t bus_free_us = 100;

    /// The least a poll of poll_for_us() can take, read in its release listing: more
    /// than eight instructions, two loads among them, on a core that retires one a
    /// cycle at most. The poll budget rests on it.
    static constexpr uint32_t poll_min_cycles = 8;

    /// The two lines as bits of one word - the port's IDR masked to the two
    /// pads when they share a port (one load), else SCL in bit 0 and SDA in
    /// bit 1 - and the value of both high.
    static constexpr bool lines_share_port = pins.scl.port == pins.sda.port;
    static constexpr uint32_t line_bits_high = lines_share_port ? (SclPin::mask | SdaPin::mask) : 3u;
    [[gnu::always_inline]] static uint32_t line_bits() {
        if constexpr (lines_share_port) {
            return SclPin::P::in() & line_bits_high;
        } else {
            return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u);
        }
    }

    /**
     * BUSY found up at start(): the wait for it, both lines watched through
     * the whole bound, and what it answers (util/i2c_bus.hpp's i2c_bus_busy
     * and i2c_line_held). BUSY rises on SDA or SCL low as well as on a START
     * and falls only on a STOP (27.6.7), so BUSY alone cannot tell another
     * controller's tenure from a held line: the lines over the bound can.
     * start() calls it when BUSY stands or a pad reads low; with BUSY clear
     * the pads alone answer (a line low in the instant BUSY has not yet
     * followed, i2c_line_held). i2c_ok when BUSY fell with both lines high -
     * the START may go; i2c_bus_busy when the lines
     * moved while it stood (a tenure another controller clocks, whose SCL
     * moves every half bit, far inside the bound); i2c_ok after a reset in
     * place when they stood still with both high (a BUSY left by a line that
     * went low and back with no STOP: 27.6.1's SWRST, counted in unwedges());
     * i2c_line_held when they
     * stood still with a line low for all of it - a client holding SDA, a
     * clock held longer than the bound, which no START can move. Cold, and
     * it writes nothing but that reset.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t wait_bus_free() {
        // Entered with BUSY clear (a pad read low), the poll's first look,
        // in line, finds it so and the pads alone answer below.
        const uint32_t first = line_bits();
        bool moved = false;
        const bool freed = poll_for_us(
            [first, &moved] {
                if (!S::busy()) {
                    return true;
                }
                if (line_bits() != first) {
                    moved = true;
                }
                return false;
            },
            bus_free_us);
        if (freed) {
            return lines_high() ? i2c_ok : i2c_line_held;
        }
        if (moved) {
            return i2c_bus_busy;   // the lines moving: another controller's tenure
        }
        if (first != line_bits_high) {
            return i2c_line_held;   // a line low and still for the whole bound
        }
        // BUSY stood over two lines high and still for the whole bound: a line
        // that went low and back with no STOP behind it left it (27.6.7 clears
        // BUSY on a STOP alone), and no tenure is on the wire. 27.6.1's own verb
        // for a controller stuck BUSY, SWRST, taken here in place and the
        // configuration written again (recover()'s sequence, nothing in flight
        // to put away): BUSY then reads the wire afresh, and the START may go.
        // Left to the arbiter, this would be answered i2c_bus_busy for ever: a
        // synchronous answer arms no timeout, so no recover() would come.
        S::software_reset();
        write_row(applied_);
        (void)S::filter(cfg_.filter);
        S::enable();
        S::ack(false);
        S::control2(t_.freq, idle_enables);
        ++unwedged_;
        return i2c_ok;
    }

    /// Poll `pred` for at least `us` microseconds; true as soon as it holds. The first
    /// look is here, in line, on no counter: a bus already free costs that one read.
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_for_us(Pred pred, uint16_t us) {
        return pred() || poll_for_us(pred, us);
    }

    /// The time on the DWT's cycle counter (cortexm/dwt.hpp), which init() turned on:
    /// one load, a difference exact over this span, running with no ticker, in a handler
    /// and under a mask, and counting whatever lands inside the wait. THE BUDGET is what
    /// ends it where a probe stopped that counter: it allows the time asked at
    /// poll_min_cycles a poll, so it cannot run out first while the counter runs, and a
    /// stopped counter makes the wait longer than asked, by the poll's real length over
    /// poll_min_cycles (docs/stm32f4/i2c.md has it measured). Out of line and cold, reached
    /// only on a bus not free, with the poll inlined.
    ///
    /// CYCLES, NOT TIME: both count core cycles, so `us` is converted at the faster of
    /// the rate the last commit recorded and fall_per_us_, the rate a crystal's failure
    /// drops the core to (the HSI's 16 MHz, RM0090 6.2.7 and 7.2.7, RM0383 6.2.7, RM0390 6.2.7, under a dynamic clock: 0 under a
    /// static one, whose failure is a panic). Between a fall and the forced commit the
    /// recorded rate is the crystal's, and a fall that lands inside the wait moves the core
    /// under it; the core never runs faster than the larger of the two, so neither ends
    /// the wait early. The price: under a dynamic clock at a rate below 16 MHz each bound
    /// lasts 16 MHz over that rate times as long.
    template <typename Pred>
    [[gnu::noinline, gnu::cold, gnu::flatten]] static bool poll_for_us(Pred pred, uint16_t us) {
        const uint32_t per_us = core_rate_.cycles_per_us > fall_per_us_ ? core_rate_.cycles_per_us : fall_per_us_;
        const uint32_t cycles = us * per_us;
        const bool timed = CycleCounter::running();
        const uint32_t from = CycleCounter::now();
        for (uint32_t polls = cycles / poll_min_cycles; polls != 0u; --polls) {
            if (pred()) {
                return true;
            }
            if (timed && CycleCounter::now() - from >= cycles) {
                break;
            }
        }
        return pred();
    }

    template <typename Pred>
    [[gnu::always_inline]] static bool wait_until(Pred pred) {
        for (uint32_t spins = 400'000u; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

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
        // A STOP: SDA low while SCL is high, then SDA released.
        SdaPin::clear();
        const bool timed = half_bit() && half_bit();
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        SdaPin::set();
        if (!timed) {
            return i2c_unstick_untimed;
        }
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

    /// The tenure in flight as the handlers walk it, and CR2's FREQ, in
    /// ONE object: a handler loads one base address and reaches every
    /// field by an offset from it, where separate statics cost a
    /// literal-pool load from the flash apiece.
    struct Tenure {
        const uint8_t* tx;    ///< the next byte to write
        uint8_t* rx;          ///< where the next byte read lands
        uint8_t tx_left;
        uint8_t rx_len;       ///< the read phase's length: its procedure
        uint8_t rx_left;
        uint8_t addr;
        uint8_t freq;         ///< CR2.FREQ in force
        volatile uint8_t status;   ///< written by the vectors, read by the thread
        volatile Phase phase;
        bool dma;             ///< the Request named I2cEngine::dma
        volatile bool tx_dma;   ///< the write phase's stream started (the ADDR entry); recover() reads it
        volatile bool rx_dma;   ///< the read phase's stream started (launch_rx()); recover() reads it
    };
    static inline Tenure t_{nullptr, nullptr, 0, 0, 0, 0, 0, i2c_ok, Phase::idle, false, false, false};
    // The configuration.
    static inline I2cSpeed applied_ = I2cSpeed::standard_100k;
    static inline I2cHostConfig cfg_{};
    static inline uint32_t pclk_hz_ = 0;
    // Bumped by error_isr(), read from thread context: a volatile word.
    static inline volatile uint32_t spurious_berr_ = 0;
    static inline uint16_t unwedged_ = 0;
    static inline I2cTiming table_[i2c_speed_count]{};
    static inline bool valid_[i2c_speed_count]{};
    /// The core's rate at the last commit and the rate a crystal's failure
    /// drops it to (init()): poll_for_us()'s two figures.
    static inline DelayRate core_rate_{};
    static inline uint8_t fall_per_us_ = 0;
    /// unstick()'s half-bit wait, bound by init() to its clock (cortexm/delay.hpp's
    /// DelayBound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

// =============================================================================
// I2cClient: the target side
// =============================================================================

/// What the client's ISR bodies report: one thing per call, the app's glue
/// acts on it.
enum class I2cClientEvent : uint8_t {
    none,
    addressed,       ///< ADDR: a tenure opened on one of the own addresses
    byte_received,   ///< RxNE: take() it
    byte_wanted,     ///< TxE: give() the next
    stop,            ///< STOPF: the tenure ended
    nacked,          ///< AF: the controller refused a byte this client gave - a read's close: flush() is owed
    error,           ///< BERR, ARLO or OVR
};

/**
 * I2cClient<n, pins>
 *
 * The target side. The peripheral matches the own address(es), ACKs it,
 * raises ADDR and STRETCHES SCL until the sequence that clears it runs
 * (27.3.2); every byte then comes on RxNE or is asked for on TxE, with the
 * clock stretched while the flag stands unless NOSTRETCH. A read tenure
 * ends with the controller's NACK (AF, on the error vector); a write
 * tenure with STOPF. EVERY READ'S NACK OWES A flush(): the byte the
 * shifter was asked for ahead of the NACK otherwise stays inside, and the
 * next read can wedge (flush(), docs/stm32f4/i2c.md).
 *
 * NOSTRETCH IS A CHOICE WITH A PRICE, and ES0206 2.10.5 is the price: a
 * target transmitter with the clock stretch given up can violate the data
 * valid time without the overrun flag ever being set, so a byte that goes
 * out late goes out wrong and silently. The default here keeps the stretch.
 *
 *   extern "C" void I2C1_EV_IRQHandler() { act(Peer::service()); }
 *   extern "C" void I2C1_ER_IRQHandler() { act(Peer::error_service()); }
 */
template <uint8_t n, I2cPins pins>
class I2cClient {
    using S = I2c<n>;

    static_assert(i2c_pins_valid(pins),
                  "brio I2cClient: these I2C pads are not a bus - SCL and SDA must both be "
                  "named and distinct");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cClient() = delete;

    using Resource = S;
    static constexpr I2cPins pin_sel = pins;

    /// Bring the instance up as a bus target. FREQ must still state the
    /// APB1 clock (the peripheral's own timings need it even as a target),
    /// so the same 2 MHz floor applies. `no_stretch` gives up the clock
    /// stretch, and with it the guarantee against an overrun. Under a
    /// DynamicClock the client must be one of its users (the verbs below).
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr, bool no_stretch = false) {
        static_assert(clock_follows<Clock, I2cClient>(),
                      "this I2cClient is initialized with a DynamicClock that does not list it "
                      "among its Users: FREQ, the data setup and hold times it gives the bus, "
                      "would go stale on a clock change");
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        S::bus_clock(true);
        S::reset();
        const auto t = i2c_timing_for(apb_hz(clock, S::on_apb2), I2cSpeed::standard_100k);
        if (!t) {
            return false;
        }
        S::timing(*t);
        if (!S::addresses(addr)) {
            return false;
        }
        S::no_stretch(no_stretch);
        S::enable();
        S::ack(true);   // answer the own address
        SclPin::function(pins.scl.function, {.open_drain = true, .speed = PinSpeed::very_high});
        SdaPin::function(pins.sda.function, {.open_drain = true, .speed = PinSpeed::very_high});
        S::event_interrupt(true);
        S::buffer_interrupt(true);
        S::error_interrupt(true);
        Nvic::enable(S::event_irq);
        Nvic::enable(S::error_irq);
        return true;
    }

    // ---- the clock round -------------------------------------------------------------

    /// The ClockUser verbs (util/clock.hpp), for a client a DynamicClock
    /// lists. What the rate decides for a target is FREQ alone: it states
    /// the APB1 clock, and the block derives the data setup and hold times
    /// it gives the bus from it (RM0090 27.6.2). CCR and TRISE are the
    /// controller's (27.6.8: "Controls the SCL clock in master mode";
    /// 27.6.9: "in master mode") and a target never uses them, so a round
    /// leaves them as init() wrote them. FREQ is solved for the one row
    /// init() uses, standard_100k, at the APB1 rate derived from SYSCLK
    /// `hz` (`apb_hz_at`, never read back from the RCC).
    ///
    /// serves(hz): whether that row exists at `hz` - FREQ's 2 to 50 MHz
    /// window (27.6.2), the rate alone deciding, so a DynamicClock checks
    /// it for every rate of its pack (the fallback's included) at compile
    /// time, and no rate a round or a forced commit reaches has no FREQ.
    static constexpr bool serves(uint32_t hz) {
        return i2c_timing_for(apb_hz_at(hz, S::on_apb2), I2cSpeed::standard_100k).has_value();
    }
    /// Always `ready`, reading nothing: commit() writes one field with the
    /// peripheral up and clears no flag, so nothing the program has not
    /// read yet, and no tenure under way, stands in a round's way - and no
    /// register is read here at all (reading SR2 after SR1 clears ADDR,
    /// 27.6.7). Never `cannot`: serves() answered the rate. Main context.
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    /// The clock has reached `hz`: CR2's FREQ written for it, in one
    /// read-modify-write of CR2 with PE left up - 27.6.2 puts no condition
    /// on PE on FREQ, as 27.6.8 and 27.6.9 do on CCR and TRISE - and
    /// nothing else touched: ACK, POS, ALERT, the addresses and every flag
    /// stay as the program left them, and a tenure under way keeps running
    /// (its bytes after the write at the new setup and hold times). That
    /// FREQ takes a write with PE set is read from the register
    /// description, not measured (docs/stm32f4/i2c.md, "Not covered yet").
    /// A client not running is left as it is. Never waits; masks interrupts
    /// for that one read-modify-write; main context.
    static void commit(uint32_t hz) {
        if (!running()) {
            return;
        }
        const auto t = i2c_timing_for(apb_hz_at(hz, S::on_apb2), I2cSpeed::standard_100k);
        if (!t) {
            return;   // outside FREQ's window: serves() keeps every listed rate out of here
        }
        I2C_TypeDef& r = S::regs();
        // A target's event vector moves ITBUFEN in this register (TxE stands
        // outside a read, docs/stm32f4/i2c.md), so the read-modify-write is
        // the masked part: a load, a field insert, a store.
        InterruptGuard guard;
        r.CR2 = (r.CR2 & ~I2C_CR2_FREQ_Msk) | (static_cast<uint32_t>(t->freq_mhz) & I2C_CR2_FREQ_Msk);
    }

    // ---- the protocol surface, polled --------------------------------------------

    /// An address match is pending (SCL held meanwhile, unless NOSTRETCH).
    static bool addressed() { return S::flag(I2cFlag::address); }
    /// Answer the match and release the clock: EV1's SR1-then-SR2 read.
    /// Returns true when the controller READS (this side transmits).
    static bool answer_address() { return (S::clear_addr() & I2C_SR2_TRA) != 0u; }
    /// Valid after answer_address(): which own address matched.
    static bool second_address_matched() { return S::second_address_matched(); }
    static bool general_call_matched() { return S::general_call_matched(); }
    /// Controller write: a byte has arrived.
    static bool data_ready() { return S::flag(I2cFlag::rx_not_empty); }
    static uint8_t take() { return S::data(); }
    /// Controller read: the shifter wants the next byte.
    static bool data_wanted() { return S::flag(I2cFlag::tx_empty); }
    static void give(uint8_t v) { S::data(v); }
    /// Whether to ACK the bytes that arrive from here on.
    static void acknowledge(bool on) { S::ack(on); }
    /// A STOP arrived - the end of a write tenure.
    static bool stop_seen() { return S::flag(I2cFlag::stop); }
    static void clear_stop() { S::clear_stopf(); }
    /// The controller refused a byte this client gave: the end of a read
    /// tenure (27.3.4: the hardware released the lines).
    static bool host_nacked() { return S::flag(I2cFlag::ack_failure); }
    static void clear_nack() { S::clear_errors(I2cFlag::ack_failure); }
    static bool overrun() { return S::flag(I2cFlag::overrun); }
    static void clear_overrun() { S::clear_errors(I2cFlag::overrun); }
    static uint32_t flags() { return S::status1(); }

    /**
     * THROW AWAY A BYTE THE CONTROLLER NEVER TOOK. A target transmitter is
     * asked for one byte more than the controller takes: DR empties into
     * the shifter and TxE rises again before the byte's acknowledge pulse,
     * so a byte loaded then is never clocked out when the controller
     * NACKs, and would be the FIRST byte of the next read tenure. The
     * chapter has no verb that discards it; a PE cycle does
     * (I2c::pe_cycle(): the addresses and the timing survive it, and ACK
     * and ALERT come back as they were - a client told acknowledge(false)
     * stays deaf to its address after a flush until the program says
     * otherwise).
     *
     * CALLED AT THE CLOSE OF EVERY READ TENURE - the controller's NACK -
     * and not only when TxE says DR is full: the flag does not see the
     * shifter, and a tenure closed with TxE standing has been measured to
     * leave a byte inside anyway, after which the next read holds SCL low
     * with no flag raised at either end (docs/stm32f4/i2c.md). So the cycle
     * runs whatever TxE says. True when DR was visibly full (TxE down)
     * before it - a count a program may keep, never a reason to skip the
     * call. From main context or the error vector, at the closing NACK and
     * not inside a tenure (I2c::pe_cycle()); masks interrupts across the
     * PE-low window and the write-back of ACK and ALERT alone, nine
     * accesses to the block; waits for nothing else.
     */
    static bool flush() {
        const bool had_one = !S::flag(I2cFlag::tx_empty);
        S::pe_cycle();
        return had_one;
    }

    // ---- the ISR bodies ------------------------------------------------------------

    /// The EVENT vector's body: one event per call, the flag consumed where
    /// the chapter's sequence consumes it (ADDR and STOPF here; RxNE by
    /// take(), TxE by give(), which the glue owes).
    [[gnu::always_inline]] static I2cClientEvent service() {
        const uint32_t s1 = S::status1();
        if ((s1 & I2cFlag::address) != 0u) {
            host_reads_ = answer_address();
            return I2cClientEvent::addressed;
        }
        if ((s1 & I2cFlag::stop) != 0u) {
            S::clear_stopf();
            return I2cClientEvent::stop;
        }
        if ((s1 & I2cFlag::rx_not_empty) != 0u) {
            return I2cClientEvent::byte_received;
        }
        if ((s1 & I2cFlag::tx_empty) != 0u) {
            return I2cClientEvent::byte_wanted;
        }
        return I2cClientEvent::none;
    }

    /// The ERROR vector's body: the controller's NACK (the normal end of a
    /// read) or a real error, the flag cleared.
    [[gnu::always_inline]] static I2cClientEvent error_service() {
        const uint32_t s1 = S::status1();
        const uint32_t errs = s1 & I2cFlag::errors;
        if (errs == 0u) {
            return I2cClientEvent::none;
        }
        S::clear_errors(errs);
        return (errs & I2cFlag::ack_failure) != 0u ? I2cClientEvent::nacked
                                                   : I2cClientEvent::error;
    }

    /// The direction of the tenure the last `addressed` opened: true = the
    /// controller reads, this side transmits.
    static bool host_reads() { return host_reads_; }

    static void release() {
        Nvic::disable(S::event_irq);
        Nvic::disable(S::error_irq);
        S::disable();
        S::bus_clock(false);   // no reset pulse: init() starts from one, as I2cHost's
        SclPin::release();
        SdaPin::release();
    }

private:
    /// The block is this client's: its bus clock open and any address the
    /// target can answer enabled - OAR1 non-zero (init() writes bit 14 and
    /// the own address, 27.6.3), OAR2's ENDUAL (the second address, 27.6.4)
    /// or CR1's ENGC (the general call, 27.6.1) - all three written by
    /// init()'s addresses() and none by a controller: each resets to zero
    /// and I2cHost::init() starts from the RCC's reset line and never writes
    /// them (I2c<n>::holds_target(), which I2cHost reads the other way
    /// round). So a target answering the general call alone, or its second
    /// address alone, is followed too, and a host of the same instance is
    /// not read as this client; release() closes the clock. PE is not
    /// asked: the FREQ write needs none, and a target the program takes off
    /// the bus by PE across a round has the right FREQ when PE comes back.
    static bool running() { return S::bus_clock() && S::holds_target(); }

    static inline bool host_reads_ = false;
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// 27.6.8 at the APB1 clock of a 180 MHz part: 45 MHz. Standard mode wants
// CCR 225 (45e6 / 200e3) and is exact; fast mode wants 38 at DUTY 2
// (45e6 / 1.2e6 = 37.5, rounded UP so the bus is slower than asked) and 5
// at 16/9.
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k)->ccr == 225u);
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k)->freq_mhz == 45u);
static_assert(i2c_scl_hz(45'000'000UL, *i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k)) ==
              100'000UL);
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::fast_400k)->ccr == (I2C_CCR_FS | 38u));
static_assert(i2c_scl_hz(45'000'000UL, *i2c_timing_for(45'000'000UL, I2cSpeed::fast_400k)) ==
              394'736UL);
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::fast_400k, I2cDuty::ratio_16_9)->ccr ==
              (I2C_CCR_FS | I2C_CCR_DUTY | 5u));
// 27.6.8's note "it must be a multiple of 10 MHz to reach the 400 kHz
// maximum" is about the 16/9 DUTY, whose divisor is 25 x CCR: 40 MHz
// (a 160 MHz part) gives exactly 400 kHz there at CCR 4. At DUTY 2 the
// divisor is 3 x CCR, and what comes out exact is a multiple of 1.2 MHz -
// 42 MHz, a 168 MHz part's APB1, at CCR 35.
static_assert(i2c_timing_for(40'000'000UL, I2cSpeed::fast_400k, I2cDuty::ratio_16_9)->ccr ==
              (I2C_CCR_FS | I2C_CCR_DUTY | 4u));
static_assert(i2c_scl_hz(40'000'000UL, *i2c_timing_for(40'000'000UL, I2cSpeed::fast_400k,
                                                       I2cDuty::ratio_16_9)) == 400'000UL);
static_assert(i2c_timing_for(42'000'000UL, I2cSpeed::fast_400k)->ccr == (I2C_CCR_FS | 35u));
static_assert(i2c_scl_hz(42'000'000UL, *i2c_timing_for(42'000'000UL, I2cSpeed::fast_400k)) ==
              400'000UL);
// The F411's ceiling, 50 MHz of APB1 at 100 MHz of HCLK.
static_assert(i2c_timing_for(50'000'000UL, I2cSpeed::standard_100k)->ccr == 250u);
static_assert(i2c_timing_for(50'000'000UL, I2cSpeed::standard_100k)->trise == 51u);
// TRISE is the rise time in whole APB periods PLUS ONE (27.6.9): the
// chapter's own example is 1000 ns at 8 MHz, which is 0x09.
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k)->trise == 9u);
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k)->trise == 46u);
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::fast_400k)->trise == 14u);
// A rise time the application states, and one that would not fit the six
// bits of TRISE.
static_assert(i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k, I2cDuty::ratio_2, 250)->trise ==
              12u);
static_assert(!i2c_timing_for(45'000'000UL, I2cSpeed::standard_100k, I2cDuty::ratio_2, 1500)
                   .has_value());
// FREQ's window (27.6.2) and 27.3.2's floor per mode.
static_assert(!i2c_timing_for(1'999'999UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_timing_for(2'000'000UL, I2cSpeed::standard_100k)->ccr == 10u);
static_assert(!i2c_timing_for(2'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(i2c_timing_for(4'000'000UL, I2cSpeed::fast_400k)->ccr == (I2C_CCR_FS | 4u));
static_assert(!i2c_timing_for(50'000'001UL, I2cSpeed::standard_100k).has_value());
// The chapter's CCR floors never bind inside that window: the slowest
// legal clock already asks for more than four.
static_assert((i2c_timing_for(2'000'000UL, I2cSpeed::standard_100k)->ccr & i2c_ccr_mask) >
              i2c_ccr_min_standard);

// ES0206 2.10.4's window: a repeated start in standard mode above 88 kHz.
static_assert(i2c_repeated_start_at_risk(I2cSpeed::standard_100k, 100'000UL));
static_assert(!i2c_repeated_start_at_risk(I2cSpeed::standard_100k, 80'000UL));
static_assert(!i2c_repeated_start_at_risk(I2cSpeed::fast_400k, 400'000UL));

// Table 122's ceiling on the digital filter, band by band.
static_assert(i2c_digital_filter_max(4'000'000UL, I2cSpeed::standard_100k) == 2u);
static_assert(i2c_digital_filter_max(4'000'000UL, I2cSpeed::fast_400k) == 0u);
static_assert(i2c_digital_filter_max(15'000'000UL, I2cSpeed::fast_400k) == 1u);
static_assert(i2c_digital_filter_max(45'000'000UL, I2cSpeed::fast_400k) == 15u);
static_assert(i2c_digital_filter_max(45'000'000UL, I2cSpeed::standard_100k) == 15u);

// The addresses.
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x41}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x80}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x41, .second = 0x42}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x41, .second = 0x90}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x123, .ten_bit = true}));
static_assert(!i2c_address_config_valid(
    I2cAddressConfig{.own = 0x123, .ten_bit = true, .second = 0x10}));

// The pads.
static_assert(!i2c_pins_valid(I2cPins{}));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'B', 8, PinFunction::af4},
                                      .sda = {'B', 8, PinFunction::af4}}));
static_assert(i2c_pins_valid(I2cPins{.scl = {'B', 8, PinFunction::af4},
                                     .sda = {'B', 9, PinFunction::af4}}));

} // namespace brio
