/*
 * twi.hpp
 *
 * The AVR DA/DB/EA two-wire interface (DS40002247B ch. 29, DS40002443A
 * ch. 27) as an I2C bus for a program: a host that talks to sensors,
 * converters and memories, a client that answers a host on another
 * chip, or both at once on one instance. The header has the two strata
 * every brio target's peripheral header has (docs/avrxt/twi.md is the
 * document):
 *
 *  the resource - Twi<n>: the typed view of one instance, a class whose
 *  state is static, with no instances. A config struct owns the whole
 *  configuration (route, the shared CTRLA knobs, the host half, the
 *  client half, the dual-mode client); init<cfg>() folds it and refuses
 *  at compile time what this package cannot bond, init(cfg) computes it
 *  at run time and returns false instead. Then the verbs of the
 *  chapter's register description: CTRLA, DUALCTRL, DBGCTRL,
 *  MCTRLA/MCTRLB/MSTATUS/MBAUD/MADDR/MDATA on the host side,
 *  SCTRLA/SCTRLB/SSTATUS/SADDR/SDATA/SADDRMASK on the client side, the
 *  two interrupt bodies (one per vector), and release().
 *
 *  the tasks - what an application names:
 *    I2cHost<n, route>    the host: one Request = one bus
 *                         tenure (write / read / write-then-read with a
 *                         repeated START / probe), the byte pump under
 *                         the host interrupt. Driven by util/i2c_bus.hpp
 *                         (arbitration and replies).
 *    I2cClient<n, route, on_dual_pins>
 *                         the other end: the address-match space, the
 *                         S1..S4 protocol surface as verbs, a polled
 *                         surface and the interrupt body.
 *  Host and client of one instance may run together - combined mode
 *  (same pins) or dual mode (the client on the route's second pin pair).
 *  That is a first-class configuration here, not an accident.
 *
 * The smallest use, a host on TWI0's default route (PA2 SDA, PA3 SCL)
 * under the bus arbiter of util/i2c_bus.hpp - an active object, a
 * component of a brio program with its own event queue that the kernel
 * serves one event at a time - which queues the requests of every
 * active object sharing the bus and answers each with an I2cDone:
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   constexpr SysClock clock;
 *   using P = brio::AvrPlatform;
 *   using I2cHw = brio::I2cHost<0>;
 *   using I2c = brio::I2cBus<I2cHw, P>;
 *
 *   ISR(TWI0_TWIM_vect) {
 *       if (I2cHw::isr()) brio::post<I2c>(brio::TransferDone{I2cHw::status()});
 *   }
 *
 *   int main() {
 *       SysClock::init();
 *       I2cHw::init(clock);              // the default Options: 100 kHz, Smart mode
 *       brio::Ticker::init();
 *       sei();
 *       brio::Tenuto<P, Me, I2c>::run();
 *   }
 *
 *   // in a handler of the active object Me: write a register index,
 *   // read two bytes back after a repeated START
 *   brio::post<I2c>(I2cHw::Request{addr, brio::lend<brio::Lease::reply>(tx), 1,
 *                                  brio::lend<brio::Lease::reply>(rx), 2,
 *                                  brio::reply_to<Me, brio::I2cDone>()});
 *
 * The reply's status is i2c_ok or the code of what went wrong
 * (util/i2c_bus.hpp). The bus's pull-ups are the board's: the driver
 * enables no internal pull-up.
 *
 * Which context calls what. The init() verbs (Twi<n>::init,
 * I2cHost::init, I2cClient::init) and release() are setup: main(), after
 * the clock task - MBAUD is computed from the rate the clock type
 * claims, never read from the hardware - and before sei(); none of them
 * waits. I2cHost::start() is the arbiter's, called from its handler in
 * the main context. It reads the bus before it writes a START: a bus
 * reading Busy is watched for at most 100 us (judge_busy()) and answered
 * i2c_bus_busy when a tenure explains it, a line held low on a bus read
 * free is answered i2c_line_held, and nothing is written either way; a
 * free bus costs two loads. A request whose speed is not the one in
 * force pays an ENABLE cycle there, between tenures. I2cHost::isr() is the body of the
 * host vector (TWIn_TWIM_vect) and I2cClient::isr() of the client vector
 * (TWIn_TWIS_vect): the program's ISR calls it and nothing else does,
 * and like every handler in brio it runs to completion, no other
 * handler interrupting it (avrxt/platform.hpp). The client's protocol
 * verbs (respond, receive, transmit, complete) answer a flag the client
 * half raised, from its handler or from a polled loop; wait_address()
 * and wait_data() spin on that flag for at most `spins` turns of their
 * loop (a count, not a time). recover() is an ENABLE cycle and returns
 * at once; unstick() busy-waits through its bit-banged pulses, at least
 * 10 us a pulse and 15 us for its first look at SCL and the closing STOP,
 * with both halves down, so it belongs between tenures in the main context. Nothing in this
 * header masks interrupts: the read-modify-write verbs on CTRLA, MCTRLA
 * and SCTRLA carry no guard, and the interrupt bodies write none of
 * those three registers, so only two callers of those verbs in two
 * contexts can race. Buffers: a Request lends its tx and rx
 * (Lease::reply) until its I2cDone lands - the host interrupt reads tx
 * and writes rx meanwhile - and nothing checks at run time that the
 * requester leaves them alone.
 *
 * The two names are deliberate. The resource is named for the chapter -
 * this silicon calls the peripheral a TWI - and the tasks for the bus
 * they speak. I2cHost and I2cClient are spelled the same on every
 * target, so an application reads unchanged when it moves; the resource
 * stays in its own silicon's words, where a datasheet in hand is what a
 * reader needs. docs/design/i2c-bus.md holds the contract the tasks
 * implement.
 *
 * Facts that shape the code (29.3, 29.5, errata DS80000915F 2.15.1/
 * 2.15.2 and DS80000882C 2.14.1/2.14.2/2.14.3):
 *  - on the AVR DA/DB, TWI0 exists on every package and TWI1 appears at
 *    32 pins (the AVR EA has TWI0 alone, below). Unlike SPI and USART
 *    the TWI has no pinless route: every PORTMUX code names a real
 *    SDA/SCL pair, so an instance always costs two pins. The route table
 *    below is the device headers' own route enums, per package;
 *  - each route also names a dual pair - where the client sits when
 *    DUALCTRL.ENABLE is set. Several routes bond the main pair but not
 *    the dual one (TWI0 ALT1/ALT2 below 48 pins, TWI1 DEFAULT at 32
 *    pins, TWI1 ALT1/ALT2 below 64 pins): the main pair stays usable and
 *    only the dual client is refused;
 *  - errata as code, all three of them:
 *      * DB 2.15.1 (rev. A4/A5) / DA 2.14.1 (every rev.): with the TWI
 *        enabled the pin override covers the driver but not the value -
 *        a PORTx.OUT bit left at '1' on SDA or SCL holds that line high
 *        and no transaction can start. Both init paths clear the OUT
 *        bits of every pin they route, unconditionally: it is one store
 *        per pin and it costs nothing on the revisions that do not need
 *        it;
 *      * DB 2.15.2 / DA 2.14.3 (every rev.): MCTRLB.FLUSH can leave the
 *        host stuck in the Unknown bus state. This resource does not
 *        expose FLUSH at all - recover() is the documented work-around
 *        (an ENABLE cycle on the host) followed by force_idle();
 *      * DA 2.14.2 (every DA rev., DA only): the SDAHOLD 50 ns and
 *        300 ns selections are swapped in the silicon. TwiSdaHold names
 *        true nanoseconds and twi_sdahold_code() swaps the encoding on
 *        the DA - the die, device_tables.hpp's
 *        erratum_da_twi_sdahold_swap;
 *  - recover() and unstick() fix different things and neither replaces
 *    the other: recover() puts this peripheral back into a known state,
 *    unstick() bit-bangs the wire free of a client that is holding SDA
 *    low (the classic nine-clocks-and-a-STOP remedy). Noticing a stuck
 *    transaction is the bus active object's: util/bus_master.hpp's
 *    per-bus timeout_ticks, when it is not 0, answers the requester
 *    bus_timeout and calls recover() in its place. Noticing a stuck wire, and deciding to
 *    spend unstick() on it, stays the application's (design/i2c-bus.md);
 *  - the baud arithmetic is the chapter's own three steps (29.3.2.2.1):
 *    equation 29-3, then equation 29-4 for tLOW, then equation 29-5
 *    when that tLOW came out below the mode's floor (4700 / 1300 /
 *    500 ns). The bus's rise and fall times are arguments, because that
 *    is what the equations take: the default charges the specification's
 *    maxima for the mode and a bus that declares its measured edges gets
 *    the speed back. Charging nothing for the fall is the one unsafe
 *    choice - the SCL low time the pins really show is the register's
 *    BAUD + 5 clocks minus the fall, so it would land below the floor by
 *    exactly tOF (measured: 166 ns at Sm and Fm on the AVR128DB48's bus,
 *    docs/avrxt/twi.md). MBAUD "must be written while the host is
 *    disabled" (29.5.7), so set_baud() performs the ENABLE cycle and
 *    re-declares the bus idle;
 *  - FMPEN is what Fast-mode Plus means to the pins (x10 drive instead
 *    of a slew limit, 29.3.3.1); the divider knows nothing about it. So
 *    I2cSpeed::fast_plus_1m and CTRLA.FMPEN are checked against each
 *    other by twi_config_valid: asking for 1 MHz with FMPEN off is
 *    refused rather than silently run on slew-limited pads;
 *  - CLK_PER must be at least four times f_SCL for the bus-error
 *    detector to work at all (29.5.6 BUSERR) and for the client's Stop
 *    interrupt (PIEN, 29.5.10). The host side asks the stronger question
 *    and enforces it: speed_ok() says whether twi_baud_for() has a BAUD
 *    for the speed at the clock and timing in force, and since the
 *    fastest the divider goes is CLK_PER/10 a reachable speed meets the
 *    four-times condition; the host answers a request at an
 *    unreachable speed i2c_rejected. The client keeps the condition as a
 *    readback (max_scl_hz(), can_follow()) and does not enforce it: a
 *    slower main clock is legal there, it only blinds those two
 *    features;
 *  - the AVR EA (DS40002443A ch. 27: the DB's register description but
 *    CTRLA.FMEN; DS80001048D has no TWI item). TWI0 alone, with an ALT3
 *    (SDA PA0, SCL PA1, dual PC2/PC3). Its SCL is not 50/50: the low phase
 *    is BAUD + 6 in Sm (equation 3.2), and FMEN (Fm) or FMPEN (Fm+) move
 *    clocks from the high phase into it, the period equation 1's - the
 *    chapter's SCLDUTY measured, twi_low_ticks() its model, the host
 *    setting FMEN with the Fm speed as it sets FMPEN with Fm+: 400 kHz
 *    with the specification's edges charged is MBAUD 21 at 20 MHz with
 *    it, 364 kHz on the bench's bus, and would be 26 without, 308 kHz
 *    (equation 1). MBAUD 0..3 make no regular clock with FMPEN off
 *    (0..1 with it on): twi_baud_min(). Fm+ needs CLK_PER over 12 MHz
 *    (35.15 table 35-21): twi_baud_for() refuses it below. The time-out
 *    counts MCLKTIMEBASE (TwiTimeout); SDAHOLD's codes are straight; a
 *    PORT.OUT bit at '1' does not hold the bus and 1000 FLUSH strobes on
 *    an idle host never left it stuck (both measured, docs/avrxt/twi.md) -
 *    the init's OUT clear is kept, one store a pin, and FLUSH stays
 *    unexposed, recover() the verb on every die;
 *  - two vectors, two interrupt bodies: TWIn_TWIM_vect (host: RIF/WIF)
 *    and TWIn_TWIS_vect (client: DIF/APIF). Neither body clears
 *    anything - the host's flags clear when the handler writes
 *    MADDR/MDATA/MCMD and the client's when it writes SCMD or touches
 *    SDATA (29.5.6, 29.5.12), so a body that cleared them would eat the
 *    state its caller has to read.
 */

#pragma once

#include <stdint.h>
#include <optional>
#include <type_traits>
#include <avr/interrupt.h>
#include <avr/io.h>

#include "avrxt/delay.hpp"
#include "avrxt/device_tables.hpp"
#include "avrxt/pin.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"

namespace brio {

// ---- routes and pins (17.5.9, 29.2.2) ---------------------------------------

/// TWI pin routing (PORTMUX.TWIROUTEA). The values are the device
/// header's own group values on every layout (the device tables'
/// twi_route_codes, asserted below); ALT3 is the AVR EA's alone
/// (DS40002443A 17.3.6: SDA PA0, SCL PA1, dual PC2/PC3). There is no
/// "none" code: the TWI cannot run pinless.
enum class TwiRoute : uint8_t {
    def = 0,
    alt1 = 1,
    alt2 = 2,
#if PORTMUX_USART0_gm == 0x07   // the AVR EA's layout (device tables' portmux_layout)
    alt3 = 3,
#endif
};
static_assert(twi_route_codes[0][0] == static_cast<uint8_t>(TwiRoute::def) &&
              twi_route_codes[0][1] == static_cast<uint8_t>(TwiRoute::alt1) &&
              twi_route_codes[0][2] == static_cast<uint8_t>(TwiRoute::alt2) &&
              (twi_route_codes[0][3] == route_absent || twi_route_codes[0][3] == 3),
              "the route codes must be the device header's group values");

// The package's pin count and its TWI instances are device_tables.hpp's
// package_pins and twi_count: on the AVR DA/DB, TWI1 arrives with the
// 32-pin step.

/// The two signals of a route.
enum class TwiSignal : uint8_t { sda = 0, scl = 1 };

/// Where one signal of one route sits, and whether this package bonds
/// it out. `bonded == false` means the silicon has the function but no
/// pin for it here.
struct TwiPin {
    char port = '?';
    uint8_t pin = 0;
    bool bonded = false;
    constexpr explicit operator bool() const { return bonded; }
};

/// Whether this package offers a route at all (the device headers'
/// route enums):
///   TWI0  DEFAULT / ALT1 / ALT2 on every package; ALT3 on the AVR EA;
///   TWI1  DEFAULT / ALT1 from 32 pins up, ALT2 from 48 pins up.
constexpr bool twi_route_exists(uint8_t n, TwiRoute r) {
    if (n >= twi_count) return false;
    if (n == 0) return true;                                 // ALT3 named only where it exists
    if (r == TwiRoute::alt2) return package_pins >= 48;   // PB2/PB3
    return true;                                             // PF2/PF3
}

/// The main pin pair of a route - where the host, and a client that is
/// not in Dual mode, sit:
///   TWI0  DEFAULT PA2/PA3   ALT1 PA2/PA3   ALT2 PC2/PC3   ALT3 PA0/PA1 (EA)
///   TWI1  DEFAULT PF2/PF3   ALT1 PF2/PF3   ALT2 PB2/PB3
constexpr TwiPin twi_pin(uint8_t n, TwiRoute r, TwiSignal s) {
    if (!twi_route_exists(n, r)) return {};
    const uint8_t off = static_cast<uint8_t>(s);
    if (n == 0) {
        if (r == TwiRoute::alt2) return {'C', static_cast<uint8_t>(2 + off), true};
#if PORTMUX_USART0_gm == 0x07
        if (r == TwiRoute::alt3) return {'A', off, true};
#endif
        return {'A', static_cast<uint8_t>(2 + off), true};
    }
    if (r == TwiRoute::alt2) {
        return {'B', static_cast<uint8_t>(2 + off), port_exists('B')};
    }
    return {'F', static_cast<uint8_t>(2 + off), true};
}

/// The dual pin pair of a route - where the client sits when
/// DUALCTRL.ENABLE is set (29.3.3.4). Several routes have none on the
/// smaller packages, which is what the `bonded` flag says:
///   TWI0  DEFAULT PC2/PC3 (every package)
///         ALT1/ALT2 PC6/PC7 (48 pins and up)
///         ALT3 PC2/PC3 (the AVR EA, every package)
///   TWI1  DEFAULT PB2/PB3 (48 pins and up)
///         ALT1/ALT2 PB6/PB7 (64 pins)
constexpr TwiPin twi_dual_pin(uint8_t n, TwiRoute r, TwiSignal s) {
    if (!twi_route_exists(n, r)) return {};
    const uint8_t off = static_cast<uint8_t>(s);
    if (n == 0) {
#if PORTMUX_USART0_gm == 0x07
        if (r == TwiRoute::alt3) return {'C', static_cast<uint8_t>(2 + off), true};
#endif
        if (r == TwiRoute::def) return {'C', static_cast<uint8_t>(2 + off), true};
        return {'C', static_cast<uint8_t>(6 + off), package_pins >= 48};
    }
    if (r == TwiRoute::def) {
        return {'B', static_cast<uint8_t>(2 + off), package_pins >= 48};
    }
    return {'B', static_cast<uint8_t>(6 + off), package_pins >= 64};
}

/// Does this package bond both dual pins of this route? (What a Dual
/// mode client needs.)
constexpr bool twi_has_dual(uint8_t n, TwiRoute r) {
    return twi_dual_pin(n, r, TwiSignal::sda).bonded &&
           twi_dual_pin(n, r, TwiSignal::scl).bonded;
}

// ---- the knobs (29.5.1 - 29.5.5, 29.5.10 - 29.5.11) -------------------------

/// CTRLA/DUALCTRL.INPUTLVL: the input voltage transition level.
enum class TwiInputLevel : uint8_t { i2c = 0, smbus = 1 };

/// CTRLA.SDASETUP: how many peripheral clocks the client stretches SCL
/// to guarantee the setup time of its SDA output (29.5.1; the DA
/// clarification 3.2 restates it as the clock-hold time). Every default
/// of this driver is eight, not the reset value's four: above 16 MHz four
/// clocks are shorter than the I2C specification's Standard-mode data
/// setup (250 ns), and on the wire they are not enough - a transmitting
/// client whose SDA must fall as it releases its stretch (it holds SDA
/// through the stretch at the served byte's bit 6: after a byte with bit
/// 6 set, before one whose first bit is 0) moves SDA as SCL rises,
/// within 146 ns of it, and drops out of the read
/// (docs/avrxt/twi.md, "The client's data setup"). The cost is four
/// clocks more of stretch where the client releases SCL itself.
enum class TwiSdaSetup : uint8_t { cycles4 = 0, cycles8 = 1 };

/// CTRLA/DUALCTRL.SDAHOLD, named in true nanoseconds. The DA silicon
/// swaps the 50 ns and 300 ns selections (DS80000882C 2.14.2) and
/// twi_sdahold_bits() undoes that, so this enum means the same thing on
/// both families.
enum class TwiSdaHold : uint8_t { off = 0, ns50 = 1, ns300 = 2, ns500 = 3 };

/// The SDAHOLD field value that really produces this hold time here.
constexpr uint8_t twi_sdahold_code(TwiSdaHold h) {
    if constexpr (erratum_da_twi_sdahold_swap) {
        // DA errata 2.14.2: use the 50 ns selection for 300 ns and vice versa.
        if (h == TwiSdaHold::ns50) return static_cast<uint8_t>(TwiSdaHold::ns300);
        if (h == TwiSdaHold::ns300) return static_cast<uint8_t>(TwiSdaHold::ns50);
    }
    return static_cast<uint8_t>(h);
}

/// The hold time a SDAHOLD field value really produces (the inverse of
/// the line above - the swap is its own inverse).
constexpr TwiSdaHold twi_sdahold_of(uint8_t code) {
    return static_cast<TwiSdaHold>(twi_sdahold_code(static_cast<TwiSdaHold>(code & 0x03u)));
}

/// The CTRLA bits for a hold time (already in place, bits 3:2).
constexpr uint8_t twi_sdahold_bits(TwiSdaHold h) {
    return static_cast<uint8_t>(twi_sdahold_code(h) << TWI_SDAHOLD_gp);
}

/// MCTRLA.TIMEOUT: the SMBus inactive-bus supervisor. A non-zero value
/// puts the bus state machine back to Idle after that much silence. The
/// AVR DA/DB derive its time from MBAUD (DS40002247B 29.3.3.1); the AVR
/// EA counts it in CLKCTRL.MCLKTIMEBASE clocks a microsecond (DS40002443A
/// 27.3.3.1) - at TIMEBASE 0, its reset value, a setting no longer means
/// microseconds (the 200 us one measured at about 200 CLK_PER cycles from
/// the last bus activity, docs/avrxt/twi.md) - and there brio's clock
/// writes TIMEBASE at every init
/// and rate change (avrxt/clock.hpp's ClockTimebase), so the names are
/// microseconds on both.
enum class TwiTimeout : uint8_t { disabled = 0, us50 = 1, us100 = 2, us200 = 3 };

/// MCTRLB.ACKACT / SCTRLB.ACKACT: what the next command sends.
enum class TwiAck : uint8_t { ack = 0, nack = 1 };

/// MCTRLB.MCMD (table 29-2): the host's strobes. Every one of them
/// executes the acknowledge action first.
enum class TwiHostCmd : uint8_t {
    none = 0,           ///< reserved: writing it does nothing
    repeat_start = 1,   ///< ACKACT, then a repeated START
    recv_trans = 2,     ///< ACKACT, then a byte read (R) / a byte write (W)
    stop = 3,           ///< ACKACT, then a STOP
};

/// SCTRLB.SCMD (table 29-3): the client's strobes.
enum class TwiClientCmd : uint8_t {
    none = 0,           ///< no action
    complete = 2,       ///< COMPTRANS: ACKACT, then wait for any (repeated) START
    response = 3,       ///< RESPONSE: ACKACT, then the next byte
};

/// MSTATUS.BUSSTATE (29.5.6, figure 29-4).
enum class TwiBusState : uint8_t { unknown = 0, idle = 1, owner = 2, busy = 3 };

// ---- the baud arithmetic (29.3.2.2.1) ---------------------------------------

/// The three bus speed classes of this peripheral. Fast-mode Plus needs
/// CTRLA.FMPEN as well - it is what changes the pads (x10 drive instead
/// of the slew limit, 29.3.3.1), the divider knows nothing about it.
enum class I2cSpeed : uint8_t {
    standard_100k,   ///< Sm, up to 100 kHz
    fast_400k,       ///< Fm, up to 400 kHz
    fast_plus_1m,    ///< Fm+, up to 1 MHz - requires FMPEN
};

constexpr uint32_t twi_scl_hz(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 100'000u;
        case I2cSpeed::fast_400k: return 400'000u;
        default: return 1'000'000u;
    }
}

/// The rise-time budget the BAUD calculation charges to the bus: the
/// I2C specification's maximum tR for the mode. The real bus is faster
/// with stiff pull-ups, which makes the real SCL run a little above the
/// value this budget predicts - measure it, do not assume it
/// (twi_scl_hz_at() takes the rise time as an argument for that reason).
constexpr uint32_t twi_rise_budget_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 1000u;
        case I2cSpeed::fast_400k: return 300u;
        default: return 120u;
    }
}

/// The fall-time budget the calculation charges to the bus: the I2C
/// specification's maximum tOF for the mode. It matters because the SCL
/// low time the pins really show is the register's (BAUD + 5) clocks
/// minus the fall (equation 29-4) - charge nothing for it and the low
/// period lands below the mode's floor by exactly tOF, which the bench
/// measures. Fast-mode Plus drives the pads ten times harder, and its
/// budget is correspondingly smaller.
constexpr uint32_t twi_fall_budget_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 300u;
        case I2cSpeed::fast_400k: return 300u;
        default: return 120u;
    }
}

/// The specified minimum SCL low time of the mode (29.3.2.2.1 step 3).
constexpr uint32_t twi_low_min_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::standard_100k: return 4700u;
        case I2cSpeed::fast_400k: return 1300u;
        default: return 500u;
    }
}

/// Does this speed require Fast-mode Plus pads?
constexpr bool twi_needs_fm_plus(I2cSpeed s) { return s == I2cSpeed::fast_plus_1m; }

/// The SCL low phase the host drives for this MBAUD at a speed, in
/// CLK_PER: equation 29-4's BAUD + 5 on the AVR DA/DB, whatever the speed;
/// on the AVR EA the duty its speed sets (device_tables.hpp's twi_ea_scl):
/// BAUD + 6 in Sm, plus min(5, BAUD) in Fm (the host sets FMEN with that
/// speed) and min(8, BAUD + 2) in Fm+ (FMPEN). What a pulse-width meter on
/// the SCL pin reads is this less the bus's fall.
constexpr uint16_t twi_low_ticks(uint8_t baud, I2cSpeed s = I2cSpeed::standard_100k) {
    if constexpr (twi_ea_scl) {
        const uint16_t b = baud;
        if (s == I2cSpeed::fast_400k) return static_cast<uint16_t>(b + 6u + (b < 5u ? b : 5u));
        if (s == I2cSpeed::fast_plus_1m) {
            return static_cast<uint16_t>(b + 6u + (b + 2u < 8u ? b + 2u : 8u));
        }
        return static_cast<uint16_t>(b + 6u);
    } else {
        (void)s;
        return static_cast<uint16_t>(baud + 5u);
    }
}

/// The smallest MBAUD that makes a regular SCL: none below 4 with FMPEN
/// off and below 2 with it on, on the AVR EA (measured, twi_ea_scl); every
/// value on the AVR DA/DB.
constexpr uint8_t twi_baud_min(I2cSpeed s) {
    if constexpr (twi_ea_scl) return s == I2cSpeed::fast_plus_1m ? 2u : 4u;
    else return 0u;
}

/**
 * MBAUD for a speed at a peripheral clock - the chapter's own three-step
 * calculation (29.3.2.2.1), with the bus's rise and fall times as
 * arguments because that is what the equations take (on the AVR DA/DB;
 * the AVR EA's own duty takes the branch the comment inside describes):
 *   1. equation 29-3, BAUD = f_CLK/(2 f_SCL) - (5 + f_CLK tR / 2);
 *   2. equation 29-4, tLOW = (BAUD + 5)/f_CLK - tOF;
 *   3. if that tLOW is below the mode's floor, equation 29-5,
 *      BAUD = f_CLK (tLOW_mode + tOF) - 5.
 *
 * `rise_ns` and `fall_ns` describe this bus; 0 means "charge the mode's
 * specification maximum", which is the safe default and the only choice
 * a driver can make on its own. Declaring the real numbers of a stiff
 * bus buys speed back: they only ever appear as terms that lengthen the
 * period, so a smaller pair means a faster bus - and the floor check of
 * step 3 keeps it legal. The rounding is deliberately one-sided: the
 * first term and step 3 round up, the rise term down, all three of
 * which lengthen the period.
 *
 * Empty when the register cannot hold the solution: a BAUD below 0
 * (the divider cannot go that fast at this clock - even BAUD = 0 gives
 * a slower SCL than asked, and a speed is never approximated in
 * silence) or above 255 (nor that slow). Empty too at a clock of 0,
 * and for Fm+ at a CLK_PER below twi_fm_plus_min_clk_hz (the AVR DA/DB's
 * tables: 1 MHz at 10 MHz; the AVR EA's: over 12 MHz).
 */
constexpr std::optional<uint8_t> twi_baud_for(uint32_t clk_hz, I2cSpeed s,
                                              uint32_t rise_ns = 0, uint32_t fall_ns = 0) {
    if (clk_hz == 0) return {};
    if (s == I2cSpeed::fast_plus_1m && clk_hz < twi_fm_plus_min_clk_hz) return {};
    if (rise_ns == 0) rise_ns = twi_rise_budget_ns(s);
    if (fall_ns == 0) fall_ns = twi_fall_budget_ns(s);
    const uint32_t f_scl = twi_scl_hz(s);
    const uint64_t rise = static_cast<uint64_t>(clk_hz) * rise_ns / 2'000'000'000ull;
    const int32_t first = static_cast<int32_t>((clk_hz + 2 * f_scl - 1) / (2 * f_scl));
    int32_t baud = first - 5 - static_cast<int32_t>(rise);
    if (baud < 0) return {};
    if constexpr (twi_ea_scl) {
        // The AVR EA (27.3.2.2.1, its duty measured): BAUD from equation
        // 2, raised to the smallest that makes a regular clock, then to
        // the smallest whose LOW phase covers the mode's floor plus the
        // fall - the inverse of twi_low_ticks() at this speed (the
        // chapter's equation 4, written for its own duty).
        if (baud < twi_baud_min(s)) baud = twi_baud_min(s);
        const int32_t need = static_cast<int32_t>(
            (static_cast<uint64_t>(clk_hz) * (twi_low_min_ns(s) + fall_ns) + 999'999'999ull) /
            1'000'000'000ull);
        if (static_cast<int32_t>(twi_low_ticks(static_cast<uint8_t>(baud > 255 ? 255 : baud), s)) <
            need) {
            int32_t b;
            if (s == I2cSpeed::fast_400k) b = need - 11 >= 5 ? need - 11 : (need - 6 + 1) / 2;
            else if (s == I2cSpeed::fast_plus_1m) b = need - 14 >= 6 ? need - 14 : (need - 8 + 1) / 2;
            else b = need - 6;
            baud = b > baud ? b : baud;
        }
        if (baud > 255) return {};
        return static_cast<uint8_t>(baud);
    }
    // tLOW = (BAUD + 5)/f_CLK - tOF, in nanoseconds, against the floor.
    const uint64_t low_ns = static_cast<uint64_t>(baud + 5) * 1'000'000'000ull / clk_hz;
    if (low_ns < static_cast<uint64_t>(twi_low_min_ns(s)) + fall_ns) {
        const uint64_t need = (static_cast<uint64_t>(clk_hz) *
                                   (twi_low_min_ns(s) + fall_ns) +
                               999'999'999ull) / 1'000'000'000ull;
        baud = static_cast<int32_t>(need) - 5;
        if (baud < 0) baud = 0;
    }
    if (baud > 255) return {};
    return static_cast<uint8_t>(baud);
}

/// The SCL period this MBAUD produces, in peripheral clock ticks, on a
/// bus whose rise time is `t_rise_ns` (equation 29-2 rearranged). With
/// t_rise_ns = 0 this is the fastest the pair can possibly run: the
/// floor a frequency meter must never read below.
constexpr uint32_t twi_period_ticks(uint32_t clk_hz, uint8_t baud, uint32_t t_rise_ns) {
    return 10u + 2u * baud +
           static_cast<uint32_t>(static_cast<uint64_t>(clk_hz) * t_rise_ns / 1'000'000'000ull);
}

/// The SCL frequency this MBAUD produces at a peripheral clock, on a
/// bus whose rise time is `t_rise_ns` (equation 29-2).
constexpr uint32_t twi_scl_hz_at(uint32_t clk_hz, uint8_t baud, uint32_t t_rise_ns) {
    const uint32_t ticks = twi_period_ticks(clk_hz, baud, t_rise_ns);
    return ticks ? clk_hz / ticks : 0;
}

/// CLK_PER must be at least four times f_SCL for the bus error detector
/// (29.5.6) and the client Stop interrupt (29.5.10) to work.
constexpr bool twi_clock_ok(uint32_t clk_hz, I2cSpeed s) {
    return clk_hz >= 4u * twi_scl_hz(s);
}

// ---- the configuration ------------------------------------------------------

/// Everything one instance is configured with. The host half, the
/// client half and the dual-mode client are independent: an instance
/// may be a host, a client, or both at once (29.3.3.4 - "combined" when
/// they share the route's main pins, "dual" when the client moves to
/// the route's second pair).
struct TwiConfig {
    TwiRoute route = TwiRoute::def;

    // CTRLA - shared by the host and by a client that is not in Dual mode.
    TwiInputLevel input_level = TwiInputLevel::i2c;
    TwiSdaSetup sda_setup = TwiSdaSetup::cycles8;
    TwiSdaHold sda_hold = TwiSdaHold::off;
    bool fm_plus = false;
    bool debug_run = false;             ///< DBGCTRL.DBGRUN

    // MCTRLA / MBAUD.
    bool host = true;
    I2cSpeed speed = I2cSpeed::standard_100k;
    /// The bus's own rise and fall times, in nanoseconds; 0 = charge the
    /// mode's specification maximum. They enter equations 29-3 and 29-5
    /// and nothing else - see twi_baud_for().
    uint16_t rise_ns = 0;
    uint16_t fall_ns = 0;
    TwiTimeout timeout = TwiTimeout::disabled;
    bool quick_command = false;         ///< QCEN: the address packet is the transaction
    bool host_smart = false;            ///< MCTRLA.SMEN
    bool read_interrupt = false;        ///< RIEN
    bool write_interrupt = false;       ///< WIEN

    // SCTRLA / SADDR / SADDRMASK.
    bool client = false;
    uint8_t address = 0;                ///< 7-bit, unshifted
    bool general_call = false;          ///< SADDR bit 0: also answer address 0x00
    uint8_t address_mask = 0;           ///< SADDRMASK[7:1], 7-bit
    bool second_address = false;        ///< ADDREN: the mask field is a second address
    bool promiscuous = false;           ///< PMEN: answer every address
    bool client_smart = false;          ///< SCTRLA.SMEN
    bool data_interrupt = false;        ///< DIEN
    bool address_interrupt = false;     ///< APIEN
    bool stop_interrupt = false;        ///< PIEN: let a STOP raise APIF too

    // DUALCTRL - the client on the route's second pin pair, with its own
    // copies of the CTRLA knobs (SDASETUP stays the shared one).
    bool dual = false;
    TwiInputLevel dual_input_level = TwiInputLevel::i2c;
    TwiSdaHold dual_sda_hold = TwiSdaHold::off;
    bool dual_fm_plus = false;
};

/// Is this configuration legal on this package?
///  - the route must exist here;
///  - Fast-mode Plus needs its pads: a 1 MHz speed without FMPEN is
///    refused rather than run on slew-limited drivers (29.3.3.1);
///  - a Dual mode client needs a bonded dual pair, and needs the client
///    enabled at all;
///  - a 7-bit address and a 7-bit mask are 7 bits;
///  - an instance that enables neither half has nothing to do.
template <uint8_t n>
constexpr bool twi_config_valid(const TwiConfig& c) {
    if (n >= twi_count) return false;
    if (!twi_route_exists(n, c.route)) return false;
    if (twi_needs_fm_plus(c.speed) && !c.fm_plus) return false;
    if (c.dual && (!c.client || !twi_has_dual(n, c.route))) return false;
    if (c.address > 0x7Fu || c.address_mask > 0x7Fu) return false;
    if (!c.host && !c.client) return false;
    return true;
}

// ---- the resource -----------------------------------------------------------

template <uint8_t n>
class Twi {
    static_assert(n <= 1, "the AVR DA/DB carry TWI0 and TWI1, the AVR EA TWI0 alone");
    static_assert(n < twi_count,
                  "this part does not carry this TWI instance (TWI1 arrives with the "
                  "AVR DA/DB's 32-pin step; the AVR EA has TWI0 alone)");

public:
    Twi() = delete;

    static constexpr uint8_t index = n;

    // ---- the route table of this instance --------------------------------

    static constexpr bool has_route(TwiRoute r) { return twi_route_exists(n, r); }
    static constexpr TwiPin sda(TwiRoute r) { return twi_pin(n, r, TwiSignal::sda); }
    static constexpr TwiPin scl(TwiRoute r) { return twi_pin(n, r, TwiSignal::scl); }
    static constexpr TwiPin dual_sda(TwiRoute r) { return twi_dual_pin(n, r, TwiSignal::sda); }
    static constexpr TwiPin dual_scl(TwiRoute r) { return twi_dual_pin(n, r, TwiSignal::scl); }
    static constexpr bool has_dual(TwiRoute r) { return twi_has_dual(n, r); }

    /// The route in force since the last init()/release().
    static TwiRoute route() { return route_; }

    // ---- configuration ---------------------------------------------------

    /// Compile-time form: what this package cannot bond is refused here.
    template <TwiConfig cfg>
    static bool init(uint32_t clk_per_hz) {
        static_assert(twi_route_exists(n, cfg.route),
                      "this package does not bond this TWI route (TWI1 ALT2 needs "
                      "48 pins; TWI1 itself needs 32)");
        static_assert(twi_config_valid<n>(cfg),
                      "this TWI configuration is not legal on this package: a Dual "
                      "mode client needs a bonded dual pin pair and an enabled "
                      "client, Fast-mode Plus needs CTRLA.FMPEN, addresses are 7 "
                      "bits, and an instance with neither half enabled does nothing");
        return init(cfg, clk_per_hz);
    }

    /// Run-time form. Stops both halves, routes and prepares the pins
    /// (errata 2.15.1/2.14.1: OUT cleared before the peripheral takes
    /// them), writes the whole register set, then enables what the
    /// config asks for and declares the bus idle. False (and nothing
    /// programmed) when the config is not legal on this package or the
    /// speed cannot be reached at this clock.
    static bool init(const TwiConfig& cfg, uint32_t clk_per_hz) {
        if (!twi_config_valid<n>(cfg)) return false;
        const auto baud = twi_baud_for(clk_per_hz, cfg.speed, cfg.rise_ns, cfg.fall_ns);
        if (cfg.host && !baud) return false;
        rise_ns_ = cfg.rise_ns;
        fall_ns_ = cfg.fall_ns;
        auto& t = regs();
        t.MCTRLA = 0;                       // both halves off: the pins go back to PORT
        t.SCTRLA = 0;
        t.DUALCTRL = 0;
        setup_pins(cfg);
        t.CTRLA = ctrla_byte(cfg);
        t.DBGCTRL = cfg.debug_run ? TWI_DBGRUN_bm : 0;
        if (cfg.dual) t.DUALCTRL = dualctrl_byte(cfg);
        if (cfg.client) {
            t.SADDR = static_cast<uint8_t>((cfg.address << 1) | (cfg.general_call ? 1u : 0u));
            t.SADDRMASK = static_cast<uint8_t>((cfg.address_mask << 1) |
                                               (cfg.second_address ? 1u : 0u));
            t.SSTATUS = static_cast<uint8_t>(TWI_DIF_bm | TWI_APIF_bm | TWI_COLL_bm |
                                             TWI_BUSERR_bm);
            t.SCTRLA = sctrla_byte(cfg);
        }
        if (cfg.host) {
            t.MBAUD = *baud;
            speed_ = cfg.speed;
            t.MSTATUS = static_cast<uint8_t>(TWI_RIF_bm | TWI_WIF_bm | TWI_ARBLOST_bm |
                                             TWI_BUSERR_bm);
            t.MCTRLA = mctrla_byte(cfg);
            force_idle();                   // 29.3.2.1.1: the bus is ours to declare idle
        }
        clk_per_hz_ = clk_per_hz;
        refresh_reachable();
        return true;
    }

    /// Stop the instance and hand its pins back: both halves disabled,
    /// dual mode off, interrupts off, every pin this driver routed left
    /// an input with OUT = 0 (the state the erratum wants of the next
    /// owner), PORTMUX back to DEFAULT. The TWI has no pinless route, so
    /// DEFAULT - the reset code - is as far back as a release can go.
    static void release() {
        auto& t = regs();
        t.MCTRLA = 0;
        t.SCTRLA = 0;
        t.DUALCTRL = 0;
        t.CTRLA = 0;
        t.DBGCTRL = 0;
        quiet_pins(route_, true);
        write_route(TwiRoute::def);
        route_ = TwiRoute::def;
    }

    // ---- CTRLA (29.5.1) --------------------------------------------------

    /// The shared knobs. The chapter wants them written before the
    /// halves are enabled (29.3.2.1), so each of these verbs takes the
    /// enabled halves down and puts them back - which is free at
    /// configuration time and destructive in the middle of a tenure.
    static void input_level(TwiInputLevel l) {
        with_halves_down([l] {
            ctrla_bits(TWI_INPUTLVL_bm, l == TwiInputLevel::smbus);
        });
    }
    static TwiInputLevel input_level() {
        return (regs().CTRLA & TWI_INPUTLVL_bm) ? TwiInputLevel::smbus : TwiInputLevel::i2c;
    }

    static void sda_setup(TwiSdaSetup s) {
        with_halves_down([s] {
            ctrla_bits(TWI_SDASETUP_bm, s == TwiSdaSetup::cycles8);
        });
    }
    static TwiSdaSetup sda_setup() {
        return (regs().CTRLA & TWI_SDASETUP_bm) ? TwiSdaSetup::cycles8 : TwiSdaSetup::cycles4;
    }

    static void sda_hold(TwiSdaHold h) {
        with_halves_down([h] {
            regs().CTRLA = static_cast<uint8_t>((regs().CTRLA & ~TWI_SDAHOLD_gm) |
                                                twi_sdahold_bits(h));
        });
    }
    /// The hold time in force, in true nanoseconds (the DA swap undone).
    static TwiSdaHold sda_hold() {
        return twi_sdahold_of(static_cast<uint8_t>((regs().CTRLA & TWI_SDAHOLD_gm) >>
                                                   TWI_SDAHOLD_gp));
    }
    /// The raw SDAHOLD field, for a caller that wants to see the swap.
    static uint8_t sda_hold_code() {
        return static_cast<uint8_t>((regs().CTRLA & TWI_SDAHOLD_gm) >> TWI_SDAHOLD_gp);
    }

    static void fm_plus(bool on) { with_halves_down([on] { ctrla_bits(TWI_FMPEN_bm, on); }); }
    static bool fm_plus() { return (regs().CTRLA & TWI_FMPEN_bm) != 0; }

    /// CTRLA.FMEN, the AVR EA's Fast-mode duty cycle for the host
    /// (DS40002443A 27.5.1; no effect on a client or under FMPEN). Only
    /// where the bit exists (device_tables.hpp's twi_fmen_bm).
    static void fm_duty(bool on)
        requires(twi_fmen_bm != 0)
    {
        with_halves_down([on] { ctrla_bits(twi_fmen_bm, on); });
    }
    static bool fm_duty()
        requires(twi_fmen_bm != 0)
    {
        return (regs().CTRLA & twi_fmen_bm) != 0;
    }

    // ---- DUALCTRL (29.5.2) -----------------------------------------------

    /// Dual mode: the client moves to the route's second pin pair and
    /// takes its own copies of INPUTLVL/SDAHOLD/FMPEN. False when this
    /// package does not bond that pair.
    static bool dual_mode(bool on, TwiInputLevel lvl = TwiInputLevel::i2c,
                          TwiSdaHold hold = TwiSdaHold::off, bool fmp = false) {
        if (on && !twi_has_dual(n, route_)) return false;
        if (on) quiet_pins(route_, false, true);
        regs().DUALCTRL = on ? static_cast<uint8_t>(TWI_ENABLE_bm |
                                                    (lvl == TwiInputLevel::smbus ? TWI_INPUTLVL_bm : 0) |
                                                    twi_sdahold_bits(hold) |
                                                    (fmp ? TWI_FMPEN_bm : 0))
                             : 0;
        return true;
    }
    static bool dual_mode() { return (regs().DUALCTRL & TWI_ENABLE_bm) != 0; }

    // ---- DBGCTRL (29.5.3) ------------------------------------------------

    static void debug_run(bool on) { regs().DBGCTRL = on ? TWI_DBGRUN_bm : 0; }
    static bool debug_run() { return (regs().DBGCTRL & TWI_DBGRUN_bm) != 0; }

    // ---- MCTRLA (29.5.4) -------------------------------------------------

    static void host_enable(bool on) { mctrla_bits(TWI_ENABLE_bm, on); }
    static bool host_enabled() { return (regs().MCTRLA & TWI_ENABLE_bm) != 0; }

    static void enable_read_interrupt(bool on) { mctrla_bits(TWI_RIEN_bm, on); }
    static void enable_write_interrupt(bool on) { mctrla_bits(TWI_WIEN_bm, on); }
    static uint8_t host_interrupts() {
        return static_cast<uint8_t>(regs().MCTRLA & (TWI_RIEN_bm | TWI_WIEN_bm));
    }

    /// QCEN: the address packet alone is the transaction - no data byte
    /// is exchanged and RIF or WIF is set by the direction bit
    /// (29.3.3.5). Software still has to issue the STOP.
    static void quick_command(bool on) { mctrla_bits(TWI_QCEN_bm, on); }
    static bool quick_command() { return (regs().MCTRLA & TWI_QCEN_bm) != 0; }

    /// The SMBus inactive-bus supervisor. The AVR DA/DB's 29.3.3.1
    /// recommends writing MBAUD first, the counter derived from it; the
    /// AVR EA's counts MCLKTIMEBASE clocks (TwiTimeout).
    static void timeout(TwiTimeout t) {
        regs().MCTRLA = static_cast<uint8_t>((regs().MCTRLA & ~TWI_TIMEOUT_gm) |
                                             static_cast<uint8_t>(static_cast<uint8_t>(t)
                                                                  << TWI_TIMEOUT_gp));
    }
    static TwiTimeout timeout() {
        return static_cast<TwiTimeout>((regs().MCTRLA & TWI_TIMEOUT_gm) >> TWI_TIMEOUT_gp);
    }

    /// Host Smart mode: the acknowledge action goes out as soon as
    /// MDATA is read, so a receiving handler needs no MCMD at all.
    static void host_smart(bool on) { mctrla_bits(TWI_SMEN_bm, on); }
    static bool host_smart() { return (regs().MCTRLA & TWI_SMEN_bm) != 0; }

    // ---- MCTRLB (29.5.5) -------------------------------------------------

    /// ACKACT and MCMD in one store - the register description says they
    /// may be written together and that the acknowledge action is taken
    /// first (table 29-2 note 1).
    ///
    /// FLUSH is deliberately absent: DB errata 2.15.2 / DA 2.14.3 say a
    /// flush can leave the host stuck in the Unknown bus state on every
    /// silicon revision. recover() is the documented work-around.
    [[gnu::always_inline]] static void host_command(TwiHostCmd cmd, TwiAck ack = TwiAck::ack) {
        regs().MCTRLB = static_cast<uint8_t>((ack == TwiAck::nack ? TWI_ACKACT_bm : 0) |
                                             static_cast<uint8_t>(cmd));
    }
    /// ACKACT alone (what Smart mode will send on the next MDATA read).
    [[gnu::always_inline]] static void ack_action(TwiAck a) {
        regs().MCTRLB = (a == TwiAck::nack) ? TWI_ACKACT_bm : 0;
    }

    /// The work-around for a wedged host: an ENABLE cycle (which is what
    /// the errata prescribe instead of FLUSH), then the bus declared
    /// idle again - an ENABLE cycle leaves BUSSTATE Unknown (29.3.2.2.2).
    /// Inline: the host's interrupt body calls it on a bus error.
    [[gnu::always_inline]] static void recover() {
        const uint8_t m = regs().MCTRLA;
        regs().MCTRLA = static_cast<uint8_t>(m & ~TWI_ENABLE_bm);
        regs().MCTRLA = m;
        force_idle();
    }

    // ---- the stuck wire (not the peripheral) -------------------------------

    /// What unstick() returns when SDA never came back high
    /// (util/i2c_bus.hpp's i2c_unstick_short).
    static constexpr uint8_t unstick_failed = i2c_unstick_short;
    /// What unstick() returns when SCL read low before a pulse or at a release
    /// (util/i2c_bus.hpp's i2c_unstick_clock_held).
    static constexpr uint8_t unstick_clock_held = i2c_unstick_clock_held;
    /// The half period of unstick()'s bit-banged SCL, in microseconds
    /// (100 kHz - slow enough for any client that is worth recovering).
    static constexpr uint8_t unstick_half_us = 5;

    /**
     * The classic bus recovery, and the one thing recover() cannot do.
     *
     * recover() fixes this peripheral's own state machine. It cannot fix
     * the wire: a client interrupted in the middle of a byte (a reset
     * host, a glitch) goes on holding SDA low waiting for the clock
     * edges that would let it finish, and while SDA is low no host on
     * the bus can even produce a START. The remedy every I2C note gives
     * is mechanical - clock SCL up to nine times, which is one whole
     * byte plus its acknowledge, so the stuck client runs out of bits
     * and releases the line, then issue a STOP to put every device back
     * into a defined state.
     *
     * Both halves are taken down first, so the pins belong to PORT
     * again, and the bit-bang is open drain by hand: DIRSET over a clear
     * OUT bit pulls a line down, DIRCLR lets the pull-up take it back. A
     * line is never driven high - this is a shared bus. The pins are
     * left inputs with OUT = 0 (errata 2.15.1 / 2.14.1 hygiene) and the
     * halves are put back exactly as they were, with the bus declared
     * Idle again when the host is among them.
     *
     * Returns how many SCL pulses SDA needed (0 when it was already
     * high - the healthy case, which costs only the closing STOP) or
     * `unstick_failed` when it never came back inside `max_pulses`: a
     * line held low by something that is not counting clocks (a shorted
     * wire, a dead driver) is not a recoverable condition and the caller
     * has to be told so.
     *
     * THE CLOCK FIRST, AND AT EVERY RELEASE. With both halves down and
     * both lines released, half a bit is let pass for the pull-up and SCL
     * is read, and read again after each pulse's release and before the
     * STOP's SDA rise: low, it is held by something no pulse of ours moves
     * (a client stretching, a short, another host mid-tenure), and the
     * answer is `unstick_clock_held` - the pulses stopped, no STOP. The halves go
     * back as they were and the bus is not declared Idle: the host's
     * ENABLE cycle leaves BUSSTATE Unknown (29.3.2.2.2), so it starts again
     * once the bus monitor sees a STOP or the inactive-bus time-out, or
     * when recover() declares the bus Idle once the clock is free.
     *
     * The policy above this is split. Noticing that a transaction is
     * stuck is the timed arbiter's (util/bus_master.hpp's timeout_ticks,
     * which calls recover(), not this); deciding to spend this on the
     * wire is the application's and is not built (design/i2c-bus.md).
     */
    static uint8_t unstick(uint8_t max_pulses = 9) {
        const TwiPin sda_p = twi_pin(n, route_, TwiSignal::sda);
        const TwiPin scl_p = twi_pin(n, route_, TwiSignal::scl);
        if (!sda_p.bonded || !scl_p.bonded) return unstick_failed;
        if (!port_exists(sda_p.port) || !port_exists(scl_p.port)) return unstick_failed;

        const uint8_t m = regs().MCTRLA;
        const uint8_t s = regs().SCTRLA;
        regs().MCTRLA = static_cast<uint8_t>(m & ~TWI_ENABLE_bm);
        regs().SCTRLA = static_cast<uint8_t>(s & ~TWI_ENABLE_bm);

        volatile PORT_t& sda_port = port_by_letter(sda_p.port);
        volatile PORT_t& scl_port = port_by_letter(scl_p.port);
        const uint8_t sda_bm = static_cast<uint8_t>(1u << sda_p.pin);
        const uint8_t scl_bm = static_cast<uint8_t>(1u << scl_p.pin);
        sda_port.OUTCLR = sda_bm;           // the low level of every pull below
        scl_port.OUTCLR = scl_bm;
        sda_port.DIRCLR = sda_bm;           // released: the pull-up owns the line
        scl_port.DIRCLR = scl_bm;

        const uint8_t cpu = cycles_per_us(clk_per_hz_ ? clk_per_hz_ : 1'000'000u);
        delay_us_runtime(cpu, unstick_half_us);
        if ((scl_port.IN & scl_bm) == 0) {
            regs().SCTRLA = s;
            regs().MCTRLA = m;
            return unstick_clock_held;
        }
        uint8_t pulses = 0;
        bool held = false;
        while ((sda_port.IN & sda_bm) == 0 && pulses < max_pulses) {
            scl_port.DIRSET = scl_bm;       // SCL low
            delay_us_runtime(cpu, unstick_half_us);
            scl_port.DIRCLR = scl_bm;       // and back to the pull-up
            delay_us_runtime(cpu, unstick_half_us);
            if ((scl_port.IN & scl_bm) == 0) {   // held at a release: not ours to clock
                held = true;
                break;
            }
            ++pulses;
        }

        // The closing STOP, with SCL high throughout: SDA pulled low, then
        // released - the rise against a high SCL that every device reads as
        // Stop. No clock is given for it. The pulses end at the first high
        // SDA, which may be a one inside the byte the client was left in, and
        // one more fall of SCL would have it drive its next bit: a zero there
        // holds SDA low where the Stop should rise. SCL is read before that
        // rise: held low, no Stop was made.
        if (!held) {
            sda_port.DIRSET = sda_bm;
            delay_us_runtime(cpu, unstick_half_us);
            held = (scl_port.IN & scl_bm) == 0;
            sda_port.DIRCLR = sda_bm;
            delay_us_runtime(cpu, unstick_half_us);
        }
        const bool freed = (sda_port.IN & sda_bm) != 0;

        regs().SCTRLA = s;
        regs().MCTRLA = m;
        if (held) {
            return unstick_clock_held;      // the bus not declared Idle (the comment above)
        }
        if (m & TWI_ENABLE_bm) force_idle();
        return freed ? pulses : unstick_failed;
    }

    // ---- MSTATUS (29.5.6) ------------------------------------------------

    static uint8_t host_status() { return regs().MSTATUS; }
    static bool read_flag() { return (regs().MSTATUS & TWI_RIF_bm) != 0; }
    static bool write_flag() { return (regs().MSTATUS & TWI_WIF_bm) != 0; }
    static bool clock_hold() { return (regs().MSTATUS & TWI_CLKHOLD_bm) != 0; }
    /// The last acknowledge bit the client sent: true = NACK.
    static bool rx_nack() { return (regs().MSTATUS & TWI_RXACK_bm) != 0; }
    static bool arbitration_lost() { return (regs().MSTATUS & TWI_ARBLOST_bm) != 0; }
    static bool bus_error() { return (regs().MSTATUS & TWI_BUSERR_bm) != 0; }
    [[gnu::always_inline]] static TwiBusState bus_state() {
        return static_cast<TwiBusState>(regs().MSTATUS & TWI_BUSSTATE_gm);
    }

    /// Write-one-to-clear, as a plain store of exactly the named bits -
    /// an RMW would write back every flag it read (and BUSSTATE with
    /// them). Only 0x1 in the BUSSTATE field has an effect, so a clear
    /// never moves the bus state by accident.
    [[gnu::always_inline]] static void clear_host_flags(uint8_t mask) { regs().MSTATUS = mask; }
    /// Force the bus state machine to Idle (the only value BUSSTATE
    /// accepts from software).
    [[gnu::always_inline]] static void force_idle() { regs().MSTATUS = TWI_BUSSTATE_IDLE_gc; }

    // ---- MBAUD / MADDR / MDATA (29.5.7 - 29.5.9) -------------------------

    /// MBAUD "must be written while the host is disabled" (29.5.7), so
    /// this verb takes the host down around the write and declares the
    /// bus idle again afterwards - an ENABLE cycle leaves BUSSTATE
    /// Unknown. Between tenures only: it destroys one in flight.
    static void set_baud(uint8_t v) {
        const uint8_t m = regs().MCTRLA;
        if (m & TWI_ENABLE_bm) {
            regs().MCTRLA = static_cast<uint8_t>(m & ~TWI_ENABLE_bm);
            regs().MBAUD = v;
            regs().MCTRLA = m;
            force_idle();
        } else {
            regs().MBAUD = v;
        }
    }
    static uint8_t baud() { return regs().MBAUD; }

    /// Writing MADDR issues the START (or the repeated START) and shifts
    /// the address packet out; bit 0 is the direction.
    [[gnu::always_inline]] static void address_write(uint8_t addr7) {
        regs().MADDR = static_cast<uint8_t>(addr7 << 1);
    }
    [[gnu::always_inline]] static void address_read(uint8_t addr7) {
        regs().MADDR = static_cast<uint8_t>((addr7 << 1) | 1u);
    }
    /// The raw register (reading it disturbs nothing, 29.5.8).
    static void maddr(uint8_t v) { regs().MADDR = v; }
    static uint8_t maddr() { return regs().MADDR; }

    /// MDATA is the shift register itself: a write commands a byte
    /// transmit, a read takes the received byte (and, in Smart mode,
    /// sends the acknowledge action).
    [[gnu::always_inline]] static void host_write(uint8_t v) { regs().MDATA = v; }
    [[gnu::always_inline]] static uint8_t host_read() { return regs().MDATA; }

    // ---- SCTRLA (29.5.10) ------------------------------------------------

    static void client_enable(bool on) { sctrla_bits(TWI_ENABLE_bm, on); }
    static bool client_enabled() { return (regs().SCTRLA & TWI_ENABLE_bm) != 0; }

    static void enable_data_interrupt(bool on) { sctrla_bits(TWI_DIEN_bm, on); }
    static void enable_address_interrupt(bool on) { sctrla_bits(TWI_APIEN_bm, on); }
    /// PIEN: without it a STOP does not raise APIF at all. Needs
    /// CLK_PER >= 4 x f_SCL (29.5.10).
    static void enable_stop_interrupt(bool on) { sctrla_bits(TWI_PIEN_bm, on); }
    static uint8_t client_interrupts() {
        return static_cast<uint8_t>(regs().SCTRLA & (TWI_DIEN_bm | TWI_APIEN_bm | TWI_PIEN_bm));
    }

    /// PMEN: answer every address on the bus (29.3.2.3).
    static void promiscuous(bool on) { sctrla_bits(TWI_PMEN_bm, on); }
    static bool promiscuous() { return (regs().SCTRLA & TWI_PMEN_bm) != 0; }

    /// Client Smart mode: touching SDATA clears DIF and continues the
    /// operation, so a handler needs no SCMD.
    static void client_smart(bool on) { sctrla_bits(TWI_SMEN_bm, on); }
    static bool client_smart() { return (regs().SCTRLA & TWI_SMEN_bm) != 0; }

    // ---- SCTRLB (29.5.11) ------------------------------------------------

    /// ACKACT and SCMD in one store (table 29-3 note 1: the acknowledge
    /// action is updated before the command triggers).
    static void client_command(TwiClientCmd cmd, TwiAck ack = TwiAck::ack) {
        regs().SCTRLB = static_cast<uint8_t>((ack == TwiAck::nack ? TWI_ACKACT_bm : 0) |
                                             static_cast<uint8_t>(cmd));
    }
    static void client_ack_action(TwiAck a) {
        regs().SCTRLB = (a == TwiAck::nack) ? TWI_ACKACT_bm : 0;
    }

    // ---- SSTATUS (29.5.12) -----------------------------------------------

    static uint8_t client_status() { return regs().SSTATUS; }
    static bool data_flag() { return (regs().SSTATUS & TWI_DIF_bm) != 0; }
    static bool address_flag() { return (regs().SSTATUS & TWI_APIF_bm) != 0; }
    static bool client_clock_hold() { return (regs().SSTATUS & TWI_CLKHOLD_bm) != 0; }
    /// The last acknowledge bit the host sent: true = NACK.
    static bool client_rx_nack() { return (regs().SSTATUS & TWI_RXACK_bm) != 0; }
    /// COLL: this client could not put a high bit (or a NACK) on SDA.
    static bool collision() { return (regs().SSTATUS & TWI_COLL_bm) != 0; }
    static bool client_bus_error() { return (regs().SSTATUS & TWI_BUSERR_bm) != 0; }
    /// DIR: true while the host is READING from this client.
    static bool host_reading() { return (regs().SSTATUS & TWI_DIR_bm) != 0; }
    /// AP: what raised APIF - an address match (true) or a STOP (false).
    static bool address_match() { return (regs().SSTATUS & TWI_AP_bm) != 0; }

    /// The write-one-to-clear client flags (DIF, APIF, COLL, BUSERR), as
    /// a plain store of exactly the named bits.
    static void clear_client_flags(uint8_t mask) { regs().SSTATUS = mask; }

    // ---- SADDR / SDATA / SADDRMASK (29.5.13 - 29.5.15) -------------------

    /// The client's own address, plus the General Call bit (SADDR[0]).
    static void client_address(uint8_t addr7, bool general_call = false) {
        regs().SADDR = static_cast<uint8_t>((addr7 << 1) | (general_call ? 1u : 0u));
    }
    static uint8_t client_address() { return static_cast<uint8_t>(regs().SADDR >> 1); }
    static bool general_call() { return (regs().SADDR & 0x01u) != 0; }

    /// SADDRMASK with ADDREN = 0: the set bits are the address bits the
    /// match logic ignores - an address range.
    static void address_mask(uint8_t mask7) {
        regs().SADDRMASK = static_cast<uint8_t>(mask7 << 1);
    }
    /// SADDRMASK with ADDREN = 1: a second exact address.
    static void second_address(uint8_t addr7) {
        regs().SADDRMASK = static_cast<uint8_t>((addr7 << 1) | 1u);
    }
    static uint8_t addrmask_field() { return static_cast<uint8_t>(regs().SADDRMASK >> 1); }
    static bool second_address_enabled() { return (regs().SADDRMASK & 0x01u) != 0; }

    static void client_write(uint8_t v) { regs().SDATA = v; }
    static uint8_t client_read() { return regs().SDATA; }

    // ---- ISR bodies (two vectors: TWIn_TWIM_vect, TWIn_TWIS_vect) --------

    /// What a host interrupt found. Nothing is cleared here: RIF/WIF
    /// clear when the handler writes MADDR, MDATA or MCMD (29.5.6), and
    /// a body that cleared them would eat the state its caller reads.
    struct HostIsr {
        uint8_t status;
        constexpr bool read_done() const { return (status & TWI_RIF_bm) != 0; }
        constexpr bool write_done() const { return (status & TWI_WIF_bm) != 0; }
        constexpr bool nack() const { return (status & TWI_RXACK_bm) != 0; }
        constexpr bool arbitration_lost() const { return (status & TWI_ARBLOST_bm) != 0; }
        constexpr bool bus_error() const { return (status & TWI_BUSERR_bm) != 0; }
        constexpr bool clock_hold() const { return (status & TWI_CLKHOLD_bm) != 0; }
        constexpr TwiBusState state() const {
            return static_cast<TwiBusState>(status & TWI_BUSSTATE_gm);
        }
    };
    [[gnu::always_inline]] static HostIsr take_host() { return {regs().MSTATUS}; }

    /// What a client interrupt found. Same discipline: DIF and APIF
    /// clear when the handler writes SCMD or touches SDATA (29.5.12).
    struct ClientIsr {
        uint8_t status;
        constexpr bool data() const { return (status & TWI_DIF_bm) != 0; }
        constexpr bool address_or_stop() const { return (status & TWI_APIF_bm) != 0; }
        constexpr bool is_address() const { return (status & TWI_AP_bm) != 0; }
        constexpr bool is_stop() const {
            return (status & TWI_APIF_bm) != 0 && (status & TWI_AP_bm) == 0;
        }
        constexpr bool host_reading() const { return (status & TWI_DIR_bm) != 0; }
        constexpr bool nack() const { return (status & TWI_RXACK_bm) != 0; }
        constexpr bool collision() const { return (status & TWI_COLL_bm) != 0; }
        constexpr bool bus_error() const { return (status & TWI_BUSERR_bm) != 0; }
        constexpr bool clock_hold() const { return (status & TWI_CLKHOLD_bm) != 0; }
    };
    [[gnu::always_inline]] static ClientIsr take_client() { return {regs().SSTATUS}; }

    // ---- registers, routing, clock ---------------------------------------

    static constexpr TWI_t& regs() {
#if defined(TWI1)
        if constexpr (n == 0) return TWI0;
        else return TWI1;
#else
        return TWI0;
#endif
    }

    /// PORTMUX position of this instance's route field (the device
    /// header's own group position, device_tables.hpp).
    static constexpr uint8_t route_gp() { return twi_route_gp(n); }

    static void write_route(TwiRoute r) {
        constexpr uint8_t gp = route_gp();
        constexpr uint8_t gm = twi_route_gm(n);
        PORTMUX.TWIROUTEA = static_cast<uint8_t>(
            (PORTMUX.TWIROUTEA & ~gm) | static_cast<uint8_t>(static_cast<uint8_t>(r) << gp));
    }

    /// The route bits as they read back.
    static TwiRoute routed() {
        constexpr uint8_t gp = route_gp();
        constexpr uint8_t gm = twi_route_gm(n);
        return static_cast<TwiRoute>((PORTMUX.TWIROUTEA & gm) >> gp);
    }

    /// The peripheral clock last seen by init() or a clock commit.
    static uint32_t clk_per_hz() { return clk_per_hz_; }
    /// Record the peripheral clock without reprogramming anything (the
    /// baud arithmetic reads it). init() does it itself; the half that
    /// joins an already-running instance uses this.
    static void note_clock(uint32_t hz) {
        clk_per_hz_ = hz;
        refresh_reachable();
    }
    /// Can the divider make `s` at the peripheral clock last seen and
    /// the bus timing declared - a BAUD the register holds, with the
    /// period at or above the request (twi_baud_for)? A speed that is
    /// not is refused by the host, never approximated: the
    /// fastest the divider goes is CLK_PER/10, so reachability implies
    /// the chapter's CLK_PER >= 4 x f_SCL (twi_clock_ok), the condition
    /// the bus error detector (29.5.6) and the client Stop interrupt
    /// (29.5.10) need. Cached per speed: recomputed whenever the clock
    /// or the timing moves, never at a request.
    static bool speed_ok(I2cSpeed s) {
        return ((reachable_ >> static_cast<uint8_t>(s)) & 1u) != 0u;
    }
    /// The speed the last set_speed()/init() programmed.
    static I2cSpeed speed() { return speed_; }

    /// Reprogram MBAUD (and FMPEN with it) for a speed at the peripheral
    /// clock last seen. False when the speed cannot be reached, or needs
    /// pads this call may not change (FMPEN moves with the speed here:
    /// it is the pad half of Fm+).
    /// The bus's rise and fall times (0 = the mode's specification
    /// maximum), which equations 29-3 and 29-5 charge to every MBAUD
    /// this instance computes from now on.
    static void bus_timing(uint16_t rise_ns, uint16_t fall_ns) {
        rise_ns_ = rise_ns;
        fall_ns_ = fall_ns;
        refresh_reachable();
    }
    static uint16_t rise_ns() { return rise_ns_; }
    static uint16_t fall_ns() { return fall_ns_; }

    static bool set_speed(I2cSpeed s) {
        const auto b = twi_baud_for(clk_per_hz_, s, rise_ns_, fall_ns_);
        if (!b) return false;
        const bool want_fmp = twi_needs_fm_plus(s);
        if (want_fmp != fm_plus()) fm_plus(want_fmp);
        if constexpr (twi_fmen_bm != 0) {
            // FMEN is the Fm half of the AVR EA's duty, as FMPEN is the
            // pad half of Fm+: it moves with the speed (twi_low_ticks).
            const bool want_fm = s == I2cSpeed::fast_400k;
            if (want_fm != ((regs().CTRLA & twi_fmen_bm) != 0)) {
                with_halves_down([want_fm] { ctrla_bits(twi_fmen_bm, want_fm); });
            }
        }
        set_baud(*b);
        speed_ = s;
        return true;
    }

    /// The SCL this instance really produces, given a bus rise time (0 =
    /// the fastest the divider can go).
    static uint32_t actual_scl_hz(uint32_t t_rise_ns = 0) {
        return twi_scl_hz_at(clk_per_hz_, regs().MBAUD, t_rise_ns);
    }

    /// A clock change: MBAUD is derived from CLK_PER, so it is recomputed
    /// for the speed in force and written alone (set_baud(): the host half's
    /// ENABLE cycled, 29.5.4, the client half untouched). FMPEN, and FMEN on
    /// the AVR EA, belong to the speed, not to the rate, and sit in CTRLA,
    /// which the two halves share (29.5.1): a clock change leaves them as
    /// they are - a client that asked for the Fm+ pads keeps them - and
    /// never takes the client half down. False when that speed no longer
    /// fits - MBAUD then stays as it was, and speed_ok() says no for that
    /// speed until the clock moves again, so no request runs on it.
    static bool follow_clock(uint32_t hz) {
        clk_per_hz_ = hz;
        refresh_reachable();
        const auto b = twi_baud_for(clk_per_hz_, speed_, rise_ns_, fall_ns_);
        if (!b) return false;
        set_baud(*b);
        return true;
    }

private:
    static constexpr uint8_t ctrla_byte(const TwiConfig& c) {
        return static_cast<uint8_t>(
            (c.input_level == TwiInputLevel::smbus ? TWI_INPUTLVL_bm : 0) |
            (c.sda_setup == TwiSdaSetup::cycles8 ? TWI_SDASETUP_bm : 0) |
            twi_sdahold_bits(c.sda_hold) |
            (c.fm_plus ? TWI_FMPEN_bm : 0) |
            // the AVR EA's FMEN with a host at Fm (twi_low_ticks); 0 elsewhere
            ((twi_fmen_bm != 0 && c.host && c.speed == I2cSpeed::fast_400k) ? twi_fmen_bm : 0));
    }

    static constexpr uint8_t dualctrl_byte(const TwiConfig& c) {
        return static_cast<uint8_t>(
            TWI_ENABLE_bm |
            (c.dual_input_level == TwiInputLevel::smbus ? TWI_INPUTLVL_bm : 0) |
            twi_sdahold_bits(c.dual_sda_hold) |
            (c.dual_fm_plus ? TWI_FMPEN_bm : 0));
    }

    static constexpr uint8_t mctrla_byte(const TwiConfig& c) {
        return static_cast<uint8_t>(
            TWI_ENABLE_bm |
            (c.read_interrupt ? TWI_RIEN_bm : 0) |
            (c.write_interrupt ? TWI_WIEN_bm : 0) |
            (c.quick_command ? TWI_QCEN_bm : 0) |
            static_cast<uint8_t>(static_cast<uint8_t>(c.timeout) << TWI_TIMEOUT_gp) |
            (c.host_smart ? TWI_SMEN_bm : 0));
    }

    static constexpr uint8_t sctrla_byte(const TwiConfig& c) {
        return static_cast<uint8_t>(
            TWI_ENABLE_bm |
            (c.data_interrupt ? TWI_DIEN_bm : 0) |
            (c.address_interrupt ? TWI_APIEN_bm : 0) |
            (c.stop_interrupt ? TWI_PIEN_bm : 0) |
            (c.promiscuous ? TWI_PMEN_bm : 0) |
            (c.client_smart ? TWI_SMEN_bm : 0));
    }

    static void ctrla_bits(uint8_t bit, bool on) {
        if (on) regs().CTRLA |= bit; else regs().CTRLA &= static_cast<uint8_t>(~bit);
    }
    static void mctrla_bits(uint8_t bit, bool on) {
        if (on) regs().MCTRLA |= bit; else regs().MCTRLA &= static_cast<uint8_t>(~bit);
    }
    static void sctrla_bits(uint8_t bit, bool on) {
        if (on) regs().SCTRLA |= bit; else regs().SCTRLA &= static_cast<uint8_t>(~bit);
    }

    /// The CTRLA knobs must be written with the halves down (29.3.2.1).
    template <typename F>
    static void with_halves_down(F body) {
        const uint8_t m = regs().MCTRLA;
        const uint8_t s = regs().SCTRLA;
        regs().MCTRLA = static_cast<uint8_t>(m & ~TWI_ENABLE_bm);
        regs().SCTRLA = static_cast<uint8_t>(s & ~TWI_ENABLE_bm);
        body();
        regs().SCTRLA = s;
        regs().MCTRLA = m;
        if (m & TWI_ENABLE_bm) force_idle();
    }

    /// Route, then prepare the pins the peripheral is about to take.
    ///
    /// Errata DB 2.15.1 / DA 2.14.1: with the TWI enabled the pin
    /// override covers the driver but not the value, so a PORTx.OUT bit
    /// left at '1' on SDA or SCL pins that line permanently high. Both
    /// pins therefore go back to being inputs with OUT = 0 before the
    /// peripheral takes them - unconditionally, on every revision: two
    /// stores, and the alternative is a bus that never starts.
    static void setup_pins(const TwiConfig& c) {
        quiet_pins(route_, true);            // the route we are leaving
        write_route(c.route);
        route_ = c.route;
        quiet_pins(c.route, false);
        if (c.dual) quiet_pins(c.route, false, true);
    }

    /// SDA and SCL of a route (or of its dual pair) back to inputs with
    /// OUT = 0. `both` also covers the dual pair, for the teardown that
    /// does not know what was enabled.
    static void quiet_pins(TwiRoute r, bool both, bool dual_only = false) {
        if (!twi_route_exists(n, r)) return;
        if (!dual_only) {
            quiet_pin(twi_pin(n, r, TwiSignal::sda));
            quiet_pin(twi_pin(n, r, TwiSignal::scl));
        }
        if (both || dual_only) {
            quiet_pin(twi_dual_pin(n, r, TwiSignal::sda));
            quiet_pin(twi_dual_pin(n, r, TwiSignal::scl));
        }
    }

    static void quiet_pin(TwiPin p) {
        if (!p.bonded || !port_exists(p.port)) return;
        volatile PORT_t& port = port_by_letter(p.port);
        port.OUTCLR = static_cast<uint8_t>(1u << p.pin);
        port.DIRCLR = static_cast<uint8_t>(1u << p.pin);
    }

    /// The per-speed cache behind speed_ok(): bit s set when
    /// twi_baud_for() has a solution for speed s at the clock and
    /// timing in force. Three speeds, three divisions, at a clock or
    /// timing change only.
    static void refresh_reachable() {
        uint8_t bits = 0;
        for (uint8_t i = 0; i < 3u; ++i) {
            if (twi_baud_for(clk_per_hz_, static_cast<I2cSpeed>(i), rise_ns_, fall_ns_)) {
                bits = static_cast<uint8_t>(bits | (1u << i));
            }
        }
        reachable_ = bits;
    }

    static inline TwiRoute route_ = TwiRoute::def;
    static inline I2cSpeed speed_ = I2cSpeed::standard_100k;
    static inline uint32_t clk_per_hz_ = 0;
    static inline uint16_t rise_ns_ = 0;   ///< 0 = the mode's specification maximum
    static inline uint16_t fall_ns_ = 0;
    static inline uint8_t reachable_ = 0;  ///< speed_ok()'s cache, a bit per speed
};

// ---- tasks ------------------------------------------------------------------

/*
 * I2cHost<n, route>
 *
 * The host: the target-side half of the I2C stack, driven by
 * util/i2c_bus.hpp (the BusMaster arbiter, which owns arbitration and
 * replies). This host owns the wire: START/repeated START/STOP, the
 * address phase, the ACK policy and the byte pump under the TWI host
 * interrupt (one interrupt per byte, the same honest price the SPI
 * host pays).
 *
 * Transaction descriptor (Request) - one bus tenure, from START to STOP,
 * in the four shapes I2C devices actually use:
 *
 *   write             tx[tx_len], rx_len == 0        S addr+W data... P
 *   read              tx_len == 0, rx[rx_len]        S addr+R data... P
 *   write-then-read   both                           S addr+W tx... Sr addr+R rx... P
 *   probe             both empty                     S addr+W P     -> ACK/NACK
 *
 * The write-then-read shape is the register-access idiom (send the
 * register index, repeated START, read the value) and it must be one
 * request: a repeated START is what keeps another host from slipping in
 * between - the SPI rule "the request is the complete script of one bus
 * tenure" holds verbatim. The probe is what an address scanner sends:
 * the reply's status says whether anybody ACKed.
 *
 * Status codes (util/i2c_bus.hpp): i2c_ok, i2c_nack_addr, i2c_nack_data,
 * i2c_arb_lost, i2c_bus_error, and i2c_rejected for a request whose
 * speed the divider cannot make or whose address is outside 0x08..0x77
 * (start() below). i2c_nack_addr is any
 * address nobody acknowledged - a write's, a read's, the repeated
 * START's - and i2c_nack_data a written byte refused. On any NACK the
 * host still issues the STOP so the bus is released; on arbitration
 * lost the bus belongs to the other host and no STOP is sent; on bus
 * error the host is cycled (recover(): what it held is dropped, the bus
 * declared Idle) and the tenure ends there. A tenure is answered once:
 * an entry after its answer - a launch the host held across it, a flag
 * left over - is refused, a STOP releasing a wire the host owns. A held
 * START whose BUSERR raises no WIF enters no vector at all: only the timed
 * arbiter's timeout answers that request (docs/avrxt/twi.md).
 *
 * A wire shared with another host. That held START needs a foreign START
 * between start()'s read of the bus and its address write: on a wire with
 * another host, a window of a few instructions that only the arbiter's
 * timeout closes. So shared_wire_needs_timeout is true, and a program that
 * declares the wire shared - OnSharedWire<I2cHost<n, route>>,
 * util/i2c_bus.hpp - cannot give it an I2cBus with timeout_ticks = 0
 * (util/bus_master.hpp's bus_needs_timeout()). A host named plainly is the
 * wire's only controller: no foreign START can come, and the arbiter pays
 * for no timeout. The declaration is the program's: nothing on the wire
 * tells the two apart before it matters.
 *
 * Buffer ownership travels with the request (the client hands the spans
 * off until its I2cDone comes back). Bus speed travels per request, as
 * on SPI: a shared bus can carry a 100 kHz sensor and a 400 kHz DAC.
 * MBAUD may only be written with the host disabled (29.5.7), so a speed
 * change costs an ENABLE cycle and a force-idle - paid at start(), only
 * when the speed actually moves, and never per byte.
 *
 * A stuck transaction is the bus active object's to notice:
 * util/bus_master.hpp's timeout_ticks, when it is not 0, answers the
 * requester bus_timeout in its place and calls recover() below. A stuck wire is a different fault and the remedy is
 * Twi<n>::unstick() (and this task's `unstick()`), which nothing calls
 * on its own: which devices to free, and when, is the application's
 * (design/i2c-bus.md). What is not covered (10-bit addressing and the
 * rest) is docs/avrxt/twi.md's list.
 *
 * ISR wiring (app glue, as usual):
 *   ISR(TWI0_TWIM_vect) {
 *       if (I2cHw::isr()) { brio::post<I2c>(brio::TransferDone{I2cHw::status()}); }
 *   }
 */
template <uint8_t n, TwiRoute route = TwiRoute::def>
class I2cHost {
    using T = Twi<n>;
    static_assert(twi_route_exists(n, route),
                  "this package does not bond this TWI route (TWI1 ALT2 needs 48 "
                  "pins; TWI1 itself needs 32)");

public:
    I2cHost() = delete;

    using Resource = T;
    static constexpr TwiRoute pin_route = route;
    static constexpr bool available = twi_route_exists(n, route);
    /// What a wire shared with another host asks of the arbiter: a
    /// timeout (the class comment; util/i2c_bus.hpp's OnSharedWire).
    static constexpr bool shared_wire_needs_timeout = true;

    /// This host has no DMA (the AVR DA, DB and EA have no DMA controller),
    /// so every tenure runs on its interrupt. A portable program asks
    /// `I2cHw::has_dma` before it names util/i2c_bus.hpp's I2cEngine::dma,
    /// and one that requires the DMA writes `static_assert(I2cHw::has_dma)`.
    /// The Request below carries no `engine` field: the AVR packs a struct
    /// with no padding, so the field would make every Request a byte longer
    /// (docs/avrxt/twi.md, "Not covered yet"), and a Request that names it
    /// does not compile here.
    static constexpr bool has_dma = false;

    /// One bus tenure, posted to the arbiter. The speed is the tenure's
    /// own and defaults to Sm: a request that names none runs at 100 kHz
    /// whatever init() programmed (start() reprograms MBAUD when it
    /// differs from the speed in force).
    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (util/i2c_bus.hpp, i2c_address_in_range), any other
        /// answered i2c_rejected by start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START, lent until the reply lands (may be
        /// null if tx_len == 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START+R are put;
        /// lent until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cSpeed speed = I2cSpeed::standard_100k;
    };
    static_assert(std::is_trivially_copyable_v<Request>);

    /// What the whole bus is configured with, beyond the per-request
    /// speed. The SMBus knobs live here because they are properties of
    /// the wire, not of one transaction.
    struct Options {
        I2cSpeed speed = I2cSpeed::standard_100k;   ///< the speed init() programs
        /// The rise and fall times of this bus in nanoseconds; 0 charges
        /// the mode's specification maximum, which is what a driver that
        /// knows nothing about the wiring must assume. A stiff bus that
        /// declares its measured numbers gets a faster SCL and still
        /// meets the mode's tLOW floor - see twi_baud_for().
        uint16_t rise_ns = 0;
        uint16_t fall_ns = 0;
        TwiTimeout timeout = TwiTimeout::disabled;
        TwiSdaHold sda_hold = TwiSdaHold::off;
        TwiSdaSetup sda_setup = TwiSdaSetup::cycles8;
        TwiInputLevel input_level = TwiInputLevel::i2c;
        /// MCTRLA.SMEN: the ACK rides the MDATA read (29.3.3.3). On by
        /// default: a received byte but the last is then answered by the
        /// read itself, and the bus moves on at that read instead of at
        /// the command after it - measured 9 to 14 cycles less SCL held
        /// per byte (the benchmark skeleton's letter i, docs/avrxt/twi.md).
        /// A write is the same either way: the action is not taken on a
        /// data write.
        bool smart = true;
        bool debug_run = false;
    };

    /**
     * Host, interrupt driven: routes the pins, programs MBAUD for
     * o.speed at the clock's rate, enables the host with both its
     * interrupts (RIEN, WIEN) and declares the bus idle. Setup: call
     * after the clock task's init, before sei(). The
     * pull-ups are external (the internal ones are far too weak for I2C
     * edges); the pins are left to the peripheral, which drives them
     * open-drain by itself - init only routes them and makes sure their
     * PORT.OUT bits are clear (errata 2.15.1 / 2.14.1).
     *
     * False when the package cannot bond the route or the speed cannot
     * be reached at this clock. When a client of this instance is
     * already enabled (combined mode), only the host half and the shared
     * CTRLA knobs are written.
     */
    template <typename Clock>
    static bool init(Clock clock, Options o = {}) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not "
                      "list it among its Users: MBAUD would go stale on a clock change");
        if constexpr (!available) {
            (void)clock;
            (void)o;
            return false;
        } else {
            smart_ = o.smart;
            if (T::client_enabled()) {
                // COMBINED mode: a client of this instance is already
                // running. Only the host half and the shared CTRLA knobs
                // are written - the client keeps its address and its
                // pins. The knobs ARE one register for both halves, so
                // whichever init runs last decides them; that is the
                // silicon, not a policy of this driver.
                T::note_clock(clock_hz(clock));
                T::bus_timing(o.rise_ns, o.fall_ns);
                T::host_enable(false);
                T::input_level(o.input_level);
                T::sda_setup(o.sda_setup);
                T::sda_hold(o.sda_hold);
                T::debug_run(o.debug_run);
                T::enable_read_interrupt(true);
                T::enable_write_interrupt(true);
                T::timeout(o.timeout);
                T::host_smart(o.smart);
                T::quick_command(false);
                T::host_enable(true);
                if (!T::set_speed(o.speed)) return false;
                T::force_idle();
                return true;
            }
            return T::init({.route = route,
                            .input_level = o.input_level,
                            .sda_setup = o.sda_setup,
                            .sda_hold = o.sda_hold,
                            .fm_plus = twi_needs_fm_plus(o.speed),
                            .debug_run = o.debug_run,
                            .host = true,
                            .speed = o.speed,
                            .rise_ns = o.rise_ns,
                            .fall_ns = o.fall_ns,
                            .timeout = o.timeout,
                            .host_smart = o.smart,
                            .read_interrupt = true,
                            .write_interrupt = true},
                           clock_hz(clock));
        }
    }

    /// A DynamicClock's user (util/clock.hpp's ClockUser). Every rate is
    /// served (a speed MBAUD cannot make at the new rate is refused per
    /// request afterwards, speed_ok()); prepare() answers busy while a
    /// transaction is in flight on the interrupt engine and ready
    /// otherwise, never waiting; commit() recomputes MBAUD, derived from
    /// CLK_PER, for the speed in force - the rewrite costs an ENABLE
    /// cycle of the host half (the client half and CTRLA's FMPEN and FMEN
    /// untouched: Twi<n>::follow_clock()), which is why the bus must be
    /// idle. A host not running - its half disabled in MCTRLA (29.5.4:
    /// never initialized, or released) - has no MBAUD to keep: commit()
    /// then records the rate alone (Twi<n>::note_clock(), the instance's
    /// record a client half reads too) and writes no register. Main
    /// context.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        return phase_ == Phase::idle ? ClockReady::ready : ClockReady::busy;
    }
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
            // SREG saved and I cleared by hand: avrxt/platform.hpp's
            // CriticalSection is the same two instructions, and including
            // it here would carry its .noinit record into every image.
            const uint8_t sreg = SREG;
            cli();
            cut = phase_ != Phase::idle;
            if (cut) {
                phase_ = Phase::idle;
            }
            SREG = sreg;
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
        if (!T::host_enabled()) {
            T::note_clock(hz);
            return;
        }
        (void)T::follow_clock(hz);
    }

    /// The SCL the host really produces at the speed in force, on a bus
    /// whose rise time is `t_rise_ns` (0 = the divider's own limit).
    static uint32_t actual_scl_hz(uint32_t t_rise_ns = 0) { return T::actual_scl_hz(t_rise_ns); }
    static uint8_t baud() { return T::baud(); }
    static I2cSpeed speed() { return T::speed(); }
    /// Can the divider make a speed at the clock in force (Twi<n>::
    /// speed_ok - which implies the chapter's CLK_PER >= 4 x f_SCL): the
    /// speed in force, or one asked about. A Request naming a speed that
    /// is not is answered i2c_rejected inside start(), no byte moved.
    static bool speed_ok() { return T::speed_ok(T::speed()); }
    static bool speed_ok(I2cSpeed s) { return T::speed_ok(s); }

    /// QCEN: every request becomes an address-only frame (29.3.3.5) and
    /// its data spans are ignored - the shape a quick command has.
    static void quick_command(bool on) { T::quick_command(on); }
    static bool quick_command() { return T::quick_command(); }

    /// Begin a transaction (called by the bus AO from main context).
    /// Asynchronous whenever the wire moves: returns false and a
    /// TransferDone{status()} follows from the ISR glue - even the empty
    /// probe ends on the wire (its address phase IS the transaction).
    /// True only for the refusals that move nothing: a speed the divider
    /// cannot make at the clock in force, or an address outside 0x08..0x77
    /// (i2c_address_in_range), answered i2c_rejected through status(); a bus
    /// Busy with another owner's tenure, i2c_bus_busy; and a line read low on
    /// a bus the host reads Idle or Unknown, i2c_line_held (the wire's check
    /// below) - the I2cHost contract (docs/design/i2c-bus.md).
    ///
    /// The per-byte state is set up here, once: a cursor into the phase's
    /// buffer and the count of bytes left in it, so the handler's byte is
    /// a load, a store and a decrement (isr() below). In Smart mode a
    /// tenure that reads arms ACKACT = ACK here, once, and every byte but
    /// the last is then answered by the MDATA read alone.
    static bool start(const Request& r) {
        // What the host reads later, field by field (the reply capsule
        // is the arbiter's): the address and the read phase for a
        // repeated START, the write's length for the NACK's verdict.
        addr_ = r.addr;
        tx_len_ = r.tx_len;
        rx_ = r.rx.get();
        rx_len_ = r.rx_len;
        if (!T::speed_ok(r.speed) || !i2c_address_in_range(r.addr)) {
            status_ = i2c_rejected;   // nothing armed: no ISR will follow
            return true;
        }
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held). BUSSTATE Busy is a START another device made and no
        // STOP since (29.3.2.2.2, figure 29-4): an address written there
        // parks in the host until the bus is Idle, and a held START is
        // answered by nothing but the arbiter's timeout (a BUSERR inside the
        // foreign tenure raises no WIF, docs/avrxt/twi.md). Busy is judged
        // over a bound (judge_busy()): a tenure is i2c_bus_busy, a Busy no
        // tenure explains is forced Idle and the address goes. Owner is this
        // host's own last STOP still going out, which the address write
        // follows as it always has. Idle or Unknown, both pads must read high
        // (VPORT IN, the pads left to the TWI): a line low on a bus the host
        // reads free - a client holding SDA behind recover()'s forced Idle -
        // is one no START can move. Nothing is written either way; the check
        // is one MSTATUS load and one VPORT load on a free bus.
        const TwiBusState bus = T::bus_state();
        if (bus == TwiBusState::busy) {
            const uint8_t wire = judge_busy();
            if (wire != i2c_ok) {
                status_ = wire;
                return true;
            }
        }
        if (bus != TwiBusState::owner && !lines_high()) {
            status_ = i2c_line_held;
            return true;
        }
        status_ = i2c_ok;
        if (r.speed != T::speed()) {
            (void)T::set_speed(r.speed);     // ENABLE cycle + force idle: between tenures
        }
        if (smart_ && r.rx_len != 0u) {
            T::ack_action(TwiAck::ack);
        }
        if (T::quick_command()) {
            phase_ = Phase::quick;
            T::address_write(r.addr);
        } else if (r.tx_len == 0u && r.rx_len != 0u) {
            phase_ = Phase::reading;
            rx_next_ = r.rx.get();
            left_ = r.rx_len;
            T::address_read(r.addr);
        } else {
            phase_ = Phase::writing;
            tx_next_ = r.tx.get();
            left_ = r.tx_len;
            T::address_write(r.addr);
        }
        return false;
    }

    /// Outcome of the last transaction: an i2c_* code of util/i2c_bus.hpp,
    /// valid once isr() returned true, or at once when start() returned
    /// true (i2c_rejected). The program's host handler posts it to the
    /// arbiter as TransferDone{status()}.
    static uint8_t status() { return status_; }

    /**
     * TWI host interrupt body - call from ISR(TWIn_TWIM_vect). Returns
     * true when the transaction just completed (STOP issued or bus
     * lost): the edge on which the glue posts TransferDone.
     *
     * One interrupt per byte is the silicon's (29.3.2.2.4, 29.3.2.2.5):
     * no FIFO, no byte counter, no DMA, and SCL is held from the flag
     * until software answers - so the handler's latency to its MDATA
     * access is time the bus waits, every byte. The two common cases are
     * therefore asked first and with one test each - a byte gone out and
     * acknowledged in the write phase (WIF alone among WIF, RXACK,
     * ARBLOST and BUSERR), a byte come in in the read phase (RIF without
     * ARBLOST or BUSERR) - and each is a cursor load, a store and a
     * decrement; every rarer case (a NACK, a lost arbitration, a bus
     * error, a quick command) falls through to the chapter's full
     * decision below them. Every verb this body touches is always_inline,
     * so the vector carries no call and saves only the registers it uses
     * (a call would impose the whole call-clobbered set on this ABI).
     */
    [[gnu::always_inline]] static bool isr() {
        const uint8_t st = T::take_host().status;

        constexpr uint8_t write_mask = TWI_WIF_bm | TWI_RXACK_bm | TWI_ARBLOST_bm | TWI_BUSERR_bm;
        constexpr uint8_t read_mask = TWI_RIF_bm | TWI_ARBLOST_bm | TWI_BUSERR_bm;
        if ((st & write_mask) == TWI_WIF_bm && phase_ == Phase::writing) {
            const uint8_t left = left_;
            if (left != 0u) {               // the next data byte
                const uint8_t* p = tx_next_;
                T::host_write(*p);
                tx_next_ = p + 1;
                left_ = static_cast<uint8_t>(left - 1u);
                return false;
            }
            if (rx_len_ != 0u) {            // repeated START, direction read
                phase_ = Phase::reading;
                rx_next_ = rx_;
                left_ = rx_len_;
                T::address_read(addr_);
                return false;
            }
            T::host_command(TwiHostCmd::stop);  // a write or a probe complete
            return finish(i2c_ok);
        }
        if ((st & read_mask) == TWI_RIF_bm && phase_ == Phase::reading) {
            const uint8_t left = static_cast<uint8_t>(left_ - 1u);
            uint8_t* p = rx_next_;
            if (left != 0u) {
                // Smart mode: the MDATA read itself sends the ACK and
                // clocks the next byte in (29.3.3.3; ACKACT = ACK since
                // start()). Otherwise the command does.
                *p = T::host_read();
                if (!smart_) T::host_command(TwiHostCmd::recv_trans, TwiAck::ack);
                rx_next_ = p + 1;
                left_ = left;
                return false;
            }
            // The last byte: NACK and STOP. In Smart mode ACKACT must
            // read NACK before MDATA is read - with ACK standing the read
            // would acknowledge the byte and clock in one more; with NACK
            // it sends nothing (29.3.3.3) and the STOP command carries it.
            if (smart_) T::ack_action(TwiAck::nack);
            *p = T::host_read();
            T::host_command(TwiHostCmd::stop, TwiAck::nack);
            return finish(i2c_ok);
        }
        return slow(st);
    }

    /// The errata's work-around for a wedged host (FLUSH is not usable:
    /// DB 2.15.2 / DA 2.14.3): an ENABLE cycle, then the bus idle again.
    /// Also ends the tenure in software: a completion of the tenure it cut
    /// that arrives later is refused (isr(), "A TENURE ENDS ONCE").
    static void recover() {
        phase_ = Phase::idle;
        T::recover();
    }
    /// The other half of recovery: the wire, not the peripheral. See
    /// Twi<n>::unstick() - up to `max_pulses` bit-banged SCL pulses
    /// until a stuck client releases SDA, then a STOP. Returns the pulse
    /// count, or Twi<n>::unstick_failed.
    static uint8_t unstick(uint8_t max_pulses = 9) { return T::unstick(max_pulses); }
    static TwiBusState bus_state() { return T::bus_state(); }

    /**
     * BUSSTATE Busy at start(), judged over twenty half bits of standard mode
     * (100 us) with both lines watched: the bus going Idle or Owner in them
     * lets the address go (the pads read again from Idle); the lines moving,
     * or one held low, answer i2c_bus_busy - another host's clock, or a held
     * SDA the bus monitor took for a START; the lines standing still and high
     * for all of it are a Busy no tenure explains - a START with no STOP
     * behind it, which the TWI's own TIMEOUT (TwiTimeout, 50 to 200 us of SCL
     * high) would turn Idle where a program arms it - and the host forces the
     * bus Idle (29.5.6, the one value BUSSTATE takes a write of) and lets the
     * address go. Left Busy, every request would be answered i2c_bus_busy,
     * since a synchronous answer arms no timeout and no recover() would come.
     * Cold; it writes nothing but that state.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t judge_busy() {
        constexpr TwiPin scl = twi_pin(n, route, TwiSignal::scl);
        constexpr TwiPin sda = twi_pin(n, route, TwiSignal::sda);
        const auto bits = [] {
            uint8_t b = 0;
            if ((Port<scl.port>::in() & static_cast<uint8_t>(1u << scl.pin)) != 0u) {
                b = 1;
            }
            if ((Port<sda.port>::in() & static_cast<uint8_t>(1u << sda.pin)) != 0u) {
                b = static_cast<uint8_t>(b | 2u);
            }
            return b;
        };
        const uint8_t cpu = cycles_per_us(T::clk_per_hz() ? T::clk_per_hz() : 1'000'000u);
        const uint8_t first = bits();
        bool moved = false;
        for (uint8_t k = 0; k < 20u; ++k) {
            delay_us_runtime(cpu, 5);
            const TwiBusState now = T::bus_state();
            if (now != TwiBusState::busy) {
                if (now == TwiBusState::owner) {
                    return i2c_ok;
                }
                return lines_high() ? i2c_ok : i2c_line_held;
            }
            if (bits() != first) {
                moved = true;
            }
        }
        if (moved || first != 3u) {
            return i2c_bus_busy;
        }
        T::force_idle();
        ++unwedged_;
        return i2c_ok;
    }

    /// How many times start() has forced a Busy standing over an idle wire
    /// Idle (judge_busy()): a count, what a suite prints.
    static uint8_t unwedges() { return unwedged_; }

    /// Both lines read high at the route's pads (VPORT IN, whoever drives
    /// them): one load when the two share a port, as every route of the
    /// DA, DB and EA does. start() asks it before a START; a program may
    /// ask it from any context.
    static bool lines_high() {
        constexpr TwiPin scl = twi_pin(n, route, TwiSignal::scl);
        constexpr TwiPin sda = twi_pin(n, route, TwiSignal::sda);
        constexpr uint8_t scl_bm = static_cast<uint8_t>(1u << scl.pin);
        constexpr uint8_t sda_bm = static_cast<uint8_t>(1u << sda.pin);
        if constexpr (scl.port == sda.port) {
            constexpr uint8_t both = static_cast<uint8_t>(scl_bm | sda_bm);
            return (Port<scl.port>::in() & both) == both;
        } else {
            if ((Port<scl.port>::in() & scl_bm) == 0u) {
                return false;
            }
            return (Port<sda.port>::in() & sda_bm) != 0u;
        }
    }

    /// Hand the route's pins back (the resource's teardown).
    static void release() { T::release(); }

private:
    static inline uint8_t unwedged_ = 0;
    enum class Phase : uint8_t { writing, reading, quick, idle };

    /// A TENURE ENDS ONCE: the answer written and the phase put to idle, so
    /// that no later entry - a held START launched behind an answer, a
    /// stray flag - is taken for this tenure's next byte or its completion
    /// (slow()'s idle branch).
    [[gnu::always_inline]] static bool finish(uint8_t code) {
        status_ = code;
        phase_ = Phase::idle;
        return true;
    }

    /// Everything but the two common cases, in the chapter's order: a
    /// bus error or a lost arbitration first (M4: the flags say nothing
    /// else is valid), then a NACK, then a quick command's flag. The bus
    /// error is asked first because M4 (29.3.2.2.3) sets ARBLOST with it -
    /// "the BUSERR flag ... is set to '1', in addition to the WIF and
    /// ARBLOST flags" - so ARBLOST alone is the lost arbitration, and
    /// ARBLOST with BUSERR is the bus error.
    [[gnu::always_inline]] static bool slow(uint8_t st) {
        if (phase_ == Phase::idle) [[unlikely]] {
            return stray(st);
        }
        if ((st & TWI_BUSERR_bm) != 0u) {       // protocol violation: the tenure ended for good
            return bus_error();
        }
        if ((st & TWI_ARBLOST_bm) != 0u) {      // another host won: not our bus
            T::clear_host_flags(TWI_ARBLOST_bm | TWI_WIF_bm);
            return finish(i2c_arb_lost);
        }
        if ((st & TWI_WIF_bm) != 0u) {
            // WIF with RXACK set (M3, or a data byte refused), or WIF
            // standing in a phase that sends nothing more (a quick
            // command acknowledged): release the bus. A data byte has
            // moved only in the write phase with fewer left than asked;
            // an unacknowledged address - the write's, the read's, the
            // repeated START's, the quick command's - is i2c_nack_addr.
            T::host_command(TwiHostCmd::stop);
            if ((st & TWI_RXACK_bm) == 0u) {
                return finish(i2c_ok);
            }
            return finish((phase_ == Phase::writing && left_ != tx_len_) ? i2c_nack_data
                                                                            : i2c_nack_addr);
        }
        if ((st & TWI_RIF_bm) != 0u) {          // a quick command in the read direction
            T::host_command(TwiHostCmd::stop);
            return finish(i2c_ok);
        }
        return false;                           // spurious: nothing to do
    }

    /// BUSERR (29.5.6: a START or STOP at an illegal place). The flags
    /// cleared and the bus forced Idle alone would let a START this host
    /// holds behind a foreign tenure go out after the answer - measured on
    /// the DA/DB (docs/avrxt/twi.md, "Where the bus is left matters") - its
    /// address and bytes from buffers the requester has had back. So the
    /// host is cycled (Twi::recover(): the errata's ENABLE cycle, which
    /// drops what it held, then the bus declared Idle) and the tenure ends
    /// here, once. Inline like every verb of the body: a call anywhere in
    /// the vector would make its prologue save the whole call-clobbered set
    /// on every byte's entry (isr()'s comment).
    [[gnu::always_inline]] static bool bus_error() {
        T::clear_host_flags(TWI_BUSERR_bm | TWI_WIF_bm | TWI_RIF_bm | TWI_ARBLOST_bm);
        T::recover();
        return finish(i2c_bus_error);
    }

    /// An entry with no tenure in flight: whatever raised it - a launch the
    /// host held across an answer, a flag left over - belongs to no
    /// request. A WIF or RIF means this host owns the wire and holds SCL, so
    /// a STOP lets it go - after a RIF with NACK as its acknowledge action
    /// (table 29-2 note 1: taken first), so a client sending is told to stop
    /// and leaves SDA free for the STOP; every flag is cleared; nothing is
    /// answered.
    [[gnu::always_inline]] static bool stray(uint8_t st) {
        if ((st & (TWI_WIF_bm | TWI_RIF_bm)) != 0u && (st & TWI_ARBLOST_bm) == 0u) {
            T::host_command(TwiHostCmd::stop,
                            (st & TWI_RIF_bm) != 0u ? TwiAck::nack : TwiAck::ack);
        }
        T::clear_host_flags(TWI_BUSERR_bm | TWI_WIF_bm | TWI_RIF_bm | TWI_ARBLOST_bm);
        return false;
    }

    static inline uint8_t* rx_ = nullptr;
    static inline uint8_t addr_ = 0;
    static inline uint8_t tx_len_ = 0;
    static inline uint8_t rx_len_ = 0;
    static inline const uint8_t* tx_next_ = nullptr;
    static inline uint8_t* rx_next_ = nullptr;
    static inline uint8_t left_ = 0;
    static inline Phase phase_ = Phase::idle;
    static inline volatile uint8_t status_ = i2c_ok;   ///< written by the vector, read by the thread
    static inline bool smart_ = false;
};

/*
 * I2cClient<n, route, on_dual_pins>
 *
 * The other end of the wire (29.3.2.3): the host sets the pace, this
 * side answers. The protocol is four cases and this task is their verbs:
 *
 *   S1  address matched, DIR = 0 (host writes) -> receive()
 *   S2  address matched, DIR = 1 (host reads)  -> transmit(byte)
 *   S3  STOP received (APIF with AP = 0, needs PIEN)
 *   S4  collision: this client could not put a high bit on SDA
 *
 * The address-match space is the whole of 29.3.2.3.1: the exact address,
 * the General Call address (SADDR bit 0), an address range (SADDRMASK
 * with ADDREN = 0 masks the bits to ignore), a second exact address
 * (ADDREN = 1), or every address on the bus (PMEN).
 *
 * `on_dual_pins` puts the client on the route's second pin pair through
 * DUALCTRL, with its own INPUTLVL/SDAHOLD/FMPEN - the host then keeps
 * the main pair for itself. It is refused at compile time on a package
 * that does not bond that pair.
 *
 * Combined mode (a host and a client on the same instance and the same
 * pins) is legal and needs no flag: initialize both tasks. The CTRLA
 * knobs are then one register shared by the two halves and the later
 * init wins - which is what the silicon does, not a policy of this
 * driver.
 *
 * ISR wiring (app glue, as usual):
 *   ISR(TWI0_TWIS_vect) { const auto s = Client::isr(); ... }
 */
template <uint8_t n, TwiRoute route = TwiRoute::def, bool on_dual_pins = false>
class I2cClient {
    using T = Twi<n>;
    static_assert(twi_route_exists(n, route),
                  "this package does not bond this TWI route (TWI1 ALT2 needs 48 "
                  "pins; TWI1 itself needs 32)");
    static_assert(!on_dual_pins || twi_has_dual(n, route),
                  "this package does not bond the DUAL pin pair of this TWI route: "
                  "TWI0 ALT1/ALT2 need 48 pins for PC6/PC7, TWI1 DEFAULT needs 48 "
                  "for PB2/PB3 and TWI1 ALT1/ALT2 need 64 for PB6/PB7");

public:
    I2cClient() = delete;

    using Resource = T;
    static constexpr TwiRoute pin_route = route;
    static constexpr bool dual = on_dual_pins;
    static constexpr bool available =
        twi_route_exists(n, route) && (!on_dual_pins || twi_has_dual(n, route));

    /// Where this client's pins are - the route's main pair, or its dual
    /// pair in Dual mode.
    static constexpr TwiPin sda_pin() {
        return on_dual_pins ? twi_dual_pin(n, route, TwiSignal::sda)
                            : twi_pin(n, route, TwiSignal::sda);
    }
    static constexpr TwiPin scl_pin() {
        return on_dual_pins ? twi_dual_pin(n, route, TwiSignal::scl)
                            : twi_pin(n, route, TwiSignal::scl);
    }

    struct Options {
        uint8_t address = 0;                ///< 7-bit, unshifted
        bool general_call = false;          ///< also answer address 0x00
        uint8_t address_mask = 0;           ///< bits to ignore, or a second address
        bool second_address = false;        ///< ADDREN: address_mask is a second address
        bool promiscuous = false;           ///< PMEN: answer everything
        bool smart = false;                 ///< SCTRLA.SMEN
        bool stop_interrupt = true;         ///< PIEN: let a STOP raise APIF
        bool data_interrupt = false;        ///< DIEN
        bool address_interrupt = false;     ///< APIEN
        TwiSdaSetup sda_setup = TwiSdaSetup::cycles8;
        TwiSdaHold sda_hold = TwiSdaHold::off;
        TwiInputLevel input_level = TwiInputLevel::i2c;
        bool fm_plus = false;               ///< the pads, when the host runs Fm+
    };

    /// Configure the instance as a client. In Dual mode the knobs go to
    /// DUALCTRL (its own copies); otherwise they go to the CTRLA the
    /// host shares. False when the package cannot bond the pins. Setup:
    /// after the clock task's init, before sei(); when the host of this
    /// instance is already enabled (combined mode), only the client half
    /// and the shared knobs are written.
    template <typename Clock>
    static bool init(Clock clock, Options o) {
        static_assert(clock_follows<Clock, I2cClient>(),
                      "this I2cClient is initialized with a DynamicClock that does "
                      "not list it among its Users: the CLK_PER >= 4 x f_SCL "
                      "readback would go stale on a clock change");
        if constexpr (!available) {
            (void)clock;
            (void)o;
            return false;
        } else {
            clk_per_hz_ = clock_hz(clock);
            smart_ = o.smart;
            const bool host_up = T::host_enabled();
            if (host_up) {
                // COMBINED mode: the host is already running. Only the
                // client half and the shared knobs are (re)written; the
                // host keeps its baud, its route and its bus state.
                T::client_enable(false);
                T::sda_setup(o.sda_setup);
                if constexpr (on_dual_pins) {
                    if (!T::dual_mode(true, o.input_level, o.sda_hold, o.fm_plus)) return false;
                } else {
                    T::input_level(o.input_level);
                    T::sda_hold(o.sda_hold);
                    if (o.fm_plus) T::fm_plus(true);
                }
                apply_address(o);
                apply_client_bits(o);
                T::clear_client_flags(TWI_DIF_bm | TWI_APIF_bm | TWI_COLL_bm | TWI_BUSERR_bm);
                T::client_enable(true);
                return true;
            }
            return T::init({.route = route,
                            .input_level = on_dual_pins ? TwiInputLevel::i2c : o.input_level,
                            .sda_setup = o.sda_setup,
                            .sda_hold = on_dual_pins ? TwiSdaHold::off : o.sda_hold,
                            .fm_plus = on_dual_pins ? false : o.fm_plus,
                            .host = false,
                            .client = true,
                            .address = o.address,
                            .general_call = o.general_call,
                            .address_mask = o.address_mask,
                            .second_address = o.second_address,
                            .promiscuous = o.promiscuous,
                            .client_smart = o.smart,
                            .data_interrupt = o.data_interrupt,
                            .address_interrupt = o.address_interrupt,
                            .stop_interrupt = o.stop_interrupt,
                            .dual = on_dual_pins,
                            .dual_input_level = o.input_level,
                            .dual_sda_hold = o.sda_hold,
                            .dual_fm_plus = o.fm_plus},
                           clk_per_hz_);
        }
    }

    // ---- the protocol surface (29.3.2.3) ---------------------------------

    /// Is an address packet or a STOP waiting (APIF)?
    static bool addressed() { return T::address_flag(); }
    /// Is a data byte waiting, or the last one finished (DIF)?
    static bool data_ready() { return T::data_flag(); }
    /// What the last address packet asked for: true = the host reads.
    static bool host_reading() { return T::host_reading(); }
    /// What raised APIF: an address match (true) or a STOP (false).
    static bool matched_address() { return T::address_match(); }
    /// The address byte the match logic stored (SDATA after a match) -
    /// with PMEN or a mask this is the only way to learn which address
    /// was called. Reading it also clears DIF, so read it right after
    /// the address interrupt and before responding.
    static uint8_t last_address() { return static_cast<uint8_t>(T::client_read() >> 1); }

    /// S1/S2: answer the address packet. ACK and go on (`ack`), or NACK
    /// it and wait for the next START.
    static void respond(TwiAck ack = TwiAck::ack) {
        T::client_command(ack == TwiAck::ack ? TwiClientCmd::response : TwiClientCmd::complete,
                          ack);
    }
    /// S3: end the transaction - execute the acknowledge action and wait
    /// for any START. Also the way to clear a STOP's APIF.
    static void complete(TwiAck ack = TwiAck::ack) {
        T::client_command(TwiClientCmd::complete, ack);
    }

    /// S1: take the received byte and answer it. In Smart mode the read
    /// of SDATA sends the acknowledge action by itself, so ACKACT is
    /// armed first and no command follows.
    static uint8_t receive(TwiAck ack = TwiAck::ack) {
        if (smart_) {
            T::client_ack_action(ack);
            return T::client_read();
        }
        const uint8_t v = T::client_read();
        T::client_command(ack == TwiAck::ack ? TwiClientCmd::response : TwiClientCmd::complete,
                          ack);
        return v;
    }

    /// S2: put the next byte on the bus. In Smart mode the write of
    /// SDATA continues the operation by itself.
    static void transmit(uint8_t v) {
        T::client_write(v);
        if (!smart_) T::client_command(TwiClientCmd::response);
    }

    /// The last acknowledge bit the host sent (valid after a transmit):
    /// true = NACK, the host wants no more.
    static bool nacked() { return T::client_rx_nack(); }
    /// S4: this client could not drive a high bit or a NACK. Cleared by
    /// any START, or here.
    static bool collision() { return T::collision(); }
    static void clear_collision() { T::clear_client_flags(TWI_COLL_bm); }
    static bool bus_error() { return T::client_bus_error(); }
    static void clear_bus_error() { T::clear_client_flags(TWI_BUSERR_bm); }

    /// Wait (bounded) for the next address packet or STOP.
    static bool wait_address(uint32_t spins = 500'000u) {
        for (;;) {
            if (T::address_flag()) return true;
            if (spins-- == 0) return false;
        }
    }
    /// Wait (bounded) for the next data byte / completed transmit.
    static bool wait_data(uint32_t spins = 500'000u) {
        for (;;) {
            if (T::data_flag()) return true;
            if (spins-- == 0) return false;
        }
    }

    static void enable_data_interrupt(bool on) { T::enable_data_interrupt(on); }
    static void enable_address_interrupt(bool on) { T::enable_address_interrupt(on); }
    static void enable_stop_interrupt(bool on) { T::enable_stop_interrupt(on); }

    /// The address-match space, changeable while enabled.
    static void address(uint8_t addr7, bool general_call = false) {
        T::client_address(addr7, general_call);
    }
    static void address_mask(uint8_t mask7) { T::address_mask(mask7); }
    static void second_address(uint8_t addr7) { T::second_address(addr7); }
    static void promiscuous(bool on) { T::promiscuous(on); }

    /// Interrupt body (TWIn_TWIS_vect): called from the program's ISR,
    /// it returns the SSTATUS it found for the handler to decide on.
    /// Clears nothing: DIF and APIF clear when the handler responds
    /// (SCMD) or touches SDATA.
    [[gnu::always_inline]] static typename T::ClientIsr isr() { return T::take_client(); }

    /// ClockUser: a client derives no rate from CLK_PER - the host does
    /// the clocking - but the bus error detector and the Stop interrupt
    /// need CLK_PER >= 4 x f_SCL (29.5.12, 29.5.10), so the peripheral
    /// clock is kept for that readback, and the instance's own record of
    /// it (Twi<n>::clk_per_hz(), which unstick() times its pulses from) is
    /// moved too: on an instance with no host that record is nobody
    /// else's to follow, and with a host its commit writes the same rate.
    /// Always ready (the far end drives the bus, and quieting it is the
    /// protocol's); nothing is reprogrammed.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t hz) {
        clk_per_hz_ = hz;
        T::note_clock(hz);
    }
    static uint32_t max_scl_hz() { return clk_per_hz_ / 4u; }
    /// Can this client see bus errors and STOPs at this SCL?
    static bool can_follow(uint32_t scl_hz) {
        return clk_per_hz_ != 0 && scl_hz <= clk_per_hz_ / 4u;
    }

    static void release() { T::release(); }

private:
    static void apply_address(const Options& o) {
        T::client_address(o.address, o.general_call);
        if (o.second_address) T::second_address(o.address_mask);
        else T::address_mask(o.address_mask);
    }
    static void apply_client_bits(const Options& o) {
        T::promiscuous(o.promiscuous);
        T::client_smart(o.smart);
        T::enable_data_interrupt(o.data_interrupt);
        T::enable_address_interrupt(o.address_interrupt);
        T::enable_stop_interrupt(o.stop_interrupt);
    }

    static inline uint32_t clk_per_hz_ = 0;
    static inline bool smart_ = false;
};

static_assert(ClockUser<I2cHost<0>>);
static_assert(ClockUser<I2cClient<0>>);

} // namespace brio
