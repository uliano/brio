/*
 * usart.hpp
 *
 * The USART of the AVR DA/DB (DS40002247B ch. 27) and of the AVR EA
 * (DS40002443A ch. 25, the DB's chapter register for register under a
 * route table of another shape) as a serial port for a program: the
 * console a program prints to and reads lines from, a byte transport to
 * another chip, or one of the other shapes the peripheral offers (a
 * one-wire half-duplex line, RS-485, a synchronous link, a host SPI,
 * IrDA, auto-baud). docs/avrxt/usart.md is the document. The header has
 * two strata:
 *
 *  the resource - Usart<n>: the typed view of one instance. A config
 *  struct owns the whole configuration (route, communication mode, frame
 *  format, receiver mode, baud register, the half-duplex bits, the
 *  IRCOM pulse lengths); init<cfg>() folds it and refuses at compile
 *  time what this package cannot bond, init(cfg) computes it at run
 *  time and returns false instead. Then the verbs the modes share:
 *  enable/disable of each direction, the frame format, the baud
 *  register and its readback, the status flags with their write-one-
 *  to-clear discipline, the interrupt enables, the interrupt bodies
 *  (receive / clear_txc), and release() - route back to NONE with the
 *  pins handed to PORT.
 *
 *  the tasks - what an application names, each a mode with its knobs in
 *  the application's units (a clock and a baud rate; the resource
 *  speaks BAUD register values):
 *    Uart<n, route>        interrupt-driven full-duplex byte transport
 *                          (ByteSink + ByteSource; the console)
 *    OneWire<n, route>     half duplex on TXD (LBME + ODME + pull-up)
 *    Rs485<n, route>       transport with the automatic XDIR drive enable
 *    SyncHost<n, route>    synchronous USART, XCK driven out
 *    SyncClient<n, route>  synchronous USART, XCK taken in
 *    MspiHost<n, route>    Host SPI mode (UDORD/UCPHA, S = 2)
 *    IrdaLink<n, route>    IRCOM with the TX/RX pulse-length knobs
 *    AutoBaud<n, route>    GENAUTO / LINAUTO arming and recovery
 *  A task owns its instance; two tasks on one Usart<n> is the app's bug.
 *  MPCM is not a task: it is a receiver filter on the resource
 *  (multiprocessor(bool)), and start-of-frame detection is a verb, not
 *  a configuration field - the errata below say why.
 *
 * The smallest use, the console on USART2's ALT1 route (TXD PF4, RXD
 * PF5), in the shape the apps spell it:
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   constexpr SysClock clock;
 *   using Serial = brio::Uart<2, brio::Route::alt1>;
 *   constexpr Serial serial;                 // the tag print() takes
 *
 *   ISR(USART2_RXC_vect) { Serial::rxc(); }
 *   ISR(USART2_DRE_vect) { Serial::dre(); }
 *
 *   int main() {
 *       SysClock::init();
 *       Serial::init(clock, 460800);
 *       sei();
 *       brio::print(serial, "hello", brio::crlf);
 *   }
 *
 * The route brings its pads: init() writes PORTMUX and the pins'
 * directions itself. The baud divisor is computed from Clock::hz, the
 * rate the clock type claims, so init() runs after the clock's; and it
 * is not checked there - a rate the register cannot express writes
 * BAUD 0, and can_baud() is the check. Both vectors are the program's
 * to bind: an unbound one is avr-libc's __bad_interrupt, a jump to
 * address 0. A console that assembles lines posts on rxc()'s answer
 * (docs/avrxt/usart.md, "How to use it").
 *
 * Which context calls what.
 *  - Setup, in main() after the clock's init() and before sei(): every
 *    init() and release(), of the resource and of the tasks. Uart::init()
 *    busy-waits 10 ms (delay_us) holding TXD idle; the resource's init()
 *    waits for nothing.
 *  - Interrupt bodies, called from the program's ISR() for the vector
 *    and from nowhere else: Uart::rxc() (USARTn_RXC_vect) and Uart::dre()
 *    (USARTn_DRE_vect). The resource names receive_as() and clear_txc()
 *    as the bodies of its RXC and TXC vectors for a program that drives
 *    it from interrupts; the polled verbs read the same registers from
 *    main context where no vector is bound to them. A handler runs to
 *    completion, no other handler interrupting it (avrxt/platform.hpp).
 *    Uart::tx_drained(), the transmit edge, is read by the program's
 *    glue in the DRE handler, right after dre().
 *  - Main context - setup, or the handler of an active object (a
 *    component of a brio program with its own event queue, served one
 *    event at a time by the kernel) - and never an interrupt handler:
 *    Uart's write_byte(), write_bulk() and print() over them, tx_room(),
 *    read_byte(), read_span() with consume(), rx_pending(), tx_idle(), rx_skips(),
 *    prepare(), commit() and set_baud(). Each ring has one producer and one
 *    consumer, and the interrupt body is the other end of both; nothing
 *    checks for a second one. The error counters are single bytes,
 *    readable from any context.
 *  - What waits: Uart's transmit and receive verbs never do (print()
 *    spins on a full ring, util/print.hpp), and neither do
 *    Uart::set_baud() and a DynamicClock's prepare(): they answer busy
 *    until tx_idle(), the drain being the caller's (the transmit edge,
 *    then tx_tail_frames frames). The resource's send(), wait(), wait_line_idle()
 *    and the polled tasks' verbs over them spin a bounded count (500'000
 *    turns by default) and answer false or an empty optional when it
 *    runs out.
 *  - What masks: with ring sizes of at most 256 (the defaults) the rings
 *    take no critical section on this core (the comment at Uart's ring
 *    defaults). write_byte() and write_bulk() set DREIE with a
 *    read-modify-write of CTRLA that dre() may interrupt; DREIE is the
 *    only bit either side changes there and the main side's store sets
 *    it, so an interleaving costs one DRE entry that finds the ring
 *    empty and clears it again. The resource's knob verbs are
 *    read-modify-writes of CTRLA/CTRLB with no guard: setup verbs, one
 *    context at a time.
 *  - Buffers: the rings are the task's own static arrays. write_bulk()
 *    copies the caller's span, free again when it returns; read_span()
 *    hands out the ring's own bytes, valid until consume() releases them.
 *
 * Facts that shape the code (DS40002247B 27.3, 27.5; errata DS80000915F
 * 2.16.x for the DB, DS80000882C 2.15.x for the DA, DS80001048D 2.5.1
 * for the EA):
 *  - the fractional baud generator wants the divisor left-shifted by
 *    six: BAUD = 64 x f_CLK_PER / (S x f_baud) with S = 16 (normal),
 *    8 (double speed) or 2 (synchronous and Host SPI); the register's
 *    valid range is 64..65535, and in the synchronous modes only
 *    BAUD[15:6] counts - the six low bits must be zero;
 *  - RXDATAH carries the status of the frame at the head of the RX
 *    FIFO and the read of one of the two data registers shifts the
 *    FIFO: RXDATAH first, then RXDATAL - except in 9-bit low-byte-
 *    first (9BITL), where RXDATAH is the shifting read and RXDATAL
 *    must be read first. The transmit side mirrors it: TXDATAL before
 *    TXDATAH in 9BITL, TXDATAH before TXDATAL in 9BITH;
 *  - STATUS is a mix: RXCIF/DREIF are read-only conditions, while
 *    TXCIF/RXSIF/ISFIF/BDF are write-one-to-clear - cleared with a
 *    plain store of just that bit (an RMW would read every pending
 *    flag back as one and clear the lot), the pin.hpp discipline;
 *  - the RX buffer is two frames deep plus the shift register; BUFOVF
 *    is set when a new start bit arrives with all three full, and it
 *    travels with its frame through the FIFO;
 *  - disabling the transmitter waits for what is in flight and then
 *    hands TXD back to PORT as an input; disabling the receiver is
 *    immediate and flushes the buffer;
 *  - errata 2.16.1 / 2.15.1 (open drain): with the TXD pin configured
 *    as an output the pin drives high whether ODME is set or not. The
 *    documented work around - and what init() does for a one-wire
 *    config - is to leave TXD's direction at input and let the pull-up
 *    hold the line, which contradicts 27.3.1's "the TXD pin is
 *    automatically set to output by hardware". DS80001048D has no twin
 *    of it; the work around is applied on every part;
 *  - errata 2.16.2 / 2.15.2 (start-of-frame): SFDEN set while the
 *    device is in Active mode makes a read of RXDATA re-trigger the
 *    detector and corrupt the frame being received. SFDEN is therefore
 *    not a configuration field here but a pair of verbs,
 *    arm_start_of_frame() / disarm_start_of_frame(), to be used around
 *    the transition to standby. DS80001048D has no twin of it either;
 *    the verb pair stands on every part;
 *  - errata 2.16.3 (auto-baud; DS80001048D 2.5.1 on the EA, word for
 *    word): once ISFIF is set the receiver is dead and clearing the
 *    flag does not revive it - RXEN must be written 0 then 1. Every
 *    auto-baud path here goes through recover_from_isf();
 *  - the routes are PORTMUX.USARTROUTEA/B, a field per instance - two
 *    bits on the AVR DA/DB, three for the EA's USART0 (DS40002443A
 *    17.3.3-4) - with a NONE code that disconnects every pin: an
 *    instance still runs pinless (the baud generator, the transmitter's
 *    flags and its timing are all live) but LBME and ODME are not
 *    available there - both act on the TXD pad, and a pinless loop-back
 *    receives nothing (bench). Which positions a package bonds is the
 *    device header's route enums - the tables below are those enums,
 *    package by package, and the EA's route table of its data sheet.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <optional>
#include <span>
#include <avr/io.h>

#include "avrxt/delay.hpp"
#include "avrxt/device_tables.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "util/clock.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

namespace brio {

// ---- routes and pins (DS40002247B 17.5.9 - 17.5.10, DS40002443A 17.3) ------

/// USART pin routing (PORTMUX.USARTROUTEA/B), by NAME. On the AVR DA/DB
/// the values ARE the device header's group values (DEFAULT 0, ALT1 1,
/// NONE 3, the same for every instance). The AVR EA's layout gives each
/// instance its own code set (USART0 up to ALT4 with NONE = 5, USART1 an
/// ALT2, DS40002443A 17.3.3-4): there the names ALT2..ALT4 exist and every
/// route's code is the device tables' (usart_route_codes) - a name the
/// layout has not got does not exist, rather than a code that writes
/// another route. `none` is a route: an instance with no pins still runs
/// (baud generator, internal loop-back).
enum class UsartRoute : uint8_t {
    def = 0,
    alt1 = 1,
#if PORTMUX_USART0_gm == 0x07   // the AVR EA's layout (device tables' portmux_layout)
    alt2 = 2,
#endif
    none = 3,
#if PORTMUX_USART0_gm == 0x07
    alt3 = 4,
    alt4 = 5,
#endif
};
static_assert(portmux_layout != PortmuxLayout::dx ||
              (static_cast<uint8_t>(UsartRoute::def) == PORTMUX_USART0_DEFAULT_gv &&
               static_cast<uint8_t>(UsartRoute::alt1) == PORTMUX_USART0_ALT1_gv &&
               static_cast<uint8_t>(UsartRoute::none) == PORTMUX_USART0_NONE_gv),
              "the route codes must be the device header's group values");

/// The name the console call sites use.
using Route = UsartRoute;

/// The code a route writes into instance n's field: the value itself on
/// the AVR DA/DB, the device tables' per-instance code on the AVR EA
/// (route_absent for a route the instance has not got).
constexpr uint8_t usart_route_code(uint8_t n, UsartRoute r) {
    if constexpr (portmux_layout == PortmuxLayout::dx) {
        (void)n;
        return static_cast<uint8_t>(r);
    } else {
        return n < usart_count ? usart_route_codes[n][static_cast<uint8_t>(r)] : route_absent;
    }
}

/// The route a field code means for instance n (`none` for a code no
/// route of the instance carries).
constexpr UsartRoute usart_route_of_code(uint8_t n, uint8_t code) {
    if constexpr (portmux_layout == PortmuxLayout::dx) {
        (void)n;
        return static_cast<UsartRoute>(code);
    } else {
        for (uint8_t i = 0; i < 6; ++i) {
            if (usart_route_code(n, static_cast<UsartRoute>(i)) == code) {
                return static_cast<UsartRoute>(i);
            }
        }
        return UsartRoute::none;
    }
}

// The pin count of this package (device_tables.hpp's package_pins) is
// what distinguishes the route tables below.

/// The port every USART's four signals live on, on the AVR DA/DB: one
/// port per instance, the default route on pins 0..3 and ALT1 on pins
/// 4..7 of it.
constexpr char usart_port_letter(uint8_t n) {
    switch (n) {
        case 0: return 'A';
        case 1: return 'C';
        case 2: return 'F';
        case 3: return 'B';
        case 4: return 'E';
        case 5: return 'G';
        default: return '?';
    }
}

/// The four signals of a route (27.2.2), in pin order.
enum class UsartSignal : uint8_t { txd = 0, rxd = 1, xck = 2, xdir = 3 };

/// Where one signal of one route sits, and whether THIS package bonds
/// it out. `bonded == false` means the silicon has the function but no
/// pin for it here: the instance stays usable, only the modes that
/// need that signal are refused.
struct UsartPin {
    char port = '?';
    uint8_t pin = 0;
    bool bonded = false;
    constexpr explicit operator bool() const { return bonded; }
};

#if PORTMUX_USART0_gm == 0x07
// ---- the AVR EA's route table ------------------------------------------------
// One per-signal row per route (DS40002443A 17.3.3-4, table 3-1; the
// header's route enum comments say the same), every signal of ONE route on
// one port - but a route may move the instance to another port:
//   USART0 DEFAULT PA0-PA3   ALT1 PA4-PA7   ALT2 PA2,PA3 (TXD/RXD only)
//          ALT3 PD4-PD7      ALT4 PC1-PC3 (no XDIR)
//   USART1 DEFAULT PC0-PC3   ALT1 PC4-PC7 (48 pins)   ALT2 PD6,PD7 (TXD/RXD)
//   USART2 DEFAULT PF0-PF3 (28 pins: PF0/PF1 only)    ALT1 PF4,PF5 (TXD/RXD,
//                                                     32 and 48 pins)

/// The port a route's signals live on.
constexpr char usart_route_port(uint8_t n, UsartRoute r) {
    if (n == 0) return r == UsartRoute::alt3 ? 'D' : r == UsartRoute::alt4 ? 'C' : 'A';
    if (n == 1) return r == UsartRoute::alt2 ? 'D' : 'C';
    return 'F';
}

constexpr bool usart_route_exists(uint8_t n, UsartRoute r) {
    if (n >= usart_count) return false;
    if (usart_route_code(n, r) == route_absent) return false;
    if (r != UsartRoute::alt1) return true;            // every other route on every package
    return n == 0 || (n == 1 ? package_pins >= 48 : package_pins >= 32);
}

constexpr UsartPin usart_pin(uint8_t n, UsartRoute r, UsartSignal s) {
    if (!usart_route_exists(n, r) || r == UsartRoute::none) {
        return {};
    }
    uint8_t first = 0, signals = 4;
    if (n == 0) {
        if (r == UsartRoute::alt1 || r == UsartRoute::alt3) first = 4;
        else if (r == UsartRoute::alt2) { first = 2; signals = 2; }
        else if (r == UsartRoute::alt4) { first = 1; signals = 3; }
    } else if (n == 1) {
        if (r == UsartRoute::alt1) first = 4;
        else if (r == UsartRoute::alt2) { first = 6; signals = 2; }
    } else {
        if (r == UsartRoute::alt1) { first = 4; signals = 2; }
        else if (package_pins < 32) signals = 2;        // PORTF bonds PF0, PF1, PF6, PF7
    }
    const uint8_t idx = static_cast<uint8_t>(s);
    return {usart_route_port(n, r), static_cast<uint8_t>(first + idx), idx < signals};
}

#else
// ---- the AVR DA/DB's route table ---------------------------------------------

/// The port a route's signals live on: the instance's own.
constexpr char usart_route_port(uint8_t n, UsartRoute) { return usart_port_letter(n); }

/// Whether this package offers a route at all (the device header's
/// route enum for the instance either lists ALT1 or it does not).
constexpr bool usart_route_exists(uint8_t n, UsartRoute r) {
    if (n >= usart_count) return false;
    if (r == UsartRoute::none || r == UsartRoute::def) return true;
    switch (n) {
        case 0: return true;                              // PA4..PA7 on every package
        case 1: return package_pins >= 48;                // PC4..PC7: 48 and 64 pins
        case 2: return package_pins >= 32;                // PF4/PF5: 32 pins and up
        case 3: return true;                              // PB4/PB5: the instance is 48+ already
        case 4: return package_pins >= 64;                // PE4..PE7: 64 pins only
        default: return true;                             // USART5 is 64-pin only
    }
}

/// The position of one signal, package by package. The facts are the
/// device headers' route enum comments:
///   USART0 PA0-PA3 / PA4-PA7        every package, all four signals
///   USART1 PC0-PC3 / PC4-PC7        ALT1 from 48 pins up
///   USART2 PF0-PF3 / PF4,PF5        28 pins bond PF0/PF1 only, so the
///                                   default route has no XCK/XDIR
///                                   there; ALT1 has no XCK position on
///                                   any package and keeps XDIR on PF3
///                                   (AVR DB only - the DA route tables
///                                   list no XDIR for it: device
///                                   tables' usart2_alt1_has_xdir)
///   USART3 PB0-PB3 / PB4-PB7        48 pins stop at PB5: ALT1 has
///                                   TXD/RXD but no XCK/XDIR
///   USART4 PE0-PE3 / PE4-PE7        48 pins stop at PE3: no ALT1
///   USART5 PG0-PG3 / PG4-PG7        64 pins only, all four signals
constexpr UsartPin usart_pin(uint8_t n, UsartRoute r, UsartSignal s) {
    if (!usart_route_exists(n, r) || r == UsartRoute::none) {
        return {};
    }
    const char port = usart_port_letter(n);
    const uint8_t idx = static_cast<uint8_t>(s);
    const uint8_t pin = static_cast<uint8_t>((r == UsartRoute::alt1 ? 4 : 0) + idx);
    if (r == UsartRoute::def) {
        // PORTF on a 28-pin package bonds PF0, PF1 and PF6 only.
        if (n == 2 && idx >= 2 && package_pins < 32) return {port, pin, false};
        return {port, pin, true};
    }
    // ALT1
    if (n == 2) {
        if (idx == 2) return {port, pin, false};       // no XCK position in this route
        if (idx == 3) {
            // AVR DB: the route table keeps XDIR on PF3, the DEFAULT
            // route's own pin; AVR DA: no XDIR in this route.
            if constexpr (usart2_alt1_has_xdir) {
                return {port, 3, true};
            } else {
                return {port, pin, false};
            }
        }
        return {port, pin, true};
    }
    if (n == 3 && idx >= 2 && package_pins < 64) return {port, pin, false};
    return {port, pin, true};
}
#endif

// ---- the knobs (27.5.6 - 27.5.11) --------------------------------------------

/// CMODE: which protocol the instance speaks (the values ARE the codes).
enum class UsartMode : uint8_t {
    async = USART_CMODE_ASYNCHRONOUS_gc,  ///< asynchronous USART
    sync = USART_CMODE_SYNCHRONOUS_gc,    ///< synchronous USART on XCK
    ircom = USART_CMODE_IRCOM_gc,         ///< IrDA pulse modulation
    mspi = USART_CMODE_MSPI_gc,           ///< Host SPI
};

/// PMODE.
enum class UsartParity : uint8_t {
    none = USART_PMODE_DISABLED_gc,
    even = USART_PMODE_EVEN_gc,
    odd = USART_PMODE_ODD_gc,
};

/// CHSIZE. The two nine-bit codes differ only in which data register
/// shifts the FIFO - see the read/write order in the header comment.
enum class UsartBits : uint8_t {
    five = USART_CHSIZE_5BIT_gc,
    six = USART_CHSIZE_6BIT_gc,
    seven = USART_CHSIZE_7BIT_gc,
    eight = USART_CHSIZE_8BIT_gc,
    nine_low_first = USART_CHSIZE_9BITL_gc,
    nine_high_first = USART_CHSIZE_9BITH_gc,
};

/// True when the code is one of the two nine-bit ones.
constexpr bool usart_is_9bit(UsartBits b) {
    return b == UsartBits::nine_low_first || b == UsartBits::nine_high_first;
}

/// How many data bits a code carries (5..9).
constexpr uint8_t usart_data_bits(UsartBits b) {
    switch (b) {
        case UsartBits::five: return 5;
        case UsartBits::six: return 6;
        case UsartBits::seven: return 7;
        case UsartBits::eight: return 8;
        default: return 9;
    }
}

/// RXMODE: the receiver's sampling regime. The three non-normal ones
/// are asynchronous-only (27.5.7).
enum class UsartRxMode : uint8_t {
    normal = USART_RXMODE_NORMAL_gc,
    clk2x = USART_RXMODE_CLK2X_gc,      ///< double speed: 8 samples per bit
    genauto = USART_RXMODE_GENAUTO_gc,  ///< generic auto-baud
    linauto = USART_RXMODE_LINAUTO_gc,  ///< LIN constrained auto-baud
};

/// CTRLD.ABW: how far the LIN sync field may drift (27.5.11).
enum class UsartAbWindow : uint8_t {
    wdw0 = USART_ABW_WDW0_gc,   ///< 32 +-6 (18 %)
    wdw1 = USART_ABW_WDW1_gc,   ///< 32 +-5 (15 %)
    wdw2 = USART_ABW_WDW2_gc,   ///< 32 +-7 (21 %)
    wdw3 = USART_ABW_WDW3_gc,   ///< 32 +-8 (25 %)
};

/// The frame format the tasks pass around (CTRLC's normal-mode half).
struct UsartFormat {
    UsartBits bits = UsartBits::eight;
    UsartParity parity = UsartParity::none;
    bool two_stop = false;
};

/// Everything one instance is configured with. `baud` is the BAUD
/// REGISTER value (usart_baud_reg() computes it from a clock and a
/// rate) - the resource speaks the register, the tasks speak hertz.
struct UsartConfig {
    UsartRoute route = UsartRoute::def;
    UsartMode mode = UsartMode::async;
    UsartBits bits = UsartBits::eight;
    UsartParity parity = UsartParity::none;
    bool two_stop = false;              ///< SBMODE (the receiver ignores it)
    UsartRxMode rx_mode = UsartRxMode::normal;
    uint16_t baud = 0;                  ///< BAUD register value, 64..65535
    bool rx = true;                     ///< RXEN
    bool tx = true;                     ///< TXEN
    bool loop_back = false;             ///< LBME: TXD feeds the receiver, RXD is released
    bool open_drain = false;            ///< ODME: the transmitter can only pull low
    bool rs485 = false;                 ///< XDIR driven around every frame
    bool multiprocessor = false;        ///< MPCM: only address frames pass the filter
    bool sync_client = false;           ///< synchronous mode: XCK is an input
    bool lsb_first = false;             ///< Host SPI UDORD
    bool sample_trailing = false;       ///< Host SPI UCPHA
    bool irda_event_input = false;      ///< EVCTRL.IREI: the IRCOM receiver listens to a channel
    uint8_t tx_pulse = 0;               ///< TXPLCTRL (IRCOM): 0 = 3/16 of a bit
    uint8_t rx_pulse = 0;               ///< RXPLCTRL (IRCOM): 0 = no filtering
    UsartAbWindow ab_window = UsartAbWindow::wdw0;
    bool debug_run = false;             ///< keep running while the debugger holds the CPU
};

/// Samples per bit, S in the baud equations (27.3.2.2.1).
constexpr uint8_t usart_samples(UsartMode mode, UsartRxMode rx = UsartRxMode::normal) {
    if (mode == UsartMode::sync || mode == UsartMode::mspi) return 2;
    return rx == UsartRxMode::clk2x ? 8 : 16;
}

/// BAUD = 64 x f_CLK_PER / (S x f_baud), rounded to nearest. In the
/// synchronous modes only BAUD[15:6] is the divisor and the fraction
/// must be zero, so the divisor is rounded and then shifted. Returns 0
/// when the rate is out of the register's 64..65535 range - callers
/// refuse. The intermediate 64/S x f_CLK_PER stays inside 32 bits for
/// peripheral clocks up to 134 MHz (S = 2), so no 64-bit division is
/// dragged into a driver.
constexpr uint16_t usart_baud_reg(uint32_t clk_per_hz, uint32_t baud, uint8_t samples = 16) {
    if (baud == 0 || samples == 0) return 0;
    if (samples == 2) {
        const uint32_t div = (clk_per_hz + baud) / (2u * baud);   // round to nearest
        if (div < 1u || div > 0x3FFu) return 0;
        return static_cast<uint16_t>(div << 6);
    }
    const uint32_t mul = 64u / samples;                            // 4 or 8
    const uint32_t reg = (clk_per_hz * mul + baud / 2u) / baud;
    if (reg < 64u || reg > 65535u) return 0;
    return static_cast<uint16_t>(reg);
}

/// The rate a BAUD register value actually produces at a peripheral
/// clock - what the fractional generator settled on, not what was
/// asked for.
constexpr uint32_t usart_actual_baud(uint32_t clk_per_hz, uint16_t reg, uint8_t samples = 16) {
    if (reg == 0 || samples == 0) return 0;
    if (samples == 2) {
        const uint16_t div = static_cast<uint16_t>(reg >> 6);
        return div ? clk_per_hz / (2u * div) : 0;
    }
    return (clk_per_hz * (64u / samples)) / reg;
}

/// The slowest peripheral clock that can still produce `baud`
/// (BAUD >= 64 means f_CLK_PER >= S x f_baud).
constexpr uint32_t usart_min_clock_hz(uint32_t baud, uint8_t samples = 16) {
    return baud * samples;
}

/// Is this configuration legal on this package? Route must exist; the
/// synchronous roles and Host SPI need an XCK pin; RS-485 needs XDIR;
/// the half-duplex bits need a TXD pin; the non-normal receiver modes
/// are asynchronous-only (27.5.7).
template <uint8_t n>
constexpr bool usart_config_valid(const UsartConfig& c) {
    if (n >= usart_count) return false;
    if (!usart_route_exists(n, c.route)) return false;
    const bool pinless = c.route == UsartRoute::none;
    if (c.mode == UsartMode::sync || c.mode == UsartMode::mspi) {
        if (c.rx_mode != UsartRxMode::normal) return false;
        if (pinless || !usart_pin(n, c.route, UsartSignal::xck).bonded) return false;
    }
    if (c.mode == UsartMode::ircom && c.rx_mode != UsartRxMode::normal) return false;
    if (c.rs485 && (pinless || !usart_pin(n, c.route, UsartSignal::xdir).bonded)) return false;
    // LBME and ODME both act on the TXD PAD - bench-measured: with
    // PORTMUX at NONE a loop-back receives nothing, because the
    // internal connection is taken at the pin, not at the shifter.
    if ((c.open_drain || c.loop_back) &&
        (pinless || !usart_pin(n, c.route, UsartSignal::txd).bonded)) return false;
    return true;
}

/// One received frame with the status bits that travelled with it.
struct UsartFrame {
    uint16_t data = 0;
    bool frame_error = false;
    bool parity_error = false;
    bool overflow = false;

    constexpr bool clean() const { return !frame_error && !parity_error && !overflow; }
};

// ---- the resource -------------------------------------------------------------

template <uint8_t n>
class Usart {
    static_assert(n < usart_count,
                  "no such USART on this package (28/32 pins: USART0..2, "
                  "48: ..USART4, 64: ..USART5)");

public:
    Usart() = delete;

    static constexpr uint8_t index = n;

    /// The event vocabulary of this instance (evsys.hpp).
    using XckEvent = EvUsartXck<n>;    ///< generator: XCK level in the host modes
    using IrdaIn = EvUsartIrda<n>;     ///< user: the IRCOM receiver's input channel

    // ---- the route table of this instance --------------------------------

    static constexpr bool has_route(UsartRoute r) { return usart_route_exists(n, r); }
    static constexpr UsartPin txd(UsartRoute r) { return usart_pin(n, r, UsartSignal::txd); }
    static constexpr UsartPin rxd(UsartRoute r) { return usart_pin(n, r, UsartSignal::rxd); }
    static constexpr UsartPin xck(UsartRoute r) { return usart_pin(n, r, UsartSignal::xck); }
    static constexpr UsartPin xdir(UsartRoute r) { return usart_pin(n, r, UsartSignal::xdir); }

    /// The route in force since the last init()/release().
    static UsartRoute route() { return route_; }

    // ---- configuration ---------------------------------------------------

    /// Compile-time form: what this package cannot bond is refused here.
    template <UsartConfig cfg>
    static void init() {
        static_assert(usart_route_exists(n, cfg.route),
                      "this part has not got this USART route, or this package does not bond "
                      "it (usart_route_exists)");
        static_assert(usart_config_valid<n>(cfg),
                      "this USART configuration is not legal on this package: a "
                      "synchronous or Host SPI mode needs an XCK pin, RS-485 needs "
                      "XDIR, and the non-normal receiver modes are asynchronous only");
        (void)init(cfg);
    }

    /// Run-time form. Stops the instance, releases the pins of the old
    /// route, routes and drives the new ones, writes the whole register
    /// set, then enables the directions asked for. False (and nothing
    /// programmed) when the config is not legal on this package.
    static bool init(const UsartConfig& cfg) {
        if (!usart_config_valid<n>(cfg)) return false;
        auto& u = regs();
        u.CTRLA = 0;                       // interrupts off before anything moves
        u.CTRLB = 0;                       // both directions off: TXD goes back to PORT
        bits_ = cfg.bits;
        mode_ = cfg.mode;
        rx_mode_ = cfg.rx_mode;
        setup_pins(cfg);
        u.BAUD = cfg.baud;
        u.CTRLC = ctrlc_byte(cfg);
        u.CTRLD = static_cast<uint8_t>(cfg.ab_window);
        u.DBGCTRL = cfg.debug_run ? USART_DBGRUN_bm : 0;
        u.EVCTRL = cfg.irda_event_input ? USART_IREI_bm : 0;
        u.TXPLCTRL = cfg.tx_pulse;         // before TXEN (27.5.14)
        u.RXPLCTRL = cfg.rx_pulse;         // before RXEN (27.5.15)
        u.STATUS = static_cast<uint8_t>(USART_TXCIF_bm | USART_RXSIF_bm |
                                        USART_ISFIF_bm | USART_BDF_bm);
        u.CTRLA = static_cast<uint8_t>(
            (cfg.loop_back ? USART_LBME_bm : 0) |
            (cfg.rs485 ? USART_RS485_bm : 0));
        u.CTRLB = static_cast<uint8_t>(
            (cfg.rx ? USART_RXEN_bm : 0) |
            (cfg.tx ? USART_TXEN_bm : 0) |
            (cfg.open_drain ? USART_ODME_bm : 0) |
            static_cast<uint8_t>(cfg.rx_mode) |
            (cfg.multiprocessor ? USART_MPCM_bm : 0));
        return true;
    }

    /// Stop the instance and hand its pins back: both directions off,
    /// interrupts off, PORTMUX to NONE, the pins this driver drove
    /// returned to inputs with their pull-up cleared. The teardown that
    /// lets another peripheral take the position (evsys.hpp's unlisten
    /// does the same for an event user).
    static void release() {
        auto& u = regs();
        u.CTRLA = 0;
        u.CTRLB = 0;
        release_pins();
        write_route(UsartRoute::none);
        route_ = UsartRoute::none;
    }

    // ---- directions ------------------------------------------------------

    /// RXEN. Disabling is immediate and flushes the RX buffer (27.3.2.4.2).
    static void enable_rx(bool on) { ctrlb(USART_RXEN_bm, on); }
    /// TXEN. Disabling waits for what is in flight, then TXD goes back
    /// to PORT as an INPUT (27.3.2.3.1) - a caller that wants the line
    /// held high must drive the pin itself afterwards.
    static void enable_tx(bool on) { ctrlb(USART_TXEN_bm, on); }
    static bool rx_enabled() { return (regs().CTRLB & USART_RXEN_bm) != 0; }
    static bool tx_enabled() { return (regs().CTRLB & USART_TXEN_bm) != 0; }
    /// Both directions off (the instance keeps its configuration).
    static void disable() { regs().CTRLB &= static_cast<uint8_t>(~(USART_RXEN_bm | USART_TXEN_bm)); }

    /// Repeated reads of the data registers until RXCIF clears
    /// (27.3.2.4.3) - the documented flush.
    static void flush_rx() {
        for (uint8_t i = 0; i < 8 && (regs().STATUS & USART_RXCIF_bm) != 0; ++i) {
            (void)receive();
        }
    }

    // ---- frame format and baud -------------------------------------------

    /// Rewrite CTRLC's frame half, keeping the communication mode.
    /// Nothing may be in flight (27.3.1).
    static void frame(const UsartFormat& f) {
        bits_ = f.bits;
        regs().CTRLC = static_cast<uint8_t>(
            static_cast<uint8_t>(mode_) | static_cast<uint8_t>(f.parity) |
            (f.two_stop ? USART_SBMODE_bm : 0) | static_cast<uint8_t>(f.bits));
    }
    static UsartBits bits() { return bits_; }
    static UsartMode mode() { return mode_; }

    static uint16_t baud_reg() { return regs().BAUD; }
    /// Writing BAUD updates the prescaler at once and corrupts anything
    /// in flight (27.5.10).
    static void baud_reg(uint16_t v) { regs().BAUD = v; }

    /// Set the rate from a peripheral clock; false (and BAUD untouched)
    /// when the register cannot express it.
    static bool set_baud(uint32_t clk_per_hz, uint32_t baud) {
        const uint16_t r = usart_baud_reg(clk_per_hz, baud, samples());
        if (r == 0) return false;
        regs().BAUD = r;
        return true;
    }
    /// What the generator really produces at this clock (the fractional
    /// divisor read back from the register).
    static uint32_t actual_baud(uint32_t clk_per_hz) {
        return usart_actual_baud(clk_per_hz, regs().BAUD, samples());
    }
    /// Samples per bit for the mode and receiver mode in force.
    static uint8_t samples() { return usart_samples(mode_, rx_mode_); }

    /// The XCK ceilings of the synchronous modes: a host divides
    /// CLK_PER by at least two (S = 2, divisor >= 1); a client must
    /// sample the incoming clock twice per edge, so its XCK must stay
    /// strictly below CLK_PER/4 (27.3.3.1.2).
    static constexpr uint32_t max_host_xck_hz(uint32_t clk_per_hz) { return clk_per_hz / 2; }
    static constexpr uint32_t max_client_xck_hz(uint32_t clk_per_hz) { return clk_per_hz / 4; }

    // ---- CTRLB knobs -----------------------------------------------------

    static void rx_mode(UsartRxMode m) {
        rx_mode_ = m;
        regs().CTRLB = static_cast<uint8_t>((regs().CTRLB & ~USART_RXMODE_gm) |
                                            static_cast<uint8_t>(m));
    }
    static UsartRxMode rx_mode() {
        return static_cast<UsartRxMode>(regs().CTRLB & USART_RXMODE_gm);
    }
    /// MPCM: with 9 data bits the ninth bit, with 5..8 the first stop
    /// bit, marks an address frame; data frames are dropped until one
    /// arrives (27.3.4.3).
    static void multiprocessor(bool on) { ctrlb(USART_MPCM_bm, on); }
    static bool multiprocessor() { return (regs().CTRLB & USART_MPCM_bm) != 0; }
    /// ODME - always with the errata work around on the pin: see
    /// setup_pins().
    static void open_drain(bool on) { ctrlb(USART_ODME_bm, on); }
    /// LBME: TXD feeds the receiver, RXD is released to other peripherals.
    static void loop_back(bool on) { ctrla(USART_LBME_bm, on); }
    static void rs485(bool on) { ctrla(USART_RS485_bm, on); }

    /// Errata 2.16.2 / 2.15.2: SFDEN must NOT stay set while the device
    /// is in Active mode - a read of RXDATA during a reception re-arms
    /// the detector and the frame restarts corrupted. So: arm it right
    /// before going to standby, disarm it on the way back, and only
    /// where the protocol guarantees no frame is already arriving.
    static void arm_start_of_frame() { ctrlb(USART_SFDEN_bm, true); }
    static void disarm_start_of_frame() { ctrlb(USART_SFDEN_bm, false); }
    static bool start_of_frame_armed() { return (regs().CTRLB & USART_SFDEN_bm) != 0; }

    // ---- the remaining registers -----------------------------------------

    static void auto_baud_window(UsartAbWindow w) { regs().CTRLD = static_cast<uint8_t>(w); }
    static UsartAbWindow auto_baud_window() { return static_cast<UsartAbWindow>(regs().CTRLD); }
    /// EVCTRL.IREI: the IRCOM receiver takes its input from an event
    /// channel instead of RXD (27.3.3.2.7).
    static void irda_event_input(bool on) { regs().EVCTRL = on ? USART_IREI_bm : 0; }
    template <uint8_t ch>
    static void irda_on(EventChannel<ch> c) {
        IrdaIn::listen(c);
        regs().EVCTRL = USART_IREI_bm;
    }
    /// TXPLCTRL: 0 = 3/16 of a bit, 1..0xFE = that many CLK_PER, 0xFF =
    /// no pulse coding (the pass-through that makes IRCOM a plain
    /// half-duplex/loop-back path). Write it before TXEN.
    static void tx_pulse(uint8_t v) { regs().TXPLCTRL = v; }
    static uint8_t tx_pulse() { return regs().TXPLCTRL; }
    /// RXPLCTRL: 0 = no filter, else RXPL + 1 samples of pulse are
    /// needed for a logical zero. Write it before RXEN.
    static void rx_pulse(uint8_t v) { regs().RXPLCTRL = static_cast<uint8_t>(v & USART_RXPL_gm); }
    static uint8_t rx_pulse() { return regs().RXPLCTRL; }
    static void debug_run(bool on) { regs().DBGCTRL = on ? USART_DBGRUN_bm : 0; }

    // ---- status (27.5.5) --------------------------------------------------

    static uint8_t status() { return regs().STATUS; }
    static bool rxc_flag() { return (regs().STATUS & USART_RXCIF_bm) != 0; }
    static bool dre_flag() { return (regs().STATUS & USART_DREIF_bm) != 0; }
    static bool txc_flag() { return (regs().STATUS & USART_TXCIF_bm) != 0; }
    static bool rxs_flag() { return (regs().STATUS & USART_RXSIF_bm) != 0; }
    static bool isf_flag() { return (regs().STATUS & USART_ISFIF_bm) != 0; }
    static bool break_flag() { return (regs().STATUS & USART_BDF_bm) != 0; }

    // The write-one-to-clear half of STATUS: PLAIN stores of the single
    // bit (an RMW would write back every flag it read and clear them
    // all) - the pin.hpp INTFLAGS discipline.
    /// ISR body for USARTn_TXC_vect.
    [[gnu::always_inline]] static void clear_txc() { regs().STATUS = USART_TXCIF_bm; }
    static void clear_rxs() { regs().STATUS = USART_RXSIF_bm; }
    static void clear_isf() { regs().STATUS = USART_ISFIF_bm; }
    static void clear_break() { regs().STATUS = USART_BDF_bm; }
    /// STATUS.WFB: treat the next incoming frame as a break of any
    /// length (GENAUTO only; it disarms itself after that frame). The
    /// bit is WRITE-ONLY (27.5.5) - there is no reading back whether an
    /// arming is still pending, so no verb offers to.
    static void wait_for_break() { regs().STATUS = USART_WFB_bm; }

    /// Errata 2.16.3: once ISFIF is set the receiver is dead, and
    /// clearing the flag does not revive it - RXEN must go 0 then 1.
    /// Every auto-baud path calls this after seeing the flag.
    static void recover_from_isf() {
        clear_isf();
        auto& u = regs();
        const uint8_t b = u.CTRLB;
        u.CTRLB = static_cast<uint8_t>(b & ~USART_RXEN_bm);
        u.CTRLB = static_cast<uint8_t>(b | USART_RXEN_bm);
    }

    // ---- interrupts (27.5.6) ---------------------------------------------

    static void enable_rxc_interrupt(bool on) { ctrla(USART_RXCIE_bm, on); }
    static void enable_txc_interrupt(bool on) { ctrla(USART_TXCIE_bm, on); }
    static void enable_dre_interrupt(bool on) { ctrla(USART_DREIE_bm, on); }
    /// RXSIE shares the RXC vector: it fires on a start bit detected in
    /// standby (with SFDEN armed).
    static void enable_rxs_interrupt(bool on) { ctrla(USART_RXSIE_bm, on); }
    /// ABEIE shares the RXC vector too: it fires on ISFIF.
    static void enable_autobaud_error_interrupt(bool on) { ctrla(USART_ABEIE_bm, on); }

    // ---- data -------------------------------------------------------------

    /// Read the frame at the head of the RX FIFO with its status, in
    /// the order the character size demands. Compile-time character
    /// size: no branch in the ISR. ISR body for USARTn_RXC_vect.
    template <UsartBits b>
    [[gnu::always_inline]] static UsartFrame receive_as() {
        if constexpr (b == UsartBits::nine_low_first) {
            // RXDATAH is the shifting read here: the low byte first.
            const uint8_t lo = regs().RXDATAL;
            const uint8_t hi = regs().RXDATAH;
            return frame_of(hi, lo);
        } else {
            const uint8_t hi = regs().RXDATAH;   // status of THIS frame
            const uint8_t lo = regs().RXDATAL;   // shifts the FIFO
            return frame_of(hi, lo);
        }
    }
    /// Same, honouring the character size configured by init().
    static UsartFrame receive() {
        return bits_ == UsartBits::nine_low_first ? receive_as<UsartBits::nine_low_first>()
                                                  : receive_as<UsartBits::eight>();
    }

    /// Load one frame into the transmit buffer, in the order the
    /// character size demands. DREIF must be set (27.5.3).
    template <UsartBits b>
    [[gnu::always_inline]] static void transmit_as(uint16_t v) {
        if constexpr (b == UsartBits::nine_low_first) {
            regs().TXDATAL = static_cast<uint8_t>(v);
            regs().TXDATAH = static_cast<uint8_t>((v >> 8) & USART_DATA8_bm);   // shifts
        } else if constexpr (b == UsartBits::nine_high_first) {
            regs().TXDATAH = static_cast<uint8_t>((v >> 8) & USART_DATA8_bm);
            regs().TXDATAL = static_cast<uint8_t>(v);                            // shifts
        } else {
            regs().TXDATAL = static_cast<uint8_t>(v);
        }
    }
    /// Same, honouring the character size configured by init().
    static void transmit(uint16_t v) {
        switch (bits_) {
            case UsartBits::nine_low_first: transmit_as<UsartBits::nine_low_first>(v); break;
            case UsartBits::nine_high_first: transmit_as<UsartBits::nine_high_first>(v); break;
            default: transmit_as<UsartBits::eight>(v); break;
        }
    }

    // ---- polled convenience (the non-interrupt tasks) ---------------------

    /// Wait (bounded) for room in the transmit buffer, then load a
    /// frame. False when the spin budget ran out - a caller that wants
    /// to block forever polls dre_flag() itself.
    static bool send(uint16_t v, uint32_t spins = 500'000u) {
        while (!dre_flag()) {
            if (spins-- == 0) return false;
        }
        transmit(v);
        return true;
    }
    /// One frame if the receiver has one.
    static std::optional<UsartFrame> poll() {
        if (!rxc_flag()) return {};
        return receive();
    }
    /// Wait (bounded) for a frame.
    static std::optional<UsartFrame> wait(uint32_t spins = 500'000u) {
        while (!rxc_flag()) {
            if (spins-- == 0) return {};
        }
        return receive();
    }
    /// Wait (bounded) for the line to go idle, then CLEAR TXCIF - so
    /// what a later call reports is the NEXT transmission finishing, not
    /// this one. Two calls in a row therefore do not both return at
    /// once: the second spins out its whole budget (bench: a half-duplex
    /// turnaround that waited here twice stayed deaf for 60 ms and lost
    /// the answer). One call per burst.
    static bool wait_line_idle(uint32_t spins = 500'000u) {
        while (!txc_flag()) {
            if (spins-- == 0) return false;
        }
        clear_txc();
        return true;
    }

    // ---- registers and pins ----------------------------------------------

    static constexpr USART_t& regs() {
        if constexpr (n == 0) return USART0;
        else if constexpr (n == 1) return USART1;
        else if constexpr (n == 2) return USART2;
#ifdef USART3
        else if constexpr (n == 3) return USART3;
#endif
#ifdef USART4
        else if constexpr (n == 4) return USART4;
#endif
#ifdef USART5
        else if constexpr (n == 5) return USART5;
#endif
        else return USART0;
    }

    /// PORTMUX position of this instance's route field (the device
    /// header's own group position, device_tables.hpp).
    static constexpr uint8_t route_gp() { return usart_route_gp(n); }

    /// The route register holding this instance's field: USARTROUTEB for
    /// an instance whose field overlaps a lower instance's in USARTROUTEA
    /// (device_tables.hpp's usart_route_in_b: USART4..5 on the AVR DA/DB).
    /// The second register only exists on the parts that need it.
    static volatile uint8_t& route_reg() {
#ifdef PORTMUX_USARTROUTEB
        if constexpr (usart_route_in_b(n)) return PORTMUX.USARTROUTEB;
        else return PORTMUX.USARTROUTEA;
#else
        static_assert(!usart_route_in_b(n), "a route field in a register this part has not got");
        return PORTMUX.USARTROUTEA;
#endif
    }

    /// Write this instance's route field: the route's CODE (the device
    /// tables' usart_route_codes) into the header's mask and position.
    static void write_route(UsartRoute r) {
        constexpr uint8_t gp = route_gp();
        constexpr uint8_t gm = usart_route_gm(n);
        volatile uint8_t& reg = route_reg();
        if constexpr (portmux_layout == PortmuxLayout::dx) {
            reg = static_cast<uint8_t>((reg & ~gm) |
                                       static_cast<uint8_t>(static_cast<uint8_t>(r) << gp));
        } else {
            reg = static_cast<uint8_t>((reg & ~gm) |
                                       static_cast<uint8_t>(usart_route_code(n, r) << gp));
        }
    }

    /// The route the field reads back as (a code no route of this
    /// instance carries reads as `none`).
    static UsartRoute routed() {
        constexpr uint8_t gp = route_gp();
        constexpr uint8_t gm = usart_route_gm(n);
        if constexpr (portmux_layout == PortmuxLayout::dx) {
            return static_cast<UsartRoute>((route_reg() & gm) >> gp);
        } else {
            return usart_route_of_code(n, static_cast<uint8_t>((route_reg() & gm) >> gp));
        }
    }

private:
    static constexpr uint8_t ctrlc_byte(const UsartConfig& c) {
        if (c.mode == UsartMode::mspi) {
            return static_cast<uint8_t>(USART_CMODE_MSPI_gc |
                                        (c.lsb_first ? USART_UDORD_bm : 0) |
                                        (c.sample_trailing ? USART_UCPHA_bm : 0));
        }
        return static_cast<uint8_t>(static_cast<uint8_t>(c.mode) |
                                    static_cast<uint8_t>(c.parity) |
                                    (c.two_stop ? USART_SBMODE_bm : 0) |
                                    static_cast<uint8_t>(c.bits));
    }

    static constexpr UsartFrame frame_of(uint8_t hi, uint8_t lo) {
        return {static_cast<uint16_t>(((hi & USART_DATA8_bm) ? 0x100u : 0u) | lo),
                (hi & USART_FERR_bm) != 0,
                (hi & USART_PERR_bm) != 0,
                (hi & USART_BUFOVF_bm) != 0};
    }

    static void ctrla(uint8_t bit, bool on) {
        if (on) regs().CTRLA |= bit; else regs().CTRLA &= static_cast<uint8_t>(~bit);
    }
    static void ctrlb(uint8_t bit, bool on) {
        if (on) regs().CTRLB |= bit; else regs().CTRLB &= static_cast<uint8_t>(~bit);
    }

    /// Route, then give PORT the directions the mode needs. Runs off
    /// the route table (a run-time port/pin lookup, pin.hpp's
    /// port_by_letter / pinctrl_of), so a position this package lacks
    /// never instantiates a Pin that does not exist.
    static void setup_pins(const UsartConfig& c) {
        release_pins();
        write_route(c.route);
        route_ = c.route;
        if (c.route == UsartRoute::none) return;
        const char p = portmux_layout == PortmuxLayout::dx ? usart_port_letter(n)
                                                            : usart_route_port(n, c.route);
        volatile PORT_t& port = port_by_letter(p);
        const UsartPin t = usart_pin(n, c.route, UsartSignal::txd);
        const UsartPin r = usart_pin(n, c.route, UsartSignal::rxd);
        const UsartPin x = usart_pin(n, c.route, UsartSignal::xck);
        const UsartPin d = usart_pin(n, c.route, UsartSignal::xdir);
        if (c.tx && t.bonded) {
            if (c.open_drain) {
                // Errata 2.16.1 / 2.15.1: an OUTPUT TXD drives high
                // whatever ODME says. The work around is to leave the
                // direction at input and let the pull-up hold the line;
                // the transmitter still pulls it low through the pad.
                port.DIRCLR = static_cast<uint8_t>(1u << t.pin);
                pinctrl_of(p, t.pin) |= PORT_PULLUPEN_bm;
                driven_ = static_cast<uint8_t>(driven_ | (1u << t.pin));
            } else {
                port.OUTSET = static_cast<uint8_t>(1u << t.pin);   // idle high first
                port.DIRSET = static_cast<uint8_t>(1u << t.pin);
                driven_ = static_cast<uint8_t>(driven_ | (1u << t.pin));
            }
        }
        // In loop-back the receiver listens to TXD and RXD is free for
        // another peripheral: do not claim it.
        if (c.rx && r.bonded && !c.loop_back) {
            port.DIRCLR = static_cast<uint8_t>(1u << r.pin);
        }
        if (x.bonded && (c.mode == UsartMode::sync || c.mode == UsartMode::mspi)) {
            if (c.sync_client) {
                port.DIRCLR = static_cast<uint8_t>(1u << x.pin);
            } else {
                port.DIRSET = static_cast<uint8_t>(1u << x.pin);
                driven_ = static_cast<uint8_t>(driven_ | (1u << x.pin));
            }
        }
        if (c.rs485 && d.bonded) {
            port.OUTCLR = static_cast<uint8_t>(1u << d.pin);       // idle low
            port.DIRSET = static_cast<uint8_t>(1u << d.pin);
            driven_ = static_cast<uint8_t>(driven_ | (1u << d.pin));
        }
    }

    /// Everything this driver drove goes back to being an input with
    /// its pull-up cleared - on the port of the route it drove them on.
    static void release_pins() {
        if (driven_ == 0) return;
        const char p = portmux_layout == PortmuxLayout::dx ? usart_port_letter(n)
                                                            : usart_route_port(n, route_);
        volatile PORT_t& port = port_by_letter(p);
        port.DIRCLR = driven_;
        for (uint8_t i = 0; i < 8; ++i) {
            if (driven_ & (1u << i)) {
                pinctrl_of(p, i) &= static_cast<uint8_t>(~PORT_PULLUPEN_bm);
            }
        }
        driven_ = 0;
    }

    static inline UsartRoute route_ = UsartRoute::none;
    static inline UsartBits bits_ = UsartBits::eight;
    static inline UsartMode mode_ = UsartMode::async;
    static inline UsartRxMode rx_mode_ = UsartRxMode::normal;
    static inline uint8_t driven_ = 0;    ///< pins this driver set as outputs
};

// ---- tasks --------------------------------------------------------------------

/*
 * Uart<n, route, rx_size, tx_size>
 *
 * The interrupt-driven full-duplex byte transport every console sits
 * on: 8N1 by default, SPSC rings on both sides, ByteSink + ByteSource.
 *
 *  - all state is `static inline` (one per instantiation, .bss, no ctor
 *    running before main): hardware is touched only by the explicit
 *    init(), called after the clock is up;
 *  - byte transport only - text formatting lives in print.hpp;
 *  - RX hardware error flags (frame / parity / buffer overflow) are
 *    counted; corrupted bytes (FERR/PERR) are dropped;
 *  - every byte the receive ring will not deliver - dropped on a full
 *    ring, discarded for FERR or PERR, lost to a buffer overflow - is
 *    reported to the receive ring (util/ring.hpp's SkipRing), whose
 *    consumer's next look skips everything queued; rx_skips() counts the
 *    skips, never cleared: LineReader compares it at every run and tears
 *    the line a loss cut.
 *
 * The empty default constructor is intentionally available: an instance
 * carries no state and acts as a zero-cost tag so call sites can read
 * naturally, e.g.
 *
 *   using Serial = brio::Uart<2, brio::Route::alt1>;
 *   constexpr Serial serial;                 // tag object (no state)
 *
 *   ISR(USART2_RXC_vect) { Serial::rxc(); }
 *   ISR(USART2_DRE_vect) { Serial::dre(); }
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   constexpr SysClock clock;
 *   int main() {
 *       SysClock::init();
 *       Serial::init(clock, 460800);
 *       sei();
 *       brio::print(serial, "hello", brio::crlf);
 *   }
 *
 * TX policy: write_byte() has try semantics (false when the TX ring is
 * full, nothing counted - the caller decides whether to retry, drop or
 * block; print.hpp blocks), and write_bulk() is the same for a run (a
 * buffer and a length, the unit a transport moves): as
 * many as fit, the first byte pushed and DREIE set before the rest is
 * copied, the rest published in parts of at most copy_part bytes with
 * DREIE set behind each. tx_idle() is the wire's: nothing queued and the
 * last stop bit out (TXCIF, which this task owns). RX overflow (ring
 * full, byte lost) is counted, as are the hardware error flags.
 */
// Ring defaults sized for console-class traffic AND for lock-free rings:
// both <= 256 keeps Ring's index_t at 8 bits, which on AVR (atomic_width
// 1) means no interrupt masking at all on either side; a 512-byte ring
// would silently switch to the critical-section path (~10 cycles and
// added interrupt latency per byte). RX 64 absorbs ~1.4 ms of full-rate
// 460800 traffic - plenty against dispatches that last microseconds.
// Streaming apps may still ask for more.
template <int usart_num, Route route = Route::def,
          uint32_t rx_size = 64, uint32_t tx_size = 256>
class Uart {
    static_assert(usart_num >= 0 && usart_num <= 5, "usart_num must be 0..5");
    using U = Usart<static_cast<uint8_t>(usart_num)>;
    static_assert(usart_route_exists(static_cast<uint8_t>(usart_num), route),
                  "this part has not got this USART route, or this package does not bond "
                      "it (usart_route_exists)");

    // One ring pair per instantiation (static inline -> .bss, no ctor).
    // The receive ring is told when rxc() lost a byte (SkipRing): lost()
    // is a load, an increment and a store on the rare paths, nothing on
    // push().
    static inline SkipRing<uint8_t, rx_size, AvrPlatform> m_rx{};
    static inline Ring<uint8_t, tx_size, AvrPlatform> m_tx{};

    // Error counters, written in ISRs, read from the main loop. uint8_t
    // reads/writes are atomic on AVR; they wrap at 255. Written as
    // `x = x + 1` because compound ops on volatile are deprecated in C++20.
    static inline volatile uint8_t m_rx_overruns = 0;   // RX ring full, byte lost
    static inline volatile uint8_t m_frame_errors = 0;  // FERR: byte dropped
    static inline volatile uint8_t m_parity_errors = 0; // PERR: byte dropped
    static inline volatile uint8_t m_hw_overruns = 0;   // BUFOVF: bytes lost in HW
    static inline uint32_t m_baud = 0;                   // for prepare() and commit()
    // TXCIF speaks for this transport: set by dre() when it hands TXDATA
    // a run's last byte and clears the flag behind it, false from init()
    // until then - the flag's reset value is 0, so before the first run
    // it would call an idle transmitter busy (tx_idle()).
    static inline volatile bool m_txc_owned = false;
    // The transmit edge: set by dre() when it hands TXDATA the ring's last
    // byte and disarms, cleared by tx_drained()'s read.
    static inline volatile bool m_tx_drained = false;

public:
    /// Instances are empty tags for concept-based call sites (print(serial,...)).
    constexpr Uart() = default;

    /// The resource underneath, for the register-level verbs a console
    /// occasionally wants (route teardown, DBGRUN, the status flags).
    using Resource = U;

    // ---- lifecycle -------------------------------------------------------

    /**
     * Configure pins, PORTMUX, baud rate and enable the USART: 8N1 on
     * `route`, both directions on, the rings and the error counters
     * emptied, then TXD held idle for 10 ms (a busy-wait) before the
     * first frame can start.
     *
     * Call after the main clock is set up and before sei(); `clock` is
     * the app's brio::Clock tag (avrxt/clock.hpp): the baud divisor is
     * derived from Clock::hz, never from F_CPU. With a constant baud the
     * divisor folds to a constant. The rate is not checked: one the
     * register cannot express makes usart_baud_reg() 0, and that 0 is
     * written into BAUD - can_baud() is the check. The RXC interrupt is
     * enabled here; the DRE interrupt is enabled on demand by
     * write_byte() and write_bulk().
     */
    template <typename Clock>
    static void init(Clock clock, uint32_t baud) {
        static_assert(clock_follows<Clock, Uart>(),
                      "this Uart is initialized with a DynamicClock that does not "
                      "list it among its Users: it would keep the old baud after "
                      "a clock change");
        m_baud = baud;
        U::template init<UsartConfig{.route = route}>();
        // init() STARTS the transport: whatever a previous life of this
        // instance left in the rings and the counters is not this one's
        // traffic. (Measured: an instance re-init'ed after the resource
        // had been driven directly reads a stale byte as its first one.)
        // The resource's init() has just written CTRLA whole, RXCIE and
        // DREIE clear - the CPUINT has no per-vector enable, so these bits
        // are the vectors' only mask - and rxc() and dre(), the rings'
        // other parties, stay out until RXCIE below and the first
        // write_byte(). That is what Ring::clear() asks of its caller, and
        // clear() is the verb: popping the TX ring here would make this
        // context a second consumer of a ring whose consumer is dre().
        m_rx.clear();
        m_tx.clear();
        m_txc_owned = false;
        m_tx_drained = false;
        clear_errors();
        U::baud_reg(usart_baud_reg(clock_hz(clock), baud));
        U::enable_rxc_interrupt(true);

        // Hold TX idle-high so the first start bit is clean. Pre-kernel
        // init: the one place a millisecond busy-wait is legitimate.
        delay_us(clock, 10'000);
    }

    /// The frames the transmitter still holds when dre() runs the ring
    /// dry: the byte it just handed TXDATA and up to two before it, in
    /// the buffer and the shift register (27.3.2.3). util/stream.hpp's
    /// tx_tail_us() turns it into the time between the transmit edge
    /// (tx_drained()) and tx_idle().
    static constexpr uint8_t tx_tail_frames = 3;

    /// A DynamicClock's user (util/clock.hpp's ClockUser). serves() is
    /// true for every rate: the baud is a run-time value, so whether the
    /// new rate makes it is prepare()'s question.
    static constexpr bool serves(uint32_t) { return true; }

    /// Whether the clock may switch to `hz` now: `cannot` when BAUD cannot
    /// express this port's rate at `hz`, `busy` while a byte is in the
    /// ring or the transmitter (tx_idle() false: writing BAUD corrupts
    /// anything in flight, 27.5.10), else `ready`; a port not running
    /// (released, or never started) is always ready. Never waits, writes
    /// nothing; main context.
    static ClockReady prepare(uint32_t hz) {
        if (m_baud == 0) {
            return ClockReady::ready;
        }
        if (!can_baud(hz, m_baud)) {
            return ClockReady::cannot;
        }
        return tx_idle() ? ClockReady::ready : ClockReady::busy;
    }

    /// The clock has reached `hz`: load the BAUD that keeps this port's
    /// rate. Never waits; a port not running is left as it is. A rate
    /// prepare() would have answered `cannot` for writes the register's
    /// zero (the arithmetic's refusal), as init() does. Main context.
    static void commit(uint32_t hz) {
        // A released port (or one never started) has no rate to keep.
        if (m_baud == 0) {
            return;
        }
        U::baud_reg(usart_baud_reg(hz, m_baud));
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): no prepare() - what the transmitter held goes out at the
    /// wrong rate, the far end's to discard - then the divisor for `hz`.
    /// False, and the port left as it was, when no divisor makes its baud
    /// at `hz` (prepare()'s `cannot`): the clock's follow_failure() then
    /// answers failed rather than leave a stale divisor unsaid. Main context.
    static bool fail_over(uint32_t hz) {
        const bool follows = prepare(hz) != ClockReady::cannot;
        if (follows) {
            commit(hz);
        }
        return follows;
    }

    /**
     * Change the rate under the running port: BAUD rewritten for `baud`
     * at the peripheral clock `hz`. Never waits (util/stream.hpp's
     * BaudChange): `closed` when the port is not running (released, or
     * never started: init() sets the rate then), `unreachable` when the
     * generator cannot express the rate, `busy` while a byte is in the
     * ring or the transmitter (tx_idle() false: a BAUD written under a
     * frame corrupts it, 27.5.10), and nothing is written in any of the
     * three; `done` once BAUD is written. The drain is the caller's: the
     * transmit edge (tx_drained()) says the ring ran dry, and
     * tx_tail_frames frames are then still to go, tx_tail_us() long at
     * the old baud. Main context only, and the caller owns the agreement
     * with whatever is on the other end: a receiver still at the old rate
     * reads noise.
     */
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (m_baud == 0) {
            return BaudChange::closed;
        }
        if (!can_baud(hz, baud)) {
            return BaudChange::unreachable;
        }
        if (!tx_idle()) {
            return BaudChange::busy;
        }
        U::baud_reg(usart_baud_reg(hz, baud));
        m_baud = baud;
        return BaudChange::done;
    }

    /// Stop the transport and hand the instance back: the RXC interrupt
    /// off, the resource's own teardown (interrupts, PORTMUX to NONE, the
    /// pins returned to inputs). What the transmit ring still held is
    /// discarded - the transmitter is off and would never send it - and
    /// TXCIF is no longer this transport's, so tx_idle() answers true and
    /// nothing waits on the released port: commit() does nothing and
    /// set_baud() answers closed until init(). The receive ring is left
    /// as it is, its bytes readable until init() empties it. The ISR
    /// bodies bound to the vectors stay bound and simply see nothing.
    /// Main context.
    static void release() {
        U::enable_rxc_interrupt(false);
        U::release();
        // CTRLA is zero from here: dre(), the transmit ring's consumer,
        // cannot run, which is what Ring::clear() asks of its caller.
        m_tx.clear();
        m_txc_owned = false;
        m_baud = 0;
    }

    /// The minimum usable rate for a baud: BAUD must be >= 64 (16 * baud
    /// per the normal-speed formula). Below it prepare() answers
    /// `cannot`.
    static constexpr uint32_t min_hz_for(uint32_t baud) { return usart_min_clock_hz(baud); }

    /// True if the USART can produce `baud` at `hz` (BAUD >= 64).
    static constexpr bool can_baud(uint32_t hz, uint32_t baud) {
        return usart_baud_reg(hz, baud) != 0;
    }

    /// What the fractional generator really produces at `hz`.
    static uint32_t actual_baud(uint32_t hz) {
        return usart_actual_baud(hz, U::baud_reg());
    }

    // ---- ISR bodies ------------------------------------------------------

    /**
     * RX Complete interrupt body - call from ISR(USARTn_RXC_vect).
     *
     * Called from the program's ISR for the vector and nowhere else.
     *
     * One entry takes every frame the buffer holds. The receive buffer is
     * two frames deep with the shift register behind it (27.3.2.4) and
     * RXCIF is a level - set while unread data remain (27.5.5) - so an
     * entry that finds a second frame waiting takes it instead of
     * returning to be entered again: the vector's entry and exit, about
     * forty cycles, are paid once for both. Each frame is read in the
     * order 27.3.2.4.1 fixes: RXDATAH, whose FERR, PERR and BUFOVF are
     * THIS frame's, then RXDATAL, which shifts the buffer; RXDATAH read
     * again holds the next frame's status and RXCIF (27.5.2), which ends
     * the loop. The loop ends: one turn is under the shortest frame the
     * generator makes (CLK_PER / 8 a bit in double speed, seven bits for
     * 5N1: 56 cycles), so it drains faster than frames arrive.
     *
     * Nothing is cleared beside the frame: the error flags travel with
     * their frame and go with its read, and this transport arms neither
     * the start-of-frame nor the auto-baud flags that share the vector.
     * A frame with FERR or PERR is counted and dropped; BUFOVF marks the
     * frame that arrived while the buffer was full - the frames lost are
     * before it, and it is delivered. Every loss is reported to the ring -
     * a frame the full ring refuses or the flags drop, a buffer overflow -
     * by its lost() (util/ring.hpp's SkipRing), on the rare paths alone;
     * the consumer's next look skips everything queued, so where in the
     * entry a loss fell does not matter.
     *
     * Returns true when the RX ring went empty -> non-empty in this entry:
     * the edge the kernel glue posts RxActivity on. Every such transition
     * reports true and the consumer only empties the ring by draining it,
     * so no wakeup is ever lost. This silicon has no idle flag and no
     * receiver time-out (usart.md's inventory): the edge is the burst's
     * first byte, and a line's end is the console's terminator. A program
     * that reads no input binds the vector to rxc() and discards the
     * answer; one that does posts on it to the active object that
     * assembles lines (util/line_reader.hpp's LineReader).
     */
    // always_inline: single call site (the ISR binding) - see ticker.hpp
    // pit() for the register-set rationale. The registers are read here
    // and not through the resource's receive_as(): its UsartFrame, once
    // the image has a second receive_as() call site for the instance, is
    // built by an out-of-line frame_of() into a stack frame - a call in
    // the vector and the whole call-clobbered set saved (counted in the
    // release listings: 16 pushes, a frame and a call, where the flags
    // tested in the status byte take none).
    [[gnu::always_inline]] static bool rxc() {
        auto& u = U::regs();
        uint8_t status = u.RXDATAH;
        // An entry with nothing to read is one the vector's two other
        // sources made (RXSIE, ABEIE), which the resource arms and this
        // transport does not: nothing to take.
        if ((status & USART_RXCIF_bm) == 0) {
            return false;
        }
        const bool was_empty = m_rx.empty();
        bool pushed = false;
        do {
            // One test of the three flags on the clean path; the rare
            // path counts each and drops a frame with FERR or PERR. The
            // push is spelled on both paths, so the clean one carries no
            // flag of its own. The rare path reports a buffer overflow
            // BEFORE it reads the frame: the report then needs no register
            // the frame holds.
            if ((status & (USART_BUFOVF_bm | USART_FERR_bm | USART_PERR_bm)) == 0) {
                const uint8_t data = u.RXDATAL;   // shifts the buffer
                if (m_rx.push(data)) {
                    pushed = true;
                } else {
                    m_rx_overruns = m_rx_overruns + 1;
                    m_rx.lost();
                }
            } else {
                if ((status & USART_BUFOVF_bm) != 0) {
                    m_hw_overruns = m_hw_overruns + 1;
                    m_rx.lost();
                }
                const uint8_t data = u.RXDATAL;   // shifts the buffer
                if ((status & USART_FERR_bm) != 0) {
                    m_frame_errors = m_frame_errors + 1;
                }
                if ((status & USART_PERR_bm) != 0) {
                    m_parity_errors = m_parity_errors + 1;
                }
                if ((status & (USART_FERR_bm | USART_PERR_bm)) == 0) {
                    if (m_rx.push(data)) {
                        pushed = true;
                    } else {
                        m_rx_overruns = m_rx_overruns + 1;
                        m_rx.lost();
                    }
                } else {
                    m_rx.lost();
                }
            }
            status = u.RXDATAH;
        } while ((status & USART_RXCIF_bm) != 0);
        return was_empty && pushed;
    }

    /**
     * Data Register Empty interrupt body - call from
     * ISR(USARTn_DRE_vect).
     *
     * Called from the program's ISR for the vector and nowhere else.
     *
     * Feeds the next byte from the TX ring; disables itself when the ring
     * drains (write_byte() and write_bulk() re-enable it). The run's last
     * byte also clears TXCIF, written after the byte is in TXDATA: the flag rises
     * only "when the entire frame in the transmit shift register has been
     * shifted out" with nothing behind it (27.3.2.3), a write to TXDATA
     * does not clear it, and one left set by an earlier idle moment
     * would make tx_idle() answer while this run is still on the wire.
     * Clearing it before the write would race the previous frame's end
     * (its TXCIF rising between the clear and the write); after it the
     * frame just written is at least 56 CLK_PER from its stop bit.
     */
    // always_inline: single call site (the ISR binding) - see ticker.hpp
    // pit() for the register-set rationale. flatten: the calls inside are
    // inlined as well, so the vector holds none whatever the ring's own
    // inlining - a ring verb belongs to the ring's TYPE, shared with every
    // other call site in the image (tx_idle()'s empty(), a ring of the
    // same shape elsewhere), and one call left in a vector saves the whole
    // call-clobbered set (counted in the release listings: 16 pushes and a
    // call to empty() where gcc kept it out of line, 6 and none flattened).
    [[gnu::always_inline, gnu::flatten]] static void dre() {
        if (const auto c = m_tx.pop()) {
            U::template transmit_as<UsartBits::eight>(*c);
            if (m_tx.empty()) {
                U::regs().CTRLA &= static_cast<uint8_t>(~USART_DREIE_bm);
                U::regs().STATUS = USART_TXCIF_bm;   // a plain store: the W1C bits beside it read 0
                m_txc_owned = true;
                m_tx_drained = true;                  // the transmit edge, tx_drained()'s
            }
        } else {
            U::regs().CTRLA &= static_cast<uint8_t>(~USART_DREIE_bm);
        }
    }

    // ---- byte transport (satisfies ByteSink / ByteSource) ----------------

    /// The largest part write_bulk() copies before publishing it.
    static constexpr size_t copy_part = 32u;

    /// Try to queue one byte for transmission; false when the TX ring is full.
    static bool write_byte(uint8_t b) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        if (!m_tx.push(b)) {
            return false;
        }
        U::regs().CTRLA |= USART_DREIE_bm;
        return true;
    }

    /// Fetch one received byte; false when nothing is pending.
    static bool read_byte(uint8_t &b) {
        const auto v = m_rx.pop();
        if (!v) {
            return false;
        }
        b = *v;
        return true;
    }

    /// Queue a RUN (util/stream.hpp's BulkSink): as much of `src` as the
    /// ring has room for, copied into the ring's own free run and handed
    /// over with one index store per contiguous part. Never blocks;
    /// returns how many were queued. A run that finds no room is
    /// write_byte()'s refusal and sets nothing: the push that filled the
    /// ring set DREIE, and DRE is a level. The counts are size_t, a
    /// span's own width - sixteen bits here, where a 32-bit count would
    /// cost four registers a step - and widened only for the contract's
    /// return.
    ///
    /// The first byte goes before the copy: it is pushed and DREIE set
    /// exactly as write_byte() does, so an idle transmitter starts on it
    /// while the rest is copied. The rest goes in parts of at most
    /// `copy_part` bytes, each published as soon as it is copied and
    /// DREIE set behind it - dre() clears DREIE when it pops the ring's
    /// last byte, so a part published after the ring ran dry needs it
    /// again (a CTRLA read-modify-write, idempotent). One copy of a long
    /// run would hold everything behind the first byte until its end:
    /// 255 bytes are 1800 cycles of copy, 22 frames of a silent wire at
    /// the 3 Mbaud top rate and seven at 1 Mbaud, where the transmitter
    /// holds three frames (TXDATA, its buffer and the shift register,
    /// 27.3.2.3). A part of 32 is copied in about 260 cycles, under the
    /// wire time of the part before it at every rate the generator
    /// makes; the first part leaves at most three frames of gap at the
    /// top rate, once a run.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        // write_byte()'s two steps, spelled here: a full ring is its
        // refusal, nothing to set.
        if (src.empty() || !m_tx.push(src[0])) {
            return 0;
        }
        U::regs().CTRLA |= USART_DREIE_bm;
        size_t queued = 1;
        while (queued < src.size()) {
            const auto room = m_tx.write_span();
            if (room.empty()) {
                break;
            }
            const size_t want = src.size() - queued;
            size_t take = want < room.size() ? want : room.size();
            if (take > copy_part) {
                take = copy_part;
            }
            // THE COPY: avr-libc's memcpy from two bytes up, a store for
            // one. memcpy is the byte loop at its floor - LD Z+, ST X+, a
            // 16-bit count and BRCC, 7 cycles a byte (DS40002198B, the
            // AVRxt column) - for a fixed 17: the argument moves, CALL,
            // the two MOVWs and the RJMP into the loop, the count's last
            // test and RET. A loop in C here is at best the same seven
            // cycles, and inside this function, short of pointer
            // registers at -Os, gcc makes it eleven instructions and
            // thirteen cycles a byte (Z reloaded from a pair for each
            // access, no post-increment): memcpy wins from two bytes.
            // `take` is at least one here - the room is not empty and the
            // run is not done.
            const uint8_t* const from = src.data() + queued;
            if (take >= 2u) {
                memcpy(room.data(), from, take);
            } else {
                room[0] = *from;
            }
            m_tx.publish(static_cast<typename decltype(m_tx)::index_t>(take));
            U::regs().CTRLA |= USART_DREIE_bm;   // behind a ring dre() may have emptied
            queued += take;
        }
        return static_cast<uint32_t>(queued);
    }

    /// The received bytes in place: the contiguous run ready to be read,
    /// never wrapping - the receive ring's consumer half under the ring's
    /// own names. With consume() it is util/stream.hpp's SpanSource,
    /// which LineReader drains a run at a time.
    static std::span<const uint8_t> read_span() { return m_rx.read_span(); }

    /// Release the first `count` bytes of read_span(), oldest first, clamped
    /// to what is queued.
    static void consume(uint32_t count) {
        constexpr uint32_t most = decltype(m_rx)::capacity();
        m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(count < most ? count : most));
    }

    // ---- introspection ---------------------------------------------------

    static auto rx_pending() { return m_rx.count(); }
    /// The wire is idle: nothing queued, and the last byte's stop bit
    /// is off the pad - TXCIF, which dre() cleared behind the run's last
    /// byte (27.3.2.3), so it answers for this run and never for an
    /// earlier one. Before the first run since init() nothing has been
    /// sent and the flag (reset 0) is not consulted. TXCIF is this
    /// transport's: a caller that clears it through the resource makes
    /// tx_idle() false until the next run ends.
    static bool tx_idle() {
        if (!m_tx.empty()) {
            return false;
        }
        if (!m_txc_owned) {
            return true;
        }
        return U::txc_flag();
    }

    /// The bytes write_bulk() would take now: the transmit ring's free
    /// count (util/stream.hpp's RoomSink), growing a byte at a time as
    /// dre() hands TXDATA the ring's bytes. Main context, the ring's
    /// producer; one load of the consumer's index (a byte, so no mask
    /// with the default sizes), never waits.
    static uint32_t tx_room() { return m_tx.room(); }

    /// The transmit ring's capacity: tx_room() when nothing is queued, the
    /// most a writer can ever find free (util/line_writer.hpp keeps its
    /// stages within it).
    static constexpr uint32_t tx_capacity() { return decltype(m_tx)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when
    /// dre() has run the ring dry since the last true - the entry that hands
    /// TXDATA the ring's last byte and clears DREIE, that byte and up to two
    /// before it still in the transmitter (27.3.2.3) - the read clearing it.
    /// The glue reads it right after dre(), in the USARTn_DRE_vect handler.
    /// From main context the read is safe too, while that context is the ring's
    /// one producer: only a write it makes can arm the next edge. A load, a
    /// test and, on true, a store.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = m_tx_drained;
        if (drained) {
            m_tx_drained = false;
        }
        return drained;
    }

    static uint8_t rx_overruns() { return m_rx_overruns; }
    static uint8_t frame_errors() { return m_frame_errors; }
    static uint8_t parity_errors() { return m_parity_errors; }
    static uint8_t hw_overruns() { return m_hw_overruns; }

    /// The skips the receive ring has made since the program started,
    /// never cleared (modulo 2^8): util/stream.hpp's SkippingSource, the
    /// epoch LineReader compares at every run. One moves at the consumer's
    /// look after a byte dropped on a full ring, discarded for FERR or
    /// PERR, or lost to a buffer overflow - the look that discards what
    /// the ring held (SkipRing) -, never when the loss is made.
    static uint32_t rx_skips() { return m_rx.skips(); }

    static void clear_errors() {
        m_rx_overruns = 0;
        m_frame_errors = 0;
        m_parity_errors = 0;
        m_hw_overruns = 0;
    }
};

static_assert(ByteTransport<Uart<0>> && BulkSink<Uart<0>> && EdgeSink<Uart<0>> &&
                  SkippingSource<Uart<0>>,
              "Uart must satisfy the transport concepts");

/// The polled half-duplex and synchronous tasks share this much: a
/// configured resource, a bounded send/receive pair, and a commit that
/// recomputes BAUD from the rate the task was configured with.
template <uint8_t n, UsartRoute route, UsartMode task_mode>
struct UsartTaskBase {
    UsartTaskBase() = delete;
    using Resource = Usart<n>;

    /// Does this package bond everything this task's route needs?
    static constexpr bool available =
        usart_route_exists(n, route) &&
        (task_mode == UsartMode::async || task_mode == UsartMode::ircom ||
         (route != UsartRoute::none && usart_pin(n, route, UsartSignal::xck).bonded));

    /// Wait (bounded by `spins`) for room in TXDATA, then load the frame
    /// and clear TXCIF, those two under the interrupt mask for a few
    /// cycles. False, nothing written, when the spin budget ran out. Main
    /// context.
    static bool send(uint16_t v, uint32_t spins = 500'000u) {
        while (!Resource::dre_flag()) {
            if (spins-- == 0) {
                return false;
            }
        }
        {
            // The frame into TXDATA, then TXCIF cleared (write one), with
            // nothing between them. Once the frame is in, the frame before
            // can no longer raise TXCIF (27.3.2.3: it rises only with no new
            // data behind the shifter), so the clear takes whatever that
            // frame left and nothing else; and this frame's own TXCIF needs
            // a whole frame time to rise, which an interrupt between the two
            // stores could outlast and the clear would then erase - hence
            // the mask over the pair. Cleared first instead, the frame
            // before could complete between the clear and the store and
            // leave a TXCIF that says the line is idle under this frame.
            AvrPlatform::CriticalSection pair;
            Resource::transmit(v);
            Resource::clear_txc();
        }
        tx_open_ = true;   // a frame on its way out until TXCIF says it left
        return true;
    }
    static std::optional<UsartFrame> poll() { return Resource::poll(); }
    static std::optional<UsartFrame> wait(uint32_t spins = 500'000u) { return Resource::wait(spins); }
    static bool wait_line_idle(uint32_t spins = 500'000u) {
        const bool idle = Resource::wait_line_idle(spins);
        if (idle) {
            tx_open_ = false;
        }
        return idle;
    }
    /// Hand the instance back. The task forgets its rate, so a later
    /// commit() writes nothing into an instance that may have another
    /// owner by then.
    static void release() {
        baud_ = 0;
        tx_open_ = false;
        Resource::release();
    }

    /// ClockUser (util/clock.hpp): keep the rate the task was asked for.
    /// serves() is true for every rate (the rate is a run-time value);
    /// prepare() answers `cannot` when BAUD cannot express the rate at
    /// `hz` (init()'s refusal, usart_baud_reg() at the instance's samples
    /// per bit), `busy` while a frame sent through send() has not
    /// left - TXDATA full (DREIF clear), or the shift register still going
    /// (TXCIF, which every send() clears behind its frame, still clear) -
    /// because writing BAUD corrupts what is in flight (27.5.10), and
    /// `ready` for a task not running (released, or never started: no rate
    /// kept) or one that has sent nothing since wait_line_idle() saw the
    /// line go idle. commit() loads the register for the rate reached and
    /// writes nothing at a rate prepare() would refuse; fail_over(), the
    /// forced commit, then answers false. None waits; main context.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t hz) {
        if (baud_ == 0) return ClockReady::ready;
        if (usart_baud_reg(hz, baud_, Resource::samples()) == 0) return ClockReady::cannot;
        if (!tx_open_) return ClockReady::ready;
        return Resource::dre_flag() && Resource::txc_flag() ? ClockReady::ready : ClockReady::busy;
    }
    static void commit(uint32_t hz) {
        if (baud_ == 0) return;
        (void)Resource::set_baud(hz, baud_);
    }
    static bool fail_over(uint32_t hz) {
        if (baud_ != 0 && usart_baud_reg(hz, baud_, Resource::samples()) == 0) return false;
        commit(hz);
        return true;
    }
    static uint32_t requested_baud() { return baud_; }
    static uint32_t actual_baud(uint32_t hz) { return Resource::actual_baud(hz); }

protected:
    /// The synchronous host tasks' solver (SyncHost, MspiHost): the BAUD
    /// that makes `xck_hz` at `clk_per_hz`, 0 above the host's XCK
    /// ceiling of CLK_PER/2 (S = 2, 27.3.3.1) or outside BAUD[15:6]'s
    /// range - the two refusals of their init().
    static constexpr uint16_t host_xck_reg(uint32_t clk_per_hz, uint32_t xck_hz) {
        return xck_hz > Resource::max_host_xck_hz(clk_per_hz) ? 0 : usart_baud_reg(clk_per_hz, xck_hz, 2);
    }

    static inline uint32_t baud_ = 0;
    static inline bool tx_open_ = false;   // send() took a frame wait_line_idle() has not seen leave
};

/**
 * OneWire<n, route>: half duplex on a single TXD/RXD line (27.3.3.2.6).
 * LBME connects the transmitter to the receiver internally and frees
 * the RXD pin; ODME keeps the transmitter from ever driving the line
 * high, and the pin's pull-up holds it idle. Errata 2.16.1 / 2.15.1 is
 * why init() leaves TXD's DIRECTION at input.
 *
 * Because the transmitter's own frames come back through the receiver,
 * every send is echoed: echo() reads that copy back, and a mismatch is
 * a collision with another device on the line (27.3.3.2.6). The
 * turnaround is explicit: talk() before transmitting, listen() after
 * the line goes idle.
 *
 * TURNAROUND GUARD. RXCIF is raised at the MIDDLE of the stop bit, half
 * a bit BEFORE the sender's own TXCIF. A device that answers the instant
 * it has the frame therefore starts its start bit while the other end is
 * still transmitting - and any half-duplex scheme that stops listening
 * while it talks loses the beginning of that answer (bench: two bits
 * swallowed at 2400 baud, the receiver then locking onto a later low).
 * A responder must wait a few bit times before taking the line.
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct OneWire : UsartTaskBase<n, route, UsartMode::async> {
    using Base = UsartTaskBase<n, route, UsartMode::async>;
    using Resource = Usart<n>;

    /// A one-wire line needs a real TXD pin.
    static constexpr bool available =
        usart_route_exists(n, route) && route != UsartRoute::none &&
        usart_pin(n, route, UsartSignal::txd).bonded;

    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, UsartFormat fmt = {}) {
        static_assert(clock_follows<Clock, OneWire>(),
                      "OneWire on a DynamicClock that does not list it: its baud would go stale");
        if constexpr (!available) {
            (void)clock; (void)baud; (void)fmt;
            return false;
        } else {
            const uint16_t r = usart_baud_reg(clock_hz(clock), baud);
            if (r == 0) return false;
            Base::baud_ = baud;
            return Resource::init({.route = route, .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop, .baud = r,
                                   .loop_back = true, .open_drain = true});
        }
    }

    /// The line's own pin, for an app that wants to look at it.
    static constexpr UsartPin line() { return usart_pin(n, route, UsartSignal::txd); }

    /// Turnaround: claim the line (the transmitter can pull it low).
    static void talk() { Resource::enable_tx(true); }
    /// Turnaround: let go (the pull-up holds the line, other devices
    /// may drive it). Waits for the last frame to leave first.
    static bool listen(uint32_t spins = 500'000u) {
        const bool idle = Base::wait_line_idle(spins);
        Resource::enable_tx(false);
        return idle;
    }

    /// The copy of a transmitted frame the receiver saw: equal means
    /// nobody else was pulling the line.
    static bool echo_matches(uint8_t sent, uint32_t spins = 500'000u) {
        const auto f = Resource::wait(spins);
        return f && f->clean() && static_cast<uint8_t>(f->data) == sent;
    }
};

/**
 * Rs485<n, route>: the transport plus the automatic drive enable
 * (27.3.3.2.6). XDIR goes high one baud clock BEFORE the start bit -
 * the guard time an external line driver needs - and stays high through
 * the stop bit(s); the hardware does all of it, so the task's only job
 * is to claim the XDIR pin and refuse the routes that have none.
 * `one_wire` adds LBME, the "RS-485 with loop-back" wiring of figure
 * 27-12 (TXD to the driver, receiver fed from TXD, RXD free).
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct Rs485 : UsartTaskBase<n, route, UsartMode::async> {
    using Base = UsartTaskBase<n, route, UsartMode::async>;
    using Resource = Usart<n>;

    static constexpr bool available =
        usart_route_exists(n, route) && route != UsartRoute::none &&
        usart_pin(n, route, UsartSignal::xdir).bonded;

    /// XDIR leads the frame by one baud clock (27.3.3.2.6, figure 27-11).
    static constexpr uint8_t guard_bits = 1;

    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, UsartFormat fmt = {}, bool one_wire = false) {
        static_assert(clock_follows<Clock, Rs485>(),
                      "Rs485 on a DynamicClock that does not list it: its baud would go stale");
        if constexpr (!available) {
            (void)clock; (void)baud; (void)fmt; (void)one_wire;
            return false;
        } else {
            const uint16_t r = usart_baud_reg(clock_hz(clock), baud);
            if (r == 0) return false;
            Base::baud_ = baud;
            return Resource::init({.route = route, .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop, .baud = r,
                                   .loop_back = one_wire, .open_drain = one_wire,
                                   .rs485 = true});
        }
    }

    static constexpr UsartPin drive_enable() { return usart_pin(n, route, UsartSignal::xdir); }
};

/**
 * SyncHost<n, route>: synchronous USART with XCK driven out (27.3.3.1).
 * The rate is XCK itself (S = 2, so at most CLK_PER/2) and only
 * BAUD[15:6] counts. The sampling edge is the pin's business: with
 * INVEN clear the rising edge starts a bit and RXD is sampled on the
 * falling one, with INVEN set the two swap (figure 27-4) - invert_xck()
 * is that switch.
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct SyncHost : UsartTaskBase<n, route, UsartMode::sync> {
    using Base = UsartTaskBase<n, route, UsartMode::sync>;
    using Resource = Usart<n>;
    static constexpr bool available = Base::available;

    template <typename Clock>
    static bool init(Clock clock, uint32_t xck_hz, UsartFormat fmt = {}) {
        static_assert(clock_follows<Clock, SyncHost>(),
                      "SyncHost on a DynamicClock that does not list it: its XCK would go stale");
        if constexpr (!available) {
            (void)clock; (void)xck_hz; (void)fmt;
            return false;
        } else {
            const uint32_t hz = clock_hz(clock);
            if (xck_hz > Resource::max_host_xck_hz(hz)) return false;
            const uint16_t r = usart_baud_reg(hz, xck_hz, 2);
            if (r == 0) return false;
            Base::baud_ = xck_hz;
            return Resource::init({.route = route, .mode = UsartMode::sync,
                                   .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop, .baud = r});
        }
    }
    /// ClockUser (util/clock.hpp), the base's answers with this task's
    /// refusal: prepare() answers `cannot` when XCK is above CLK_PER/2 at
    /// `hz` or BAUD[15:6] cannot express it there (init()'s two refusals),
    /// else the base's `busy` or `ready`; commit() loads BAUD for the rate
    /// reached and writes nothing at a rate prepare() would refuse, where
    /// fail_over() answers false. None waits; main context.
    static ClockReady prepare(uint32_t hz) {
        if (Base::baud_ != 0 && Base::host_xck_reg(hz, Base::baud_) == 0) return ClockReady::cannot;
        return Base::prepare(hz);
    }
    static void commit(uint32_t hz) {
        if (Base::baud_ == 0) return;
        const uint16_t r = Base::host_xck_reg(hz, Base::baud_);
        if (r != 0) Resource::baud_reg(r);
    }
    static bool fail_over(uint32_t hz) {
        if (Base::baud_ != 0 && Base::host_xck_reg(hz, Base::baud_) == 0) return false;
        commit(hz);
        return true;
    }

    static constexpr UsartPin clock_pin() { return usart_pin(n, route, UsartSignal::xck); }
    /// INVEN on XCK: which edge transmits and which samples.
    static void invert_xck(bool on) {
        if constexpr (available) {
            constexpr UsartPin x = usart_pin(n, route, UsartSignal::xck);
            volatile uint8_t& c = pinctrl_of(x.port, x.pin);
            if (on) c |= PORT_INVEN_bm; else c &= static_cast<uint8_t>(~PORT_INVEN_bm);
        } else {
            (void)on;
        }
    }
};

/**
 * SyncClient<n, route>: synchronous USART taking XCK in (27.3.3.1.2).
 * BAUD has no effect - the host sets the pace - but the incoming clock
 * must be sampled twice per edge, so it has to stay strictly below
 * CLK_PER/4. Not a ClockUser: nothing here follows CLK_PER.
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct SyncClient : UsartTaskBase<n, route, UsartMode::sync> {
    using Base = UsartTaskBase<n, route, UsartMode::sync>;
    using Resource = Usart<n>;
    static constexpr bool available = Base::available;

    static bool init(UsartFormat fmt = {}) {
        if constexpr (!available) {
            (void)fmt;
            return false;
        } else {
            return Resource::init({.route = route, .mode = UsartMode::sync,
                                   .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop, .baud = 64,
                                   .sync_client = true});
        }
    }
    /// The fastest XCK this CLK_PER can recover (strictly below).
    static constexpr uint32_t max_xck_hz(uint32_t clk_per_hz) {
        return Resource::max_client_xck_hz(clk_per_hz);
    }
    static constexpr UsartPin clock_pin() { return usart_pin(n, route, UsartSignal::xck); }
};

/**
 * MspiHost<n, route>: the USART as an SPI host (27.3.3.1.3). Eight data
 * bits, no start/stop/parity, MSb first unless `lsb_first`; the
 * receiver's error flags read as zero in this mode. There is no client
 * select - the app drives one with a Pin - and no write-collision
 * protection or double speed. SCK = XCK, MOSI = TXD, MISO = RXD.
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct MspiHost : UsartTaskBase<n, route, UsartMode::mspi> {
    using Base = UsartTaskBase<n, route, UsartMode::mspi>;
    using Resource = Usart<n>;
    static constexpr bool available = Base::available;

    struct Options {
        bool lsb_first = false;      ///< UDORD
        bool sample_trailing = false;///< UCPHA: sample on the trailing edge
        bool invert_sck = false;     ///< the pin's INVEN: the other clock polarity
    };

    template <typename Clock>
    static bool init(Clock clock, uint32_t sck_hz, Options o = {}) {
        static_assert(clock_follows<Clock, MspiHost>(),
                      "MspiHost on a DynamicClock that does not list it: its SCK would go stale");
        if constexpr (!available) {
            (void)clock; (void)sck_hz; (void)o;
            return false;
        } else {
            const uint32_t hz = clock_hz(clock);
            if (sck_hz > Resource::max_host_xck_hz(hz)) return false;
            const uint16_t r = usart_baud_reg(hz, sck_hz, 2);
            if (r == 0) return false;
            Base::baud_ = sck_hz;
            if (!Resource::init({.route = route, .mode = UsartMode::mspi, .baud = r,
                                 .lsb_first = o.lsb_first,
                                 .sample_trailing = o.sample_trailing})) {
                return false;
            }
            constexpr UsartPin x = usart_pin(n, route, UsartSignal::xck);
            volatile uint8_t& c = pinctrl_of(x.port, x.pin);
            if (o.invert_sck) c |= PORT_INVEN_bm;
            else c &= static_cast<uint8_t>(~PORT_INVEN_bm);
            return true;
        }
    }
    /// ClockUser (util/clock.hpp), as SyncHost's: prepare() answers
    /// `cannot` when SCK is above CLK_PER/2 at `hz` or BAUD[15:6] cannot
    /// express it there (init()'s two refusals), else the base's `busy`
    /// or `ready`; commit() writes nothing at such a rate, and fail_over()
    /// answers false there. None waits; main context.
    static ClockReady prepare(uint32_t hz) {
        if (Base::baud_ != 0 && Base::host_xck_reg(hz, Base::baud_) == 0) return ClockReady::cannot;
        return Base::prepare(hz);
    }
    static void commit(uint32_t hz) {
        if (Base::baud_ == 0) return;
        const uint16_t r = Base::host_xck_reg(hz, Base::baud_);
        if (r != 0) Resource::baud_reg(r);
    }
    static bool fail_over(uint32_t hz) {
        if (Base::baud_ != 0 && Base::host_xck_reg(hz, Base::baud_) == 0) return false;
        commit(hz);
        return true;
    }

    /// One byte out, one byte in - the SPI exchange.
    static std::optional<uint8_t> transfer(uint8_t v, uint32_t spins = 500'000u) {
        if (!Resource::send(v, spins)) return {};
        const auto f = Resource::wait(spins);
        if (!f) return {};
        return static_cast<uint8_t>(f->data);
    }

    /// Hand the position back. `invert_sck` is the ONE thing this task
    /// puts in a PORT register rather than in the peripheral, so it is
    /// also the one thing the resource's own release cannot undo: a pin
    /// given back to PORT with its INVEN still set inverts whatever
    /// takes the position next (bench: an SPI host on the same pin
    /// clocked the opposite polarity and its client stopped decoding).
    static void release() {
        if constexpr (available) {
            constexpr UsartPin x = usart_pin(n, route, UsartSignal::xck);
            if constexpr (x.bonded) {
                pinctrl_of(x.port, x.pin) &= static_cast<uint8_t>(~PORT_INVEN_bm);
            }
        }
        Base::release();
    }
};

/**
 * IrdaLink<n, route>: IRCOM (27.3.3.2.7), IrDA 1.4 up to 115.2 kbps.
 * The TXD/RXD levels are the inverse of the infrared pulses. TXPL picks
 * the transmit pulse shape (0 = 3/16 of a bit, 1..0xFE = that many
 * CLK_PER, 0xFF = coding off, which turns IRCOM into a pass-through);
 * RXPL is the receiver's minimum pulse width in samples. Double speed
 * is not available in this mode. receive_on() takes the receiver's
 * input from an event channel instead of the RXD pin.
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct IrdaLink : UsartTaskBase<n, route, UsartMode::ircom> {
    using Base = UsartTaskBase<n, route, UsartMode::ircom>;
    using Resource = Usart<n>;
    static constexpr bool available = usart_route_exists(n, route);

    /// 27.3.3.2.7: IrDA compatibility stops here.
    static constexpr uint32_t max_baud = 115'200;

    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, uint8_t tx_pulse = 0, uint8_t rx_pulse = 0,
                     UsartFormat fmt = {}) {
        static_assert(clock_follows<Clock, IrdaLink>(),
                      "IrdaLink on a DynamicClock that does not list it: its baud would go stale");
        if constexpr (!available) {
            (void)clock; (void)baud; (void)tx_pulse; (void)rx_pulse; (void)fmt;
            return false;
        } else {
            if (baud > max_baud) return false;
            const uint16_t r = usart_baud_reg(clock_hz(clock), baud);
            if (r == 0) return false;
            Base::baud_ = baud;
            return Resource::init({.route = route, .mode = UsartMode::ircom,
                                   .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop, .baud = r,
                                   .tx_pulse = tx_pulse, .rx_pulse = rx_pulse});
        }
    }

    /// Feed the IRCOM receiver from an event channel (EVCTRL.IREI);
    /// this disconnects the RXD pin.
    template <uint8_t ch>
    static void receive_on(EventChannel<ch> c) { Resource::irda_on(c); }
};

/**
 * AutoBaud<n, route>: the receiver measures the sender's rate from a
 * break field followed by a 0x55 sync field and writes BAUD itself
 * (27.3.3.2.5). GENAUTO accepts a break of any length once
 * wait_for_break() is called; LINAUTO wants a real LIN break (12+ low
 * peripheral clock cycles) and insists the sync character be 0x55.
 *
 * Errata 2.16.3 shapes the whole task: a sync field the hardware cannot
 * use sets ISFIF, and from that moment the receiver is dead - clearing
 * the flag is not enough, RXEN must be written 0 then 1. So every
 * receive here goes through recover(), and sync_error() is meant to be
 * polled (or ABEIE bound to the RXC vector).
 */
template <uint8_t n, UsartRoute route = UsartRoute::def>
struct AutoBaud : UsartTaskBase<n, route, UsartMode::async> {
    using Base = UsartTaskBase<n, route, UsartMode::async>;
    using Resource = Usart<n>;
    static constexpr bool available = usart_route_exists(n, route);

    enum class Kind : uint8_t { generic, lin };

    /// `fallback_baud` is what BAUD holds until a sync field replaces
    /// it - the rate the transmitter keeps using, since auto-baud only
    /// concerns the receiver.
    template <typename Clock>
    static bool init(Clock clock, uint32_t fallback_baud, Kind k = Kind::generic,
                     UsartAbWindow window = UsartAbWindow::wdw0, UsartFormat fmt = {}) {
        static_assert(clock_follows<Clock, AutoBaud>(),
                      "AutoBaud on a DynamicClock that does not list it: its fallback baud "
                      "would go stale");
        if constexpr (!available) {
            (void)clock; (void)fallback_baud; (void)k; (void)window; (void)fmt;
            return false;
        } else {
            const uint16_t r = usart_baud_reg(clock_hz(clock), fallback_baud);
            if (r == 0) return false;
            Base::baud_ = fallback_baud;
            return Resource::init({.route = route, .bits = fmt.bits, .parity = fmt.parity,
                                   .two_stop = fmt.two_stop,
                                   .rx_mode = k == Kind::lin ? UsartRxMode::linauto
                                                             : UsartRxMode::genauto,
                                   .baud = r, .ab_window = window});
        }
    }

    /// GENAUTO only: the next frame is treated as a break whatever its
    /// length. The bit disarms itself after that frame, and it is
    /// write-only - nothing can read back whether an arming stands.
    static void arm_break() { Resource::wait_for_break(); }
    /// A valid break plus sync character was seen; cleared by the next
    /// data frame or by hand.
    static bool break_detected() { return Resource::break_flag(); }
    static void clear_break() { Resource::clear_break(); }

    /// The sync field did not give a usable rate (or, in LINAUTO, was
    /// not 0x55). The receiver is dead until recover().
    static bool sync_error() { return Resource::isf_flag(); }
    /// Errata 2.16.3's work around: clear ISFIF and toggle RXEN.
    static void recover() { Resource::recover_from_isf(); }

    /// What the sync field measured, as a BAUD register value and as a
    /// rate at this peripheral clock.
    static uint16_t measured_baud_reg() { return Resource::baud_reg(); }
    static uint32_t measured_baud(uint32_t clk_per_hz) {
        return usart_actual_baud(clk_per_hz, Resource::baud_reg());
    }

    /// A frame, with the receiver revived first if a sync field failed.
    static std::optional<UsartFrame> poll() {
        if (Resource::isf_flag()) {
            recover();
            return {};
        }
        return Resource::poll();
    }
    /// The commit of an auto-baud receiver only restores the fallback:
    /// a rate measured from the wire is not the driver's to recompute.
    static void commit(uint32_t hz) {
        if (Base::baud_ == 0) return;
        (void)Resource::set_baud(hz, Base::baud_);
    }
};

static_assert(ClockUser<OneWire<0>>);
static_assert(ClockUser<Rs485<0>>);
static_assert(ClockUser<SyncHost<0>>);
static_assert(ClockUser<MspiHost<0>>);
static_assert(ClockUser<IrdaLink<0>>);
static_assert(ClockUser<AutoBaud<0>>);

} // namespace brio
