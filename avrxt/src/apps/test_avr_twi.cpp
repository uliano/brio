// test_avr_twi - the TWI (I2C) test SUITE for the AVR DA/DB/EA target.
//
// SINGLE BOARD (a..j, w, G, `z`): the route table and its refusals, the three
// bus speeds MEASURED on SCL against the chapter's own baud equations,
// the COMBINED loop (a host and a client on one instance and one pin
// pair, the host addressing its own client) and the DUAL loop (the
// client moved to the route's second pin pair, the desk's bus node
// closing the circuit), the whole address-match space proven by who
// ACKs, the chapter's host cases M1..M3 and client cases S1..S3, both
// Smart modes, Quick Command counted in SCL edges, the bus state
// machine driven by a bit-banged injector on a third tap of the same
// bus, the two ISR bodies, and a clock commit under traffic with the
// I2cBus/BusMaster stack riding the engine - including the speed the
// slowed clock cannot make, refused inside start() and answered
// i2c_rejected through the arbiter, where the clock has a rate both slow
// enough for that and fast enough for the console (the AVR EA's 10 MHz;
// none on the AVR DA and DB, where the leg is skipped). Letter w runs a write into
// a foreign tenure through Host::start() - refused there - and a line taken
// behind the address (i2c_arb_lost from the vector), asks unstick() about a
// clock the injector holds low, lands a START and a STOP inside the host's own
// acknowledge clock (i2c_bus_error from the vector, once), and times
// unstick()'s pulses on a client alone after a clock round. Letter G bit-bangs a general call from the injector, the one
// controller here that may send one, to the client with SADDR[0] set and
// clear.
//
// THE RATE ON THE WIRE: every letter that sets an SCL rate judges the
// mean SCL period inside the bytes of its run (TCB0's period meter on
// PA3, CLK_PER ticks) against the rate ASKED - never above it by more
// than 2 %, and within a quarter below it, or within 2 % of the rate the
// chapter's tLOW floor allows on this 50/50 clock where that is lower
// (29.3.2.2.1, equation 29-5): b at the three speeds with the
// specification's edges charged and with this bus's declared, j at 24,
// 12 and 24 MHz again, r the three speeds against the peer's client, s
// the commit against it. The 100 kHz of letters c to i and of the
// command channel k to q is b's.
//
// Reference test of avrxt/twi.hpp (docs/avrxt/twi.md): keep it passing.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console on
// USART2 ALT1 (PF4/PF5) at 460800 - USART2 is never reconfigured here.
// The kernel's tick (avrxt/ticker.hpp: the RTC PIT at 1024 Hz, on OSC32K,
// so a CLK_PER commit leaves it alone) runs from boot: every time-out
// below is a time on it (util/test_wait.hpp's wait_ticks), and letter t's
// timed arbiter counts it. The letters that time a span with a TCB either
// mask interrupts for it (v's legs) or carry a bound that a tick handler
// of a few microseconds cannot reach (h, l).
//
// Wires: ONE open-drain I2C bus with external pull-ups to +5 V (1.5k on the
// AVR128DB48's node), two taps of THIS board on it - the AVR128DB48 and the
// AVR128DB64 boards build it, each with the same two pairs on its node:
//     SDA node   PA2 + PC2        SCL node   PA3 + PC3
// PA2/PA3 is TWI0's DEFAULT (and ALT1) pin pair - the host, and the
// client of the combined loop. PC2/PC3 is that route's DUAL pair - the
// client of the dual loop (PORTC is the MVIO domain: VDDIO2 must be
// powered, and at the same 5 V as VDD). While Dual mode is OFF that same
// pair is plain GPIO on the same node, and test h bit-bangs it as an
// INJECTOR (drive low = pull the open-drain line down, release = input):
// the only way one board can put a foreign START, a foreign STOP or a
// protocol violation on its own bus. TWI1's dual pair PB2/PB3 would be a
// third tap; this desk does not fit it, and test h says so out loud
// instead of assuming either way. TWI1 stays DISABLED throughout.
//
// TWO BOARDS (k..t, `y`): a second board runs `twi_peer` and taps the
// same node with its own I2C pair (the desk partner, a SAM C21, with its
// SERCOM3 on PA22/PA23; an AVR peer with its PA2/PA3). The DUT drives
// it IN BAND over the bus itself - a write tenure to
// `twilink::command_addr` carries one command frame, a read tenure
// collects the answer
// (src/apps/twi_link.hpp) - and then measures what a SECOND,
// independent chip does to the wire: clock stretching, an injected
// address or data NACK, multi-host arbitration with both boards
// combined (against an AVR peer: letter n says why it skips a SAM C21),
// the collision case S4 with two clients on one address, a
// really stuck SDA against `Twi<0>::unstick()`, the general call and
// a 10-bit prefix refused inside start() with two clients listening
// for the first, the three bus speeds, a clock commit, a
// tenure parked behind the peer's held SDA answered by the timed I2cBus
// (letter t, the one letter that runs the kernel's clock under an arbiter),
// and against a SAM C21 peer the race of two hosts behind one STOP that
// this host loses and wins by the address (letter x, this host's
// i2c_arb_lost).
// The peer's command-mode client answers ONE address exactly, with no
// General Call, no mask, no PMEN and no PIEN, so the single-board half
// above cannot see it at all - which is why `z` runs unchanged with the
// peer attached to the node.
//
// THE AVR EA (DS40002443A ch. 27): TWI0 alone, the same node and taps
// (PB2/PB3 are plain GPIO there). Its SCL duty is its own: letter b
// judges the speeds on the driver's model of it (twi_low_ticks), letter u
// measures that model against the silicon - the low and high phases and
// the period at MBAUD 0..95 in Sm, with FMEN and with FMPEN - and letter v
// the time-out against CLKCTRL.MCLKTIMEBASE, the SDA hold codes (a CCL
// window from SCL's fall to SDA's change), PORT.OUT = 1 under the TWI and
// a thousand FLUSH strobes. Letters u and v are the EA's alone; every
// rate and bound derives from SysClock::hz, 20 MHz on that board.
//
// Commands: ? for the menu, z = the single-board half, y = the two-board
// half.

// Its groups (the line below; docs/avrxt/README.md, "The group axis")
// are the images a board type of the split tier builds it as, held to
// the ATmega4809's 48 KB: the single-board set in one, the two-board set
// in the second, and letters w and G, single-board too, in a third with
// the two-board x and t (the first left under 5 % of the tier with w, the
// second with x, then with t). The 128 KB DA and DB build one image.
//
// build: boards = db48,db64,da48,ea48
// build: groups = abcdefghiuv,klmnopqrs,jwGxt
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include <bit>

#include <avr/io.h>
#if defined(TWI_FMEN_bm)   // letter v's SDA-hold window (the AVR EA)
#include "avrxt/ccl.hpp"
#endif
#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/rtc.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "kernel/active_object.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "twi_link.hpp"
#include "twi_link_client.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using P = AvrPlatform;

using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;

/// The clock in MHz - every tick count below derives from it - and
/// whether it is the DA/DB boards' 24 MHz (the AVR EA board runs 20).
constexpr unsigned mhz = SysClock::hz / 1'000'000u;
constexpr bool at24 = SysClock::hz == 24'000'000u;
static_assert(at24 || SysClock::hz == 20'000'000u, "the strings below name 24 or 20 MHz");

using T = Twi<0>;
#if defined(TWI1)   // the AVR EA carries TWI0 alone
using T1 = Twi<1>;
#endif

using Sda = Pin<'A', 2>;
using Scl = Pin<'A', 3>;
using DualSda = Pin<'C', 2>;
using DualScl = Pin<'C', 3>;
// The bit-bang INJECTOR: the route's DUAL pin pair, PC2/PC3, which is
// plain GPIO whenever Dual mode is off - and which the dual loop of
// test c proves is electrically the same node as PA2/PA3.
using InjSda = DualSda;
using InjScl = DualScl;
// PORTB's pair is TWI1's dual pair and would be a third tap; this desk
// does not fit it (test h says so out loud rather than assuming).
using InjB2 = Pin<'B', 2>;

using Host = I2cHost<0, TwiRoute::def>;
using Client = I2cClient<0, TwiRoute::def>;
using DualClient = I2cClient<0, TwiRoute::def, true>;

// The SCL instruments: PORTA pin events live on channels 0-1 (evsys.hpp).
// One channel feeds two TCBs - a capture meter and an edge counter.
using ChScl = EventChannel<0>;
using Meter = Tcb<0>;
using SclFreq = FrequencyMeter<Meter>;
using SclLow = PulseWidthMeter<Meter>;
using Stopwatch = Tcb<1>;
using SclCount = PulseCounter<Stopwatch>;
// The two-board half needs a stopwatch longer than a TCB's 2.7 ms: a
// millisecond of clock stretch per byte runs a transaction well past
// that. TCB2 + TCB3 as one 32-bit counter at CLK_PER (178 s at 24 MHz),
// on two channels of their own.
using WatchLo = Tcb<2>;
using WatchHi = Tcb<3>;
using Watch = CascadedCounter<WatchLo, WatchHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<3>;

// The arbiter that rides the engine (util/i2c_bus.hpp). The two-board
// letters put a second host on the wire (n, x) with Host named plainly and
// this untimed arbiter: a program would name OnSharedWire<Host> and a
// timeout there (util/i2c_bus.hpp); a letter bounds its own waits instead,
// and an unanswered request is its verdict, not a hang.
using Bus = I2cBus<Host, P>;
static_assert(ActiveObject<Bus>,
              "the I2cBus/BusMaster stratum must still fit over this engine");

/// Letter t's TIMED arbiter: 35 ms per tenure on the kernel's clock (the
/// RTC PIT at 1024 Hz, started by that letter alone) - above a whole
/// stretched tenure of the letter (8 bytes at 1 ms) and below the peer's
/// 60 ms hold of SDA, so the reply lands while the wire is still held.
constexpr uint32_t timed_ms = 35;
using TimedBus = I2cBus<Host, P, 3, BusPassThrough, ticks_from_ms<P>(timed_ms)>;

using DynClock = DynamicClock<SysClock, Serial, Host, Client, SclFreq>;

using DynClockRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, DynClock>>;   // its one switch: a clock round
/// Letter w's unstick leg: a dynamic clock that lists the client and not
/// the host, so the clock figure unstick() times its pulses from can come
/// from the client's commit() alone (the leg's instruments, the watch and
/// the edge counter, read raw CLK_PER ticks and edges: no rate to follow).
using ClientClock = DynamicClock<SysClock, Serial, Client>;
using ClientClockRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, ClientClock>>;

// The addresses this suite uses. 0x42 is the client under test; 0x77 is
// held by nobody on this bus and is the address every NACK case sends to.
constexpr uint8_t client_addr = 0x42;
constexpr uint8_t absent_addr = 0x77;

// ---- verdicts ----------------------------------------------------------------

/// z runs the single-board letters, y the two-board ones.
/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("klmnopqrstx", 'y');
TwoKeyTestBench<Serial, second_key> bench;

void verdict(const char* name, bool ok) { bench.verdict(name, ok); }
void verdict(const char* a, const char* b, bool ok) { bench.verdict(a, b, ok); }

/// Every queued console byte off the wire, bounded on the kernel tick
/// (the TCBs belong to the letters): false on a wedged console.
bool console_drain() {
    return brio::wait_ticks<P>([] { return Serial::tx_idle(); }, brio::ticks_from_ms<P>(200));
}

/// A switch of the dynamic clock from a letter: the console - one of the
/// clock's users, kept busy by the letter's own prints - drained first,
/// then the switch once, its answer judged (docs/design/clock.md: a user
/// with a byte in flight makes the round wait) and, when it is not done,
/// printed - after the switch, so the line cannot be what made it busy.
/// The drain and the round's bound are on the kernel tick: this suite's
/// TCBs belong to its letters.
bool switched(uint32_t hz) {
    (void)console_drain();
    const brio::RateChange r = DynClockRounds::set(hz);   // the clock's one switch: a round
    if (r != brio::RateChange::done) {
        print(serial, "  the clock round to ", hz, " answered ", static_cast<uint8_t>(r),
              " (0 done, 1 busy, 2 refused, 3 failed)", crlf);
    }
    return r == brio::RateChange::done;
}

/// The rate letter j's refusal leg runs at: the fastest of the dynamic
/// clock's rates at which the console's 460800 baud still has a BAUD (at
/// least 64, so CLK_PER of 7.37 MHz or more) and Fm+ has no MBAUD with the
/// host's default rise and fall budgets (twi_baud_for()). 0 where no rate
/// is both: on the AVR DA and DB the console needs 12 MHz of the crystal's
/// 24, and there equation 29-3 still leaves Fm+ an MBAUD of 1; on the AVR
/// EA, 10 MHz is under its Fm+ floor of 12 MHz.
constexpr uint32_t refusal_hz = [] -> uint32_t {
    for (uint8_t i = 0; i < DynClock::rate_count; ++i) {
        const uint32_t r = DynClock::rate_hz(i);
        if (Serial::can_baud(r, 460'800u) && !twi_baud_for(r, I2cSpeed::fast_plus_1m)) {
            return r;
        }
    }
    return 0u;
}();
// ---- the client half, serviced by polling (and by the vector in test i) ------

volatile uint16_t cl_addr_hits = 0;
volatile uint16_t cl_stops = 0;
volatile uint16_t cl_data_events = 0;
volatile uint16_t cl_ints = 0;
volatile uint8_t cl_rx[16];
volatile uint8_t cl_rx_n = 0;
volatile uint8_t cl_sent = 0;
volatile uint8_t cl_last_addr = 0;
volatile bool cl_dir_read = false;
volatile bool cl_saw_nack = false;
uint8_t cl_nack_after = 0xFF;      ///< NACK the n-th data byte received (1-based)
uint8_t cl_tx_seed = 0xA0;         ///< the client answers seed, seed+1, ...
bool cl_read_address = false;      ///< read SDATA at the address match (test d)
bool cl_fixed_tx = false;          ///< answer cl_tx_seed every time (test o)

void cl_reset() {
    cl_addr_hits = 0;
    cl_stops = 0;
    cl_data_events = 0;
    cl_ints = 0;
    cl_rx_n = 0;
    cl_sent = 0;
    cl_saw_nack = false;
    cl_last_addr = 0xFF;
}

/// One pass of the client protocol (29.3.2.3): S1 receive, S2 transmit,
/// S3 stop. Written against the TASK's verbs, so both the combined and
/// the dual client run the same code.
template <typename C>
void service_client() {
    const auto s = C::isr();
    if (s.address_or_stop()) {
        cl_ints = cl_ints + 1;
        if (s.is_address()) {
            cl_addr_hits = cl_addr_hits + 1;
            cl_dir_read = s.host_reading();
            cl_sent = 0;
            if (cl_read_address) cl_last_addr = C::last_address();
            C::respond(TwiAck::ack);
        } else {
            cl_stops = cl_stops + 1;
            C::complete();
        }
        return;
    }
    if (!s.data()) return;
    cl_ints = cl_ints + 1;
    cl_data_events = cl_data_events + 1;
    if (s.host_reading()) {
        if (cl_sent != 0 && s.nack()) {
            cl_saw_nack = true;
            C::complete();
            return;
        }
        C::transmit(cl_fixed_tx ? cl_tx_seed : static_cast<uint8_t>(cl_tx_seed + cl_sent));
        cl_sent = cl_sent + 1;
        return;
    }
    const bool nack = cl_nack_after != 0xFF &&
                      static_cast<uint8_t>(cl_rx_n + 1) >= cl_nack_after;
    const uint8_t v = C::receive(nack ? TwiAck::nack : TwiAck::ack);
    if (cl_rx_n < 16) cl_rx[cl_rx_n] = v;
    cl_rx_n = cl_rx_n + 1;
}

/// MSTATUS as it stood on the pass that completed the last request -
/// the only place RXACK and the bus state of a failure can be READ, since
/// the engine's isr() clears what it acts on - and how many host flags
/// the engine served in it: the address packet's, then one a data byte,
/// so an address NACK ends on the first and a NACK of data byte n on
/// event n + 1.
uint8_t last_mstatus = 0;
uint8_t last_events = 0;

/// The host flags a pass of the engine acts on.
constexpr uint8_t host_flags = TWI_RIF_bm | TWI_WIF_bm | TWI_ARBLOST_bm | TWI_BUSERR_bm;

/// Pump both halves until the HOST raises a flag; returns MSTATUS (0 on
/// a time-out). The budget, 100 ms, is a thousand times a 9-bit frame at
/// 100 kHz (90 us) and outlasts the 200 us bus time-out letter h waits
/// through.
/// The client served for a fixed span after the host's last action, so
/// that what the bus carries then (a STOP, a byte to a loser's client)
/// reaches it: `Ms` milliseconds of the kernel tick, at least Ms - 1
/// whole ones (the tick's granularity) - each far longer than the few
/// SCL periods it waits for.
template <typename C, uint8_t Ms>
void serve_client_for() {
    (void)brio::wait_ticks<P>(
        [] {
            service_client<C>();
            return false;           // a span, not a condition: it always runs out
        },
        brio::ticks_from_ms<P>(Ms));
}

template <typename C>
uint8_t pump_to_host_flag() {
    uint8_t s = 0;
    const bool flagged = brio::wait_ticks<P>(
        [&] {
            service_client<C>();
            s = T::host_status();
            return (s & host_flags) != 0u;
        },
        brio::ticks_from_ms<P>(100));
    return flagged ? s : 0u;
}

/// One whole Request through the engine, pumped by hand (the vectors
/// stay silent in the polled tests). Returns the engine's status, or
/// 0xFE when nothing completed within 500 ms - hundreds of times the
/// longest tenure a letter runs through it (twelve bytes at 100 kHz,
/// about 1.2 ms; the stretched tenures of letters l and t have loops of
/// their own).
template <typename C>
uint8_t run_request(const Host::Request& r) {
    cl_reset();
    last_events = 0;
    if (Host::start(r)) return Host::status();
    const bool done = brio::wait_ticks<P>(
        [] {
            service_client<C>();
            const uint8_t s = T::host_status();
            if ((s & host_flags) == 0u) return false;
            last_mstatus = s;
            ++last_events;
            return Host::isr();
        },
        brio::ticks_from_ms<P>(500));
    if (!done) return 0xFE;
    // Let the client see the STOP that just went out.
    serve_client_for<C, 2>();
    return Host::status();
}

// ---- the injector: PC2/PC3 as plain GPIO on the same open-drain bus ---------

/// Open drain by hand: an OUTPUT with OUT = 0 pulls the line down, an
/// INPUT lets the pull-up take it back. The OUT bits are never set, so
/// these two pins are left exactly as errata 2.15.1 wants any future
/// TWI1 owner to find them.
void inj_park() {
    InjSda::input();
    InjSda::clear();
    InjScl::input();
    InjScl::clear();
}
void inj_sda(bool low) { if (low) InjSda::output(); else InjSda::input(); }
void inj_scl(bool low) { if (low) InjScl::output(); else InjScl::input(); }

constexpr uint16_t inj_us = 5;

/// A foreign START, then both lines released WITHOUT a STOP (SDA rises
/// while SCL is low, which is a data bit, not a Stop condition): the bus
/// is left electrically idle but the state machine has seen a START.
void inject_start_and_leave() {
    inj_sda(true);
    delay_us(clock, inj_us);
    inj_scl(true);
    delay_us(clock, inj_us);
    inj_sda(false);
    delay_us(clock, inj_us);
    inj_scl(false);
    delay_us(clock, inj_us);
}

/// n more clock pulses on SCL, SDA left to the pull-up (all ones).
void inject_clocks(uint8_t n) {
    for (uint8_t i = 0; i < n; ++i) {
        inj_scl(true);
        delay_us(clock, inj_us);
        inj_scl(false);
        delay_us(clock, inj_us);
    }
}

/// A foreign START and a whole nine-bit frame of ones, then silence: the
/// bus is left Busy at a BYTE BOUNDARY, which is what a real host that
/// walked away would leave behind.
void inject_start_and_byte() {
    inject_start_and_leave();      // START plus the first clock
    inject_clocks(8);              // ... and the other eight of the frame
}

/// A proper STOP: SCL low and SDA low, release SCL, then release SDA.
void inject_stop() {
    inj_scl(true);
    delay_us(clock, inj_us);
    inj_sda(true);
    delay_us(clock, inj_us);
    inj_scl(false);
    delay_us(clock, inj_us);
    inj_sda(false);
    delay_us(clock, inj_us);
}

/// The protocol violation of 29.5.6: a START directly followed by a STOP
/// (SDA down and back up with SCL held high throughout).
void inject_start_stop() {
    inj_sda(true);
    delay_us(clock, inj_us);
    inj_sda(false);
    delay_us(clock, inj_us);
}

// ---- instruments -------------------------------------------------------------

volatile uint16_t meter_min = 0xFFFF;
volatile uint16_t meter_max = 0;
volatile uint16_t meter_caps = 0;
volatile uint8_t meter_mode = 0;        // 0 = period, 1 = low width
// The periods themselves, for the rate on the wire (scl_reading below).
constexpr uint8_t meter_log_size = 96;
volatile uint16_t meter_log[meter_log_size];
volatile uint8_t meter_logged = 0;

void meter_reset() {
    cli();
    meter_min = 0xFFFF;
    meter_max = 0;
    meter_caps = 0;
    meter_logged = 0;
    sei();
}

// ---- the rate on the wire ------------------------------------------------------
// One board's host and client share nothing of the divider - the client
// follows whatever SCL it is given - so a self-link here CAN see the
// rate; the letters that set one judge it against the rate ASKED, the
// verdict every family's I2C suites share: SCL never above the rate
// asked by more than 2 %, and within a quarter below it (the pull-ups'
// rise). The reading is the MEAN of the SCL periods inside the bytes of
// a run - every capture of the period meter within an eighth of the
// shortest, which leaves out the gaps between bytes where the host holds
// SCL for the software and a client stretches it - on the meter's CLK_PER
// ticks, the generator's own clock, so a run of them resolves the input
// synchronizer's tick.
//
// This TWI adds a second slowing beside the rise: its clock is a 50/50
// duty cycle (29.3.2.2.1), so the high phase is as long as the low, and
// step 3 of the chapter's BAUD procedure lengthens the low phase to the
// mode's tLOW floor plus the fall charged (equation 29-5). Where that
// floor bounds the rate below a quarter under the rate asked - Fm and
// Fm+ with the specification's edges charged - the lower bound is the
// floor's rate, computed here from equation 29-5 and the floors the
// chapter names (4700, 1300, 500 ns), less 2 %. The AVR EA's clock is not
// 50/50 (DS40002443A 27.3.2.2.1, its duty measured by letter u): there the
// floor's rate is equation 1's period at the smallest BAUD whose low phase
// (twi_low_ticks) covers the floor and the fall.

struct SclReading {
    uint32_t mean_mt = 0;   ///< the mean in-byte period, thousandths of a CLK_PER tick
    uint8_t n = 0;          ///< the periods it is the mean of
};

SclReading scl_reading() {
    SclReading r{};
    const uint8_t logged = meter_logged;
    uint16_t least = 0xFFFF;
    for (uint8_t i = 0; i < logged; ++i) {
        least = meter_log[i] < least ? meter_log[i] : least;
    }
    const uint16_t cut = static_cast<uint16_t>(least + least / 8u);
    uint32_t sum = 0;
    for (uint8_t i = 0; i < logged; ++i) {
        if (meter_log[i] <= cut) {
            sum += meter_log[i];
            ++r.n;
        }
    }
    r.mean_mt = r.n == 0u ? 0u : static_cast<uint32_t>(sum * 1000ul / r.n);
    return r;
}

/// The mode's tLOW floor as 29.3.2.2.1 step 3 names it.
uint32_t chapter_low_floor_ns(I2cSpeed s) {
    return s == I2cSpeed::standard_100k ? 4700u : (s == I2cSpeed::fast_400k ? 1300u : 500u);
}

/// The SCL period equation 29-5 leaves at `hz` with `fall_ns` charged,
/// on a bus whose rise is `rise_ticks`: the low phase the floor and the
/// fall need, rounded up to a tick, the high phase as long, the rise on
/// top.
uint32_t floor_period_ticks(uint32_t hz, I2cSpeed s, uint32_t fall_ns, uint32_t rise_ticks) {
    const uint64_t half = (static_cast<uint64_t>(hz) * (chapter_low_floor_ns(s) + fall_ns) +
                           999'999'999ull) / 1'000'000'000ull;
    if constexpr (twi_ea_scl) {
        // The AVR EA's clock is not 50/50 (letter u measures its duty,
        // twi_low_ticks): the smallest BAUD whose low phase covers the
        // floor and the fall, then equation 1's period at it.
        uint16_t b = twi_baud_min(s);
        while (b < 255u && twi_low_ticks(static_cast<uint8_t>(b), s) < half) ++b;
        return 10u + 2u * b + rise_ticks;
    } else {
        return static_cast<uint32_t>(2u * half) + rise_ticks;
    }
}

/// The reading printed and judged: `fall_ns` is the fall the host was
/// told to charge, `rise_ticks` what this bus adds beyond the register's
/// floor.
void scl_verdict(const char* name, const SclReading& r, uint32_t hz, I2cSpeed s, uint32_t fall_ns,
                 uint32_t rise_ticks) {
    const uint32_t asked = twi_scl_hz(s);
    const uint32_t scl = r.mean_mt == 0u ? 0u
                                          : static_cast<uint32_t>(static_cast<uint64_t>(hz) * 1000u /
                                                                  r.mean_mt);
    const uint32_t pm = static_cast<uint32_t>(static_cast<uint64_t>(scl) * 1000u / asked);
    const uint32_t bound_hz = hz / floor_period_ticks(hz, s, fall_ns, rise_ticks);
    const uint32_t bound_pm = static_cast<uint32_t>(static_cast<uint64_t>(bound_hz) * 980u / asked);
    const uint32_t low_pm = bound_pm < 750u ? bound_pm : 750u;
    print(serial, "    SCL over ", r.n, " in-byte periods: ", scl, " Hz = ", pm,
          " thousandths of the ", asked, " asked (the tLOW floor's rate ", bound_hz,
          " Hz; lower bound ", low_pm, ")", crlf);
    verdict("SCL never above the rate asked by more than 2 % ", name, r.n >= 8u && pm <= 1020u);
    verdict("and within a quarter below it, or within 2 % of the tLOW floor's rate where "
            "that is lower (29.3.2.2.1) ", name, r.n >= 8u && pm >= low_pm);
}

void meter_stop() {
    Meter::enable_capt_interrupt(false);
    Meter::disable();
}

/// Everything back to a known quiet state.
void quiesce() {
    T::release();
#if defined(TWI1)
    T1::release();
#endif
    meter_stop();
    Stopwatch::disable();
    WatchLo::disable();
    WatchHi::disable();
    ChScl::off();
    ChCarry::off();
    ChSnap::off();
    inj_park();
    cl_reset();
    cl_nack_after = 0xFF;
    cl_read_address = false;
    cl_fixed_tx = false;
    cl_tx_seed = 0xA0;
}

/// The host, polled: the engine arms RIEN/WIEN by design, and the polled
/// tests take them straight back down so the vector never fires.
bool host_polled(I2cSpeed s = I2cSpeed::standard_100k, Host::Options o = {}) {
    o.speed = s;
    const bool ok = Host::init(clock, o);
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    return ok;
}

bool client_polled(uint8_t addr = client_addr, Client::Options o = {}) {
    o.address = addr;
    return Client::init(clock, o);
}

/// The wire sanity that must precede every conclusion on this desk: with
/// both TWIs disabled, both taps of both nodes must read HIGH.
bool wire_sane(bool loud) {
    T::release();
#if defined(TWI1)
    T1::release();
#endif
    inj_park();
    delay_us(clock, 1000);
    const bool a2 = Sda::read(), a3 = Scl::read();
    const bool c2 = DualSda::read(), c3 = DualScl::read();
    const bool b2 = (PORTB.IN & PIN2_bm) != 0, b3 = (PORTB.IN & PIN3_bm) != 0;
    if (loud) {
        print(serial, "  bus at rest: SDA node PA2=", a2 ? 1 : 0, " PC2=", c2 ? 1 : 0,
              " | SCL node PA3=", a3 ? 1 : 0, " PC3=", c3 ? 1 : 0,
              " | PORTB PB2=", b2 ? 1 : 0, " PB3=", b3 ? 1 : 0, crlf);
    }
    return a2 && a3 && c2 && c3;
}

/// The connectivity proof the injector rests on: pulling the injector's
/// SDA (SCL) down must pull the host's PA2 (PA3) down with it, because
/// they are one open-drain node.
bool node_tied(bool loud) {
    inj_park();
    delay_us(clock, 200);
    inj_sda(true);
    delay_us(clock, 200);
    const bool sda_down = !Sda::read();
    inj_sda(false);
    inj_scl(true);
    delay_us(clock, 200);
    const bool scl_down = !Scl::read();
    inj_scl(false);
    delay_us(clock, 200);
    const bool back_up = Sda::read() && Scl::read();
    if (loud) {
        print(serial, "  injector pulls the SDA node down = ", sda_down ? 1 : 0,
              ", the SCL node down = ", scl_down ? 1 : 0,
              ", both release = ", back_up ? 1 : 0, crlf);
    }
    return sda_down && scl_down && back_up;
}

/// Is PORTB's pair a third tap of this bus? On this desk it is NOT
/// fitted, and the suite says so instead of assuming either way.
void report_portb_tap() {
    PORTB.OUTCLR = PIN2_bm | PIN3_bm;
    PORTB.DIRSET = PIN2_bm;
    delay_us(clock, 200);
    const bool pulls_sda = !Sda::read();
    const bool pb2_low = !InjB2::read();
    PORTB.DIRCLR = PIN2_bm;
    PORTB.DIRSET = PIN3_bm;
    delay_us(clock, 200);
    const bool pulls_scl = !Scl::read();
    PORTB.DIRCLR = PIN3_bm;
    delay_us(clock, 200);
    print(serial, "  PORTB tap: PB2 driven low reads ", pb2_low ? 0 : 1,
          " at its own pin and pulls the SDA node to ", pulls_sda ? 0 : 1,
          "; PB3 pulls the SCL node to ", pulls_scl ? 0 : 1, " -> PB2/PB3 ",
          (pulls_sda && pulls_scl) ? "ARE" : "are NOT", " tied to this bus", crlf);
}

// ---- a: routes, pins and the refusals ----------------------------------------

#if !defined(TWI1)
/// The route table of the AVR EA: TWI0 alone, and an ALT3 whose main pair
/// is PA0/PA1 - this board's 20 MHz quartz - read in the table and never
/// routed here (DS40002443A 17.3.6).
template <typename R = TwiRoute>
void ea_route_table() {
    if constexpr (requires { R::alt3; }) {
        constexpr R a3 = R::alt3;
        const TwiPin sda = twi_pin(0, a3, TwiSignal::sda);
        const TwiPin scl = twi_pin(0, a3, TwiSignal::scl);
        const TwiPin dsda = twi_dual_pin(0, a3, TwiSignal::sda);
        const TwiPin dscl = twi_dual_pin(0, a3, TwiSignal::scl);
        verdict("this part carries TWI0 alone", twi_count == 1 && !twi_route_exists(1, TwiRoute::def));
        verdict("TWI0 DEFAULT has its dual pair (PC2/PC3)", twi_has_dual(0, TwiRoute::def));
        verdict("TWI0 ALT1's dual pair is PC6/PC7 here",
                twi_dual_pin(0, TwiRoute::alt1, TwiSignal::sda).port == 'C' &&
                twi_dual_pin(0, TwiRoute::alt1, TwiSignal::sda).pin == 6 &&
                twi_has_dual(0, TwiRoute::alt1));
        verdict("TWI0 ALT3 exists: SDA PA0, SCL PA1, its dual pair PC2/PC3 (the table; "
                "PA0/PA1 carry this board's quartz and are never routed)",
                twi_route_exists(0, a3) && sda.port == 'A' && sda.pin == 0 && scl.pin == 1 &&
                    dsda.port == 'C' && dsda.pin == 2 && dscl.pin == 3 && twi_has_dual(0, a3));
    }
}
#endif

void ta_routes() {
    print(serial, "a routes: PORTMUX, the pin claim and its errata hygiene, the dual "
                  "pair, the refusals", crlf);
    quiesce();

    verdict("the pulled-up bus reads high on all six taps", wire_sane(true));

    // ERRATA DB 2.15.1 / DA 2.14.1 as code: a PORT.OUT bit left at '1'
    // on SDA or SCL would hold that line high under an enabled TWI. Both
    // init paths clear it - so set it first and watch it go.
    Sda::set();
    Scl::set();
    const bool out_before = (PORTA.OUT & (PIN2_bm | PIN3_bm)) == (PIN2_bm | PIN3_bm);
    verdict("PORT.OUT deliberately dirtied on PA2/PA3", out_before);
    verdict("TWI0 DEFAULT host init", host_polled());
    verdict("init cleared PORT.OUT on both pins (errata 2.15.1 / 2.14.1)",
            (PORTA.OUT & (PIN2_bm | PIN3_bm)) == 0);
    verdict("init left both pins inputs for the open-drain override",
            !Sda::is_output() && !Scl::is_output());
    verdict("PORTMUX reads DEFAULT", T::routed() == TwiRoute::def);
    verdict("route() remembers it", T::route() == TwiRoute::def);
    verdict("the host half is enabled", T::host_enabled() && !T::client_enabled());
    verdict("the bus was declared idle", T::bus_state() == TwiBusState::idle);

    T::release();
    verdict("release disables both halves", !T::host_enabled() && !T::client_enabled());
    verdict("release leaves the pins inputs with OUT = 0",
            !Sda::is_output() && !Scl::is_output() &&
            (PORTA.OUT & (PIN2_bm | PIN3_bm)) == 0);
    verdict("release returns PORTMUX to DEFAULT (the TWI has no pinless route)",
            T::routed() == TwiRoute::def);

    // ALT1 shares DEFAULT's pin pair; ALT2 moves the bus to PC2/PC3.
    verdict("TWI0 ALT1 init", T::init({.route = TwiRoute::alt1}, SysClock::hz));
    verdict("ALT1 reads back", T::routed() == TwiRoute::alt1);
    verdict("ALT1 is the same PA2/PA3 pair", T::sda(TwiRoute::alt1).port == 'A' &&
                                             T::sda(TwiRoute::alt1).pin == 2);
    DualSda::set();
    DualScl::set();
    verdict("TWI0 ALT2 init (the bus moves to PC2/PC3)",
            T::init({.route = TwiRoute::alt2}, SysClock::hz));
    verdict("ALT2 reads back", T::routed() == TwiRoute::alt2);
    verdict("ALT2 cleared PORT.OUT on PC2/PC3",
            (PORTC.OUT & (PIN2_bm | PIN3_bm)) == 0);
    T::release();

    // The DUAL pair: the client on PC2/PC3 while the host keeps PA2/PA3.
    DualSda::set();
    DualScl::set();
    verdict("TWI0 DEFAULT + dual client init",
            T::init({.route = TwiRoute::def, .client = true, .address = client_addr,
                     .dual = true}, SysClock::hz));
    verdict("dual mode is on", T::dual_mode());
    verdict("the dual claim cleared PORT.OUT on PC2/PC3",
            (PORTC.OUT & (PIN2_bm | PIN3_bm)) == 0);
    T::release();
    verdict("release turned dual mode off", !T::dual_mode());

    // What must be refused at run time (the compile-time twins live in
    // test/family_avrxt/neg/).
    verdict("1 MHz without FMPEN refused (29.3.3.1: Fm+ is a PAD setting)",
            !T::init({.speed = I2cSpeed::fast_plus_1m}, SysClock::hz));
    verdict("1 MHz WITH FMPEN accepted",
            T::init({.fm_plus = true, .speed = I2cSpeed::fast_plus_1m}, SysClock::hz));
    T::release();
    verdict("an instance with neither half enabled refused",
            !T::init({.host = false}, SysClock::hz));
    verdict("an 8-bit client address refused",
            !T::init({.client = true, .address = 0x80}, SysClock::hz));
    verdict("dual mode without a client refused",
            !T::init({.dual = true}, SysClock::hz));
#if defined(TWI1)
    // What the package bonds, from the DA and DB pinout tables, judged on every
    // package the suite builds for: PC6/PC7 and PB2/PB3 from 48 pins up,
    // PB6/PB7 on the 64-pin packages alone. TWI1 ALT1's dual pair is PB6/PB7,
    // so a dual client there is accepted on 64 pins and refused at run time
    // below them.
    constexpr bool pc67 = package_pins >= 48;
    constexpr bool pb23 = package_pins >= 48 && port_exists('B');
    constexpr bool pb67 = package_pins >= 64 && port_exists('B');
    print(serial, "  this package: ", package_pins, " pins; PC6/PC7 ", pc67 ? 1 : 0, ", PB2/PB3 ", pb23 ? 1 : 0,
          ", PB6/PB7 ", pb67 ? 1 : 0, crlf);
    const bool alt1_dual = T1::init({.route = TwiRoute::alt1, .client = true, .address = 0x20,
                                     .dual = true}, SysClock::hz);
    verdict(pb67 ? "TWI1 ALT1 dual client accepted where PB6/PB7 are bonded (64 pins)"
                 : "TWI1 ALT1 dual client refused where PB6/PB7 are not bonded (under 64 pins)",
            alt1_dual == pb67);
    T1::release();
    verdict("TWI1 ALT2 exists where PB2/PB3 are bonded (48 pins and up)",
            twi_route_exists(1, TwiRoute::alt2) == pb23);

    // The route table against the package.
    verdict("TWI0 DEFAULT has its dual pair (PC2/PC3, every package)", twi_has_dual(0, TwiRoute::def));
    verdict("TWI0 ALT1's dual pair is PC6/PC7, present where the package bonds them",
            twi_dual_pin(0, TwiRoute::alt1, TwiSignal::sda).port == 'C' &&
            twi_dual_pin(0, TwiRoute::alt1, TwiSignal::sda).pin == 6 &&
            twi_has_dual(0, TwiRoute::alt1) == pc67);
    verdict("TWI1 DEFAULT's dual pair is PB2/PB3, present where the package bonds them",
            twi_has_dual(1, TwiRoute::def) == pb23);
    verdict("TWI1 ALT1's dual pair (PB6/PB7) present where the package bonds it",
            twi_has_dual(1, TwiRoute::alt1) == pb67);
#else
    ea_route_table();
#endif

    quiesce();
}

// ---- b: the three bus speeds, measured on SCL ---------------------------------

/// Address a device nobody holds, over and over: nine SCL clocks per
/// attempt, no client to stretch anything. The meter's MINIMUM is the
/// undisturbed period.
void nack_traffic(uint8_t n) {
    for (uint8_t i = 0; i < n; ++i) {
        T::address_write(absent_addr);
        // 5 ms against a 9-bit frame of at most 90 us; dropped on purpose:
        // the STOP goes out either way, and the meter judges what came.
        (void)brio::wait_ticks<P>([] { return T::write_flag(); }, brio::ticks_from_ms<P>(5));
        T::host_command(TwiHostCmd::stop);
        delay_us(clock, 60);
    }
}

uint16_t measure(uint8_t mode) {
    meter_mode = mode;
    if (mode == 0) SclFreq::init(clock, ChScl{}, TcbClock::div1);
    else SclLow::init(clock, ChScl{}, TcbClock::div1, true);
    meter_reset();
    nack_traffic(8);
    meter_stop();
    return meter_min;
}

uint16_t last_rise_ns = 0;
uint16_t last_fall_ns = 0;

void measure_speed(I2cSpeed s, const char* name, uint16_t rise = 0, uint16_t fall = 0) {
    if (!host_polled(s, {.rise_ns = rise, .fall_ns = fall})) {
        verdict("host init ", name, false);
        return;
    }
    const uint8_t baud = T::baud();
    const uint16_t floor_ticks = static_cast<uint16_t>(twi_period_ticks(SysClock::hz, baud, 0));
    const uint16_t period = measure(0);
    const SclReading run = scl_reading();
    const uint16_t low = measure(1);
    const uint16_t reg_low = twi_low_ticks(baud, s);        // (BAUD + 5), equation 29-4; the AVR EA's duty
    // The two bus properties this measurement resolves: the rise adds to
    // the period beyond the register's floor, the fall is subtracted
    // from the register's low time (equations 29-2 and 29-4).
    const uint32_t rise_ns = (period > floor_ticks ? period - floor_ticks : 0) * 1000ul / mhz;
    const uint32_t fall_ns = (reg_low > low ? reg_low - low : 0) * 1000ul / mhz;
    const uint32_t low_ns = low * 1000ul / mhz;
    const uint32_t hz = period ? SysClock::hz / period : 0;
    last_rise_ns = static_cast<uint16_t>(rise_ns);
    last_fall_ns = static_cast<uint16_t>(fall_ns);
    print(serial, "  ", name, ": MBAUD=", baud, " period=", period, " ticks (register "
          "floor ", floor_ticks, ") -> ", hz, " Hz; tLOW=", low, " of ", reg_low,
          " ticks = ", low_ns, " ns (floor ", twi_low_min_ns(s), "); measured tR=",
          rise_ns, " ns tOF=", fall_ns, " ns", crlf);
    // The meter reads a capture one CLK_PER tick short of the interval
    // and its edges are synchronized: every reading is the bus's within a
    // tick, so each bound below grants one. The fall the register's low
    // loses is the specification's tOF at most (300 ns, Fm+ 120): 6
    // ticks at 20 MHz, 8 at 24, ceil(300 x MHz / 1000).
    constexpr uint16_t tof_ticks = static_cast<uint16_t>((300u * mhz + 999u) / 1000u);
    verdict("the period never runs under the register's floor ", name,
            period + 1u >= floor_ticks);
    verdict("tLOW is equation 29-4 minus a bounded fall time ", name,
            low <= reg_low + 1u && low + tof_ticks + 1u >= reg_low);
    verdict("tLOW meets the mode's specified minimum ", name,
            low_ns + 1000ul / mhz >= twi_low_min_ns(s));
    verdict("SCL does not exceed the mode's nominal rate ", name,
            period != 0u && SysClock::hz / (period + 1u) <= twi_scl_hz(s));
    scl_verdict(name, run, SysClock::hz, s, fall != 0u ? fall : twi_fall_budget_ns(s),
                period > floor_ticks ? period - floor_ticks : 0u);
    T::release();
}

void tb_speeds() {
    print(serial, "b the three bus speeds on SCL (PA3 pin event -> TCB period and "
                  "low-width meters), against equations 29-2..29-5", crlf);
    quiesce();
    ChScl::source(EvPin<Scl>{});
    measure_speed(I2cSpeed::standard_100k, "Sm 100 kHz");
    const uint16_t desk_rise = last_rise_ns;
    const uint16_t desk_fall = last_fall_ns;
    measure_speed(I2cSpeed::fast_400k, "Fm 400 kHz");
    const uint16_t fm_rise = last_rise_ns;
    const uint16_t fm_fall = last_fall_ns;
    measure_speed(I2cSpeed::fast_plus_1m, "Fm+ 1 MHz");
    const uint16_t fmp_rise = last_rise_ns;
    const uint16_t fmp_fall = last_fall_ns;

    // The default charges the specification's worst case, because that
    // is all a driver can know. A bus that DECLARES its own measured
    // edges gets the speed back - and must still meet the floor.
    const uint16_t rise = static_cast<uint16_t>(desk_rise + 40);   // one tick of margin
    const uint16_t fall = static_cast<uint16_t>(desk_fall + 40);
    print(serial, "  this desk measures tR ~", desk_rise, " ns and tOF ~", desk_fall,
          " ns; declaring ", rise, "/", fall, " ns:", crlf);
    measure_speed(I2cSpeed::standard_100k, "Sm 100 kHz, timing declared", rise, fall);
    // The same at the two fast modes, each with the edges measured at it
    // (Fm+'s pads drive ten times harder, 29.3.3.1).
    measure_speed(I2cSpeed::fast_400k, "Fm 400 kHz, timing declared",
                  static_cast<uint16_t>(fm_rise + 40), static_cast<uint16_t>(fm_fall + 40));
    measure_speed(I2cSpeed::fast_plus_1m, "Fm+ 1 MHz, timing declared",
                  static_cast<uint16_t>(fmp_rise + 40), static_cast<uint16_t>(fmp_fall + 40));

    // Fast-mode Plus is the pads as much as the divider, and the engine
    // turns FMPEN on with the speed.
    verdict("host at 1 MHz", host_polled(I2cSpeed::fast_plus_1m));
    verdict("the engine turned FMPEN on for Fm+", T::fm_plus());
    verdict("a 1 MHz request without FMPEN is not expressible: the resource refuses it",
            !T::init({.speed = I2cSpeed::fast_plus_1m}, SysClock::hz));
    verdict("host back at 100 kHz", host_polled(I2cSpeed::standard_100k));
    verdict("the engine turned FMPEN off again", !T::fm_plus());
    print(serial, "  actual_scl_hz at 100 kHz: ", Host::actual_scl_hz(0), " Hz (tR = 0), ",
          Host::actual_scl_hz(twi_rise_budget_ns(I2cSpeed::standard_100k)),
          " Hz (the 1000 ns budget), ", Host::actual_scl_hz(desk_rise),
          " Hz (this desk's measured rise)", crlf);
    if constexpr (twi_ea_scl) {
        // The AVR EA's floor step lands on a low phase of BAUD + 6 and a
        // high of BAUD + 4 (twi_low_ticks): at tR = 0, a bus no pull-up
        // makes, that period is two clocks under 50/50's - 101 kHz at 20
        // MHz - and at the rise the speed charges it is under 100 kHz.
        verdict("actual_scl_hz at the rise the speed charges never claims more than the "
                "nominal rate",
                Host::actual_scl_hz(twi_rise_budget_ns(I2cSpeed::standard_100k)) <= 100'000u);
    } else {
        verdict("actual_scl_hz never claims more than the nominal rate",
                Host::actual_scl_hz(0) <= 100'000u);
    }
    verdict("the divider reaches the speed in force (so CLK_PER is at least four times SCL)",
            Host::speed_ok() && twi_clock_ok(SysClock::hz, Host::speed()));
    quiesce();
}

// ---- c: the combined loop and the dual loop -----------------------------------

uint8_t tx_buf[8];
uint8_t rx_buf[8];

/// Every Request shape against a client of this same instance.
template <typename C>
void shape_matrix(const char* where) {
    // write
    for (uint8_t i = 0; i < 5; ++i) tx_buf[i] = static_cast<uint8_t>(0x31 + i);
    uint8_t st = run_request<C>({client_addr, lend<Lease::reply>(tx_buf), 5, {}, 0, {}});
    bool ok = st == i2c_ok && cl_rx_n == 5 && cl_addr_hits == 1;
    for (uint8_t i = 0; i < 5; ++i) ok = ok && cl_rx[i] == tx_buf[i];
    if (!ok) {
        print(serial, "    write: status=", st, " addr_hits=", cl_addr_hits,
              " rx_n=", cl_rx_n, " first=", hex(cl_rx[0]), crlf);
    }
    verdict("write: five bytes reach the client ", where, ok);
    verdict("the client saw the STOP ", where, cl_stops >= 1);

    // read
    cl_tx_seed = 0x50;
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
    st = run_request<C>({client_addr, {}, 0, lend<Lease::reply>(rx_buf), 4, {}});
    ok = st == i2c_ok && cl_addr_hits == 1 && cl_dir_read;
    for (uint8_t i = 0; i < 4; ++i) ok = ok && rx_buf[i] == static_cast<uint8_t>(0x50 + i);
    if (!ok) {
        print(serial, "    read: status=", st, " got", hex(rx_buf[0]), " ", hex(rx_buf[1]),
              " ", hex(rx_buf[2]), " ", hex(rx_buf[3]), " sent=", cl_sent, crlf);
    }
    verdict("read: four bytes come back from the client ", where, ok);
    verdict("the client saw the host's closing NACK ", where, cl_saw_nack);

    // write-then-read (repeated START)
    cl_tx_seed = 0x80;
    tx_buf[0] = 0x11;
    tx_buf[1] = 0x22;
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
    st = run_request<C>({client_addr, lend<Lease::reply>(tx_buf), 2, lend<Lease::reply>(rx_buf), 3, {}});
    ok = st == i2c_ok && cl_rx_n == 2 && cl_rx[0] == 0x11 && cl_rx[1] == 0x22 &&
         cl_addr_hits == 2;
    for (uint8_t i = 0; i < 3; ++i) ok = ok && rx_buf[i] == static_cast<uint8_t>(0x80 + i);
    if (!ok) {
        print(serial, "    w-then-r: status=", st, " addr_hits=", cl_addr_hits,
              " rx_n=", cl_rx_n, " back ", hex(rx_buf[0]), " ", hex(rx_buf[1]), " ",
              hex(rx_buf[2]), crlf);
    }
    verdict("write-then-read: one tenure, two address packets ", where, ok);

    // probe
    st = run_request<C>({client_addr, {}, 0, {}, 0, {}});
    verdict("probe: the address alone, ACKed ", where,
            st == i2c_ok && cl_addr_hits == 1 && cl_rx_n == 0);
    st = run_request<C>({absent_addr, {}, 0, {}, 0, {}});
    verdict("probe of an address nobody holds: nack_addr ", where,
            st == i2c_nack_addr && cl_addr_hits == 0);
}

void tc_loops() {
    print(serial, "c the COMBINED loop (host and client on PA2/PA3) and the DUAL loop "
                  "(client moved to PC2/PC3)", crlf);
    quiesce();

    verdict("host init", host_polled());
    verdict("client init joins the running host", client_polled());
    verdict("both halves are enabled", T::host_enabled() && T::client_enabled());
    verdict("the client is not in dual mode", !T::dual_mode());
    shape_matrix<Client>("(combined)");

    quiesce();
    verdict("host init for the dual loop", host_polled());
    verdict("dual client init on PC2/PC3", DualClient::init(clock, {.address = client_addr}));
    verdict("dual mode is on", T::dual_mode());
    verdict("the dual client's pins are PC2/PC3",
            DualClient::sda_pin().port == 'C' && DualClient::sda_pin().pin == 2);
    shape_matrix<DualClient>("(dual)");
    quiesce();
}

// ---- d: the address-match space ----------------------------------------------

/// Probe an address and say whether anybody ACKed.
template <typename C>
bool acked(uint8_t addr) {
    return run_request<C>({addr, {}, 0, {}, 0, {}}) == i2c_ok;
}

/// A write to an address no Request may name (util/i2c_bus.hpp): true when
/// start() itself answered it i2c_rejected and the client, serviced for as
/// long as a whole tenure would take, matched no address packet - nothing
/// reached the wire.
template <typename C>
bool refused_quietly(uint8_t addr) {
    cl_reset();
    tx_buf[0] = 0x5A;
    const bool sync = Host::start({addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    const uint8_t st = Host::status();
    serve_client_for<C, 10>();
    return sync && st == i2c_rejected && cl_addr_hits == 0u;
}

void td_addresses() {
    print(serial, "d the address-match space, proven by who ACKs", crlf);
    quiesce();
    cl_read_address = true;
    verdict("host init", host_polled());

    verdict("client at 0x42", client_polled(client_addr));
    verdict("0x42 ACKs", acked<Client>(client_addr));
    verdict("the client stored the address it matched", cl_last_addr == client_addr);
    verdict("0x43 NACKs", !acked<Client>(0x43));

    // The general call is an address no Request may name: refused inside
    // start() even with the client answering it, and nothing reaches the
    // client - the same for 0x7A, a 10-bit prefix.
    verdict("client at 0x42 with the General Call bit",
            client_polled(client_addr, {.general_call = true}));
    verdict("0x42 still ACKs", acked<Client>(client_addr));
    verdict("0x00 (the general call) and 0x7A are refused inside start(), and the client, "
            "answering the general call, sees nothing",
            refused_quietly<Client>(0x00) && refused_quietly<Client>(0x7A));

    // A mask: the SET bits are the address bits the match logic IGNORES.
    verdict("client at 0x40 with mask 0x03 (a range)",
            client_polled(0x40, {.address_mask = 0x03}));
    bool range = true;
    for (uint8_t a = 0x40; a <= 0x43; ++a) range = range && acked<Client>(a);
    verdict("0x40..0x43 all ACK", range);
    verdict("0x44 NACKs", !acked<Client>(0x44));
    verdict("0x3F NACKs", !acked<Client>(0x3F));

    // ADDREN = 1: the same field is a SECOND exact address.
    verdict("client at 0x42 with a second address 0x55",
            client_polled(client_addr, {.address_mask = 0x55, .second_address = true}));
    verdict("0x42 ACKs", acked<Client>(client_addr));
    verdict("0x55 ACKs", acked<Client>(0x55));
    verdict("0x43 NACKs (no masking now)", !acked<Client>(0x43));
    verdict("0x54 NACKs", !acked<Client>(0x54));

    // PMEN answers everything.
    verdict("client promiscuous", client_polled(client_addr, {.promiscuous = true}));
    bool all = true;
    const uint8_t probes[4] = {0x08, 0x33, 0x66, absent_addr};
    for (uint8_t i = 0; i < 4; ++i) all = all && acked<Client>(probes[i]);
    verdict("0x08, 0x33, 0x66 and 0x77 all ACK", all);
    print(serial, "  the last promiscuous match arrived as address ", hex(cl_last_addr), crlf);
    verdict("the client reports the address it was called on", cl_last_addr == absent_addr);

    quiesce();
}

// ---- e: the chapter's cases, and the NACKs -----------------------------------

void te_cases() {
    print(serial, "e the host cases M1..M3 and the client cases S1..S3, and the two "
                  "NACKs a host can meet", crlf);
    quiesce();
    verdict("host init", host_polled());
    verdict("client init", client_polled());

    // M1: address+W ACKed -> WIF, RXACK = 0, CLKHOLD = 1, bus Owner.
    cl_reset();
    T::address_write(client_addr);
    uint8_t st = pump_to_host_flag<Client>();
    print(serial, "  M1 MSTATUS=", hex(st), crlf);
    verdict("M1: WIF set, ACK received, clock held, bus Owner",
            (st & TWI_WIF_bm) && !(st & TWI_RXACK_bm) && (st & TWI_CLKHOLD_bm) &&
            (st & TWI_BUSSTATE_gm) == TWI_BUSSTATE_OWNER_gc);
    verdict("S1: the client matched the address with DIR = 0",
            cl_addr_hits == 1 && !cl_dir_read);
    T::host_command(TwiHostCmd::stop);
    serve_client_for<Client, 2>();
    verdict("S3: the client saw the STOP (AP = 0)", cl_stops == 1);

    // M2: address+R ACKed -> the client owns the bus, a byte follows.
    cl_reset();
    cl_tx_seed = 0x9A;
    T::address_read(client_addr);
    st = pump_to_host_flag<Client>();
    print(serial, "  M2 MSTATUS=", hex(st), " first byte=", hex(T::host_read()), crlf);
    verdict("M2: the read raised RIF, not WIF", (st & TWI_RIF_bm) && !(st & TWI_WIF_bm));
    verdict("S2: the client matched the address with DIR = 1",
            cl_addr_hits == 1 && cl_dir_read && cl_sent >= 1);
    T::host_command(TwiHostCmd::stop, TwiAck::nack);
    serve_client_for<Client, 2>();

    // M3: nobody answers -> WIF and RXACK both set.
    cl_reset();
    T::address_write(absent_addr);
    st = pump_to_host_flag<Client>();
    print(serial, "  M3 MSTATUS=", hex(st), crlf);
    verdict("M3: WIF set and RXACK says NACK", (st & TWI_WIF_bm) && (st & TWI_RXACK_bm));
    verdict("M3: no client matched", cl_addr_hits == 0);
    T::host_command(TwiHostCmd::stop);
    delay_us(clock, 200);

    // The engine's two NACK verdicts.
    verdict("the engine reports nack_addr for an absent device",
            run_request<Client>({absent_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}}) == i2c_nack_addr);

    // A client that NACKs the second data byte: the host must call it
    // nack_data, and the wire must carry only what was accepted.
    cl_nack_after = 2;
    for (uint8_t i = 0; i < 5; ++i) tx_buf[i] = static_cast<uint8_t>(0xC0 + i);
    const uint8_t nd = run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 5, {}, 0, {}});
    print(serial, "  client NACK after 2 bytes: engine says ", nd, " (i2c_nack_data = ",
          i2c_nack_data, "), client took ", cl_rx_n, " bytes", crlf);
    verdict("the engine reports nack_data", nd == i2c_nack_data);
    verdict("the client stopped the write where it NACKed", cl_rx_n == 2);
    verdict("the two bytes it did take are the right ones",
            cl_rx[0] == 0xC0 && cl_rx[1] == 0xC1);
    cl_nack_after = 0xFF;

    // RXACK on the client side: after the host's last read byte.
    cl_reset();
    cl_tx_seed = 0x70;
    (void)run_request<Client>({client_addr, {}, 0, lend<Lease::reply>(rx_buf), 3, {}});
    verdict("RXACK on the client: it saw the host's closing NACK", cl_saw_nack);

    quiesce();
}

// ---- f: the two Smart modes ---------------------------------------------------

uint8_t mcmd_writes = 0;

/// A host-side read done by hand, counting every MCMD strobe. With Smart
/// mode the acknowledge action rides the MDATA read and only the closing
/// STOP is a command.
uint8_t manual_read(uint8_t addr, uint8_t* dst, uint8_t len, bool smart) {
    mcmd_writes = 0;
    T::host_smart(smart);
    cl_reset();
    T::address_read(addr);
    uint8_t st = pump_to_host_flag<Client>();
    if (!(st & TWI_RIF_bm)) return 0xFE;
    for (uint8_t i = 0; i < len; ++i) {
        const bool last = static_cast<uint8_t>(i + 1) >= len;
        if (smart) {
            T::ack_action(last ? TwiAck::nack : TwiAck::ack);
            dst[i] = T::host_read();
        } else {
            dst[i] = T::host_read();
            if (!last) {
                T::host_command(TwiHostCmd::recv_trans, TwiAck::ack);
                ++mcmd_writes;
            }
        }
        if (last) break;
        st = pump_to_host_flag<Client>();
        if (!(st & TWI_RIF_bm)) return 0xFD;
    }
    T::host_command(TwiHostCmd::stop, TwiAck::nack);
    ++mcmd_writes;
    serve_client_for<Client, 2>();
    T::host_smart(false);
    return i2c_ok;
}

void tf_smart() {
    print(serial, "f Smart mode on both sides: the acknowledge that rides a data "
                  "access, and the flag that clears itself", crlf);
    quiesce();
    verdict("host init", host_polled());
    verdict("client init", client_polled());

    uint8_t plain[4] = {0, 0, 0, 0};
    uint8_t smart[4] = {0, 0, 0, 0};
    cl_tx_seed = 0x60;
    const uint8_t r1 = manual_read(client_addr, plain, 4, false);
    const uint8_t explicit_cmds = mcmd_writes;
    cl_tx_seed = 0x60;
    const uint8_t r2 = manual_read(client_addr, smart, 4, true);
    const uint8_t smart_cmds = mcmd_writes;
    print(serial, "  four bytes read: explicit needs ", explicit_cmds,
          " MCMD strobes, Smart mode ", smart_cmds, crlf);
    bool same = r1 == i2c_ok && r2 == i2c_ok;
    for (uint8_t i = 0; i < 4; ++i) {
        same = same && plain[i] == smart[i] && plain[i] == static_cast<uint8_t>(0x60 + i);
    }
    verdict("both host modes read the same four bytes", same);
    verdict("Smart mode spends three fewer MCMD strobes",
            explicit_cmds == 4 && smart_cmds == 1);

    // The acknowledge action is NOT performed on an MDATA write (29.5.5):
    // a host Smart-mode WRITE behaves exactly like the explicit one.
    T::host_smart(true);
    for (uint8_t i = 0; i < 3; ++i) tx_buf[i] = static_cast<uint8_t>(0xE0 + i);
    const uint8_t w = run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 3, {}, 0, {}});
    bool wok = w == i2c_ok && cl_rx_n == 3;
    for (uint8_t i = 0; i < 3; ++i) wok = wok && cl_rx[i] == tx_buf[i];
    verdict("Smart mode does not disturb a host WRITE (ACKACT is not sent on a "
            "DATA write)", wok);
    T::host_smart(false);

    // Client Smart mode: touching SDATA clears DIF by itself.
    verdict("client re-init with Smart mode",
            client_polled(client_addr, {.smart = true}));
    verdict("SCTRLA.SMEN is set", T::client_smart());
    cl_reset();
    T::address_write(client_addr);
    bool dif_cleared_by_data = false;
    // Each wait 5 ms against a 9-bit frame of 90 us. Their answers are
    // dropped on purpose: the verdict below reads DIF itself, and an
    // address the client never matched leaves DIF down.
    (void)brio::wait_ticks<P>(
        [] {
            const auto s = Client::isr();
            if (s.address_or_stop() && s.is_address()) {
                cl_addr_hits = cl_addr_hits + 1;
                Client::respond(TwiAck::ack);
            }
            return (T::host_status() & (TWI_WIF_bm | TWI_RIF_bm)) != 0u;
        },
        brio::ticks_from_ms<P>(5));
    T::host_write(0x5C);                       // one data byte to the client
    (void)brio::wait_ticks<P>([] { return T::data_flag(); }, brio::ticks_from_ms<P>(5));
    const bool dif_before = T::data_flag();
    const uint8_t got = T::client_read();      // Smart mode: this clears DIF and ACKs
    dif_cleared_by_data = !T::data_flag();
    print(serial, "  client Smart mode: DIF before the SDATA read = ", dif_before ? 1 : 0,
          ", after = ", T::data_flag() ? 1 : 0, ", byte = ", hex(got), crlf);
    verdict("the client's DIF clears on the SDATA access alone",
            dif_before && dif_cleared_by_data && got == 0x5C);
    T::host_command(TwiHostCmd::stop);
    delay_us(clock, 500);

    // And a whole exchange through the task's Smart-mode path.
    verdict("client Smart mode moves a whole write",
            run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 3, {}, 0, {}}) == i2c_ok &&
            cl_rx_n == 3 && cl_rx[0] == 0xE0);
    quiesce();
}

// ---- g: Quick Command ---------------------------------------------------------

uint16_t count_edges_of(void (*body)()) {
    SclCount::init(ChScl{});
    SclCount::reset();
    body();
    const uint16_t c = SclCount::count();
    Stopwatch::disable();
    return c;
}

void tg_quick() {
    print(serial, "g Quick Command (QCEN): the address packet IS the transaction, "
                  "counted in SCL edges", crlf);
    quiesce();
    ChScl::source(EvPin<Scl>{});
    verdict("host init", host_polled());
    verdict("client init", client_polled());

    // The instrument's own offset first: an idle bus must count nothing,
    // so every edge below is traffic.
    const uint16_t idle_edges = count_edges_of([] { delay_us(clock, 500); });
    print(serial, "  the counter armed on an idle (high) SCL reads ", idle_edges,
          " edges with no traffic", crlf);
    verdict("the edge counter has no arming offset on this line", idle_edges == 0);

    // The reference, and the model: a transaction of N nine-bit frames
    // shows 9N + 1 rising edges, because the STOP condition itself needs
    // SCL to go back HIGH before SDA is released (figure 29-3).
    tx_buf[0] = 0x5A;
    tx_buf[1] = 0xA5;
    uint16_t edges = count_edges_of([] {
        (void)run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    });
    const uint16_t two_frames = edges;
    edges = count_edges_of([] {
        (void)run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}});
    });
    const uint16_t three_frames = edges;
    print(serial, "  a one-byte write: ", two_frames, " SCL rising edges; a two-byte "
          "write: ", three_frames, " (model 9N + 1: the STOP's own rise)", crlf);
    verdict("a one-byte write is two 9-bit frames plus the STOP's rise",
            two_frames == 19);
    verdict("a two-byte write is three of them plus the same one rise",
            three_frames == 28);

    // Quick Command, write direction.
    Host::quick_command(true);
    verdict("QCEN is set", T::quick_command());
    uint8_t st = 0;
    edges = count_edges_of([] {
        (void)run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 4, {}, 0, {}});
    });
    st = Host::status();
    print(serial, "  a quick command (W): ", edges, " SCL rising edges - one 9-bit "
          "frame and the STOP's rise, status ", st, crlf);
    verdict("the quick command is ONE frame however long the data spans are",
            edges == 10 && st == i2c_ok && cl_rx_n == 0);
    verdict("the client still matched the address", cl_addr_hits == 1);

    // Both directions at the resource level: the R/W bit picks the flag.
    cl_reset();
    T::address_write(client_addr);
    uint8_t s = pump_to_host_flag<Client>();
    print(serial, "  QCEN write direction MSTATUS=", hex(s), crlf);
    verdict("QCEN + W raises WIF and not RIF", (s & TWI_WIF_bm) && !(s & TWI_RIF_bm));
    T::host_command(TwiHostCmd::stop);
    delay_us(clock, 500);

    cl_reset();
    T::address_read(client_addr);
    s = pump_to_host_flag<Client>();
    print(serial, "  QCEN read direction MSTATUS=", hex(s), crlf);
    verdict("QCEN + R raises RIF and not WIF", (s & TWI_RIF_bm) && !(s & TWI_WIF_bm));
    T::host_command(TwiHostCmd::stop);
    delay_us(clock, 500);

    Host::quick_command(false);
    verdict("QCEN off again, an ordinary write moves its byte",
            run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}}) == i2c_ok &&
            cl_rx_n == 1 && cl_rx[0] == 0x5A);
    quiesce();
}

// ---- h: the bus state machine and the injector --------------------------------

/// The budget of time_to_idle(): 32000 CLK_PER ticks, 1.6 ms at 20 MHz
/// and 1.33 ms at 24 - more than six times the longest time-out letter h
/// times (200 us) - and within half the 16-bit stopwatch's wrap, so the
/// poll that sees it run out (one turn some twenty cycles, a tick
/// handler a few microseconds) reads it long before the count folds.
constexpr uint16_t idle_budget = 32'000;
static_assert(brio::span_fits<16>(idle_budget), "the budget within half the 16-bit wrap");
static_assert(static_cast<uint32_t>(idle_budget) >= 6ul * 200ul * mhz,
              "the budget must outlast the 200 us setting with room to spare");

/// Microseconds until BUSSTATE leaves Busy (0xFFFF = not within
/// idle_budget). The stopwatch is a TCB at CLK_PER counting from 0 at
/// the call; the poll reads the state first and the stopwatch after, so
/// a reading is late by up to one turn, never early.
uint16_t time_to_idle() {
    Stopwatch::init({.mode = TcbMode::capture, .clock = TcbClock::div1, .compare = 0});
    Stopwatch::count(0);
    uint16_t result = 0xFFFF;
    for (;;) {
        const bool idle = T::bus_state() == TwiBusState::idle;
        const uint16_t t = Stopwatch::count();
        if (idle) {
            result = static_cast<uint16_t>(t / mhz);
            break;
        }
        if (t > idle_budget) break;
    }
    Stopwatch::disable();
    return result;
}

void th_busstate() {
    print(serial, "h the bus state machine, driven by a bit-banged injector on the "
                  "route's dual pair (PC2/PC3, Dual mode off)", crlf);
    quiesce();
    report_portb_tap();
    verdict("the injector's pins really are the host's own bus node", node_tied(true));
    verdict("host init", host_polled());
    verdict("client init", client_polled());
    verdict("the bus starts Idle", T::bus_state() == TwiBusState::idle);

    // A foreign START seen by an idle host: Idle -> Busy.
    inject_start_and_leave();
    const bool busy = T::bus_state() == TwiBusState::busy;
    print(serial, "  after an injected START, BUSSTATE = ",
          static_cast<uint8_t>(T::bus_state()), " (3 = Busy)", crlf);
    verdict("an externally generated START makes the bus Busy", busy);
    verdict("no time-out configured: it stays Busy (for the whole budget, over a ms)",
            time_to_idle() == 0xFFFF);

    // A foreign STOP puts it back.
    inject_stop();
    delay_us(clock, 50);
    verdict("an externally generated STOP makes it Idle again",
            T::bus_state() == TwiBusState::idle);

    // The three time-out settings, measured.
    const TwiTimeout tos[3] = {TwiTimeout::us50, TwiTimeout::us100, TwiTimeout::us200};
    const char* names[3] = {"50 us", "100 us", "200 us"};
    const uint16_t nominal[3] = {50, 100, 200};
    // The three legs on a drained console, printed after the last: no
    // transmit interrupt inside a timed leg.
    uint16_t t[3];
    bool went_busy[3];
    if (!console_drain()) {
        verdict("the console drained before the timed legs", false);
        quiesce();
        return;
    }
    for (uint8_t i = 0; i < 3; ++i) {
        T::timeout(tos[i]);
        inject_start_and_leave();
        went_busy[i] = T::bus_state() == TwiBusState::busy;
        t[i] = time_to_idle();
    }
    // How long each takes is printed, not judged here: on the DA/DB the
    // supervisor's base "is dependent on the baud rate setting" (29.3.3.1)
    // and no figure ties it to microseconds; on the AVR EA letter v times
    // it against its documented base (MCLKTIMEBASE) from the last bus
    // activity. Judged: each setting does return the bus to Idle, and the
    // three in the order the register names them.
    for (uint8_t i = 0; i < 3; ++i) {
        print(serial, "  TIMEOUT ", names[i], ": Busy -> Idle after ", t[i], " us (the setting ",
              nominal[i], ")", crlf);
        verdict("the inactive-bus time-out returns the bus to Idle at ", names[i],
                went_busy[i] && t[i] != 0xFFFF);
    }
    verdict("the three settings release in their order, 50 < 100 < 200",
            t[0] < t[1] && t[1] < t[2]);
    T::timeout(TwiTimeout::disabled);
    inject_stop();
    T::force_idle();

    // A START directly followed by a STOP is the protocol violation of
    // 29.5.6 (the detector needs CLK_PER >= 4 x SCL, which this suite has).
    T::clear_host_flags(TWI_BUSERR_bm | TWI_WIF_bm | TWI_RIF_bm);
    const bool clean_before = !T::bus_error();
    inject_start_stop();
    delay_us(clock, 200);
    const uint8_t st = T::host_status();
    print(serial, "  after START-then-STOP, MSTATUS=", hex(st), crlf);
    verdict("a START directly followed by a STOP raises BUSERR",
            clean_before && (st & TWI_BUSERR_bm));
    const bool client_saw = T::client_bus_error();
    print(serial, "  the client half saw BUSERR: ", client_saw ? 1 : 0, crlf);
    T::clear_host_flags(TWI_BUSERR_bm | TWI_WIF_bm | TWI_RIF_bm);
    T::clear_client_flags(TWI_BUSERR_bm | TWI_COLL_bm | TWI_APIF_bm | TWI_DIF_bm);
    T::force_idle();
    verdict("BUSERR clears by writing a one to it", !T::bus_error());

    // A host told to start on a Busy bus WAITS (29.3.2.2.3).
    inject_start_and_leave();
    verdict("the bus is Busy again", T::bus_state() == TwiBusState::busy);
    cl_reset();
    T::address_write(client_addr);
    bool waited = true;
    for (uint16_t i = 0; i < 2000; ++i) {
        delay_us(clock, 1);
        service_client<Client>();          // the client must be free to answer
        if (T::write_flag()) { waited = false; break; }
    }
    verdict("the host held its START while the bus was Busy (2 ms)", waited);
    verdict("nothing reached the client", cl_addr_hits == 0);
    // Releasing THAT bus with a hand-made STOP is itself a violation: the
    // injected START was followed by a clock, so the STOP lands inside a
    // byte. The DA/DB host calls it BUSERR and drops the transaction it
    // was holding; the AVR EA's takes it as the tenure's end and launches
    // its own - measured, not assumed, both.
    inject_stop();
    const uint8_t imm = T::host_status();
    print(serial, "  a STOP injected mid-byte: MSTATUS=", hex(imm), ", client matches=",
          cl_addr_hits, crlf);
    // Printed, not judged: 27.5.6 (the AVR EA) carries the DA/DB's 29.5.6
    // text word for word, and the two families were measured to answer
    // differently - BUSERR with the address held (the DA/DB), the STOP
    // taken as the tenure's end and the held START launched (the AVR EA).
    // One die per family is no contract; what follows recovers either way.
    print(serial, "  a STOP inside a byte: ", (imm & TWI_BUSERR_bm) ? "BUSERR" : "no BUSERR",
          ", BUSSTATE ", static_cast<uint8_t>(imm & TWI_BUSSTATE_gm), crlf);
    verdict("the address did not reach the client on the STOP itself", cl_addr_hits == 0);

    // The START the host has been holding all this time is still
    // pending: clearing BUSERR and declaring the bus idle lets it go.
    T::clear_host_flags(TWI_BUSERR_bm | TWI_WIF_bm | TWI_RIF_bm);
    cl_reset();
    T::force_idle();
    const uint8_t after = pump_to_host_flag<Client>();
    print(serial, "  once the bus is Idle again: MSTATUS=", hex(after),
          ", client matches=", cl_addr_hits, crlf);
    verdict("the held transaction survives the wait and goes out on the idle bus",
            (after & TWI_WIF_bm) && !(after & TWI_RXACK_bm) && cl_addr_hits == 1);
    T::host_command(TwiHostCmd::stop);
    serve_client_for<Client, 2>();

    // The other legal way out of a bus somebody else left Busy: the
    // inactive-bus time-out (29.3.2.2.2) returns the bus to Idle without
    // any software help. What happens to a transaction HELD across that
    // release is NOT a contract: at the maturation instant the pending
    // launch races the bus-state logic, and the bench observes both
    // outcomes - a clean launch, or the launch dying in a NAKED BUSERR
    // (no WIF, no ARBLOST, unlike the chapter's M4 signature; nothing on
    // the wire, the client silent, and CLKHOLD can be left standing, so
    // a flags-clear is NOT enough - recover() is). Which one comes out
    // is deterministic per build and desk (the phase of the last bus
    // edge decides), so a single-outcome verdict here is a coin promoted
    // to a contract. The reliable half - and the verdicts below - is
    // that the time-out DID release the bus and that the address goes
    // out on it, immediately or on the recover-and-retry; software must
    // treat a naked BUSERR after a held start as "recover and retry",
    // not "bus dead".
    Host::recover();
    delay_us(clock, 500);
    inject_start_and_byte();
    verdict("the bus is Busy for the third time", T::bus_state() == TwiBusState::busy);
    cl_reset();
    T::address_write(client_addr);
    T::timeout(TwiTimeout::us200);
    const uint8_t after2 = pump_to_host_flag<Client>();
    const bool clean_launch = (after2 & TWI_WIF_bm) && !(after2 & TWI_RXACK_bm) &&
                              cl_addr_hits == 1;
    const bool naked_buserr = (after2 & TWI_BUSERR_bm) && !(after2 & TWI_WIF_bm) &&
                              cl_addr_hits == 0;
    print(serial, "  after the 200 us time-out: MSTATUS=", hex(after2),
          ", client matches=", cl_addr_hits,
          clean_launch ? " (clean launch)"
                       : naked_buserr ? " (naked BUSERR: the launch lost the race)" : "",
          crlf);
    verdict("the time-out released the bus: a clean launch or the naked-BUSERR race",
            clean_launch || naked_buserr);
    if (clean_launch) T::host_command(TwiHostCmd::stop);
    else Host::recover();
    cl_reset();
    T::address_write(client_addr);
    const uint8_t again = pump_to_host_flag<Client>();
    verdict("and the address goes out on the released bus",
            (again & TWI_WIF_bm) && !(again & TWI_RXACK_bm) && cl_addr_hits == 1);
    T::host_command(TwiHostCmd::stop);
    T::timeout(TwiTimeout::disabled);
    serve_client_for<Client, 2>();

    // The recovery verb the errata prescribe instead of FLUSH.
    Host::recover();
    verdict("recover() (an ENABLE cycle, not FLUSH) leaves the bus Idle",
            T::bus_state() == TwiBusState::idle && T::host_enabled());
    verdict("and the bus still works after it",
            run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}}) == i2c_ok);

    quiesce();
    verdict("the injector pins are parked as inputs with OUT = 0 (errata hygiene for "
            "the next owner of the dual pair)",
            !InjSda::is_output() && !InjScl::is_output() &&
            (PORTC.OUT & (PIN2_bm | PIN3_bm)) == 0 &&
            (PORTB.OUT & (PIN2_bm | PIN3_bm)) == 0);
}

// ---- i: the two ISR bodies ----------------------------------------------------

volatile bool isr_mode = false;
volatile bool bus_mode = false;    ///< the completion also goes to the arbiter (test j)
volatile bool timed_mode = false;  ///< ... or to the TIMED arbiter (test t)
volatile bool host_done = false;
volatile uint16_t host_ints = 0;
/// The completions the vector heard (isr() true), counted: letter w judges one a request.
volatile uint8_t host_completions = 0;
volatile uint8_t host_entry_status = 0;   ///< MSTATUS at the last entry the vector made in isr_mode

void ti_interrupts() {
    print(serial, "i the two vectors: one host interrupt per byte, the client's "
                  "APIF/DIF discipline, no storms", crlf);
    quiesce();
    verdict("host init", host_polled());
    verdict("client init", Client::init(clock, {.address = client_addr,
                                                .stop_interrupt = true,
                                                .data_interrupt = true,
                                                .address_interrupt = true}));
    cl_reset();
    cli();
    host_done = false;
    host_ints = 0;
    isr_mode = true;
    T::enable_read_interrupt(true);
    T::enable_write_interrupt(true);
    sei();

    for (uint8_t i = 0; i < 6; ++i) tx_buf[i] = static_cast<uint8_t>(0x21 + i);
    bool started = !Host::start({client_addr, lend<Lease::reply>(tx_buf), 6, {}, 0, {}});
    // 50 ms against a 7-frame tenure of 0.7 ms; dropped on purpose: the
    // verdict below reads host_done itself.
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(50));
    delay_us(clock, 2000);
    const uint16_t hi = host_ints;
    const uint16_t ci = cl_ints;
    const uint16_t hits = cl_addr_hits;
    const uint16_t stops = cl_stops;
    const uint16_t data = cl_data_events;
    const uint8_t rxn = cl_rx_n;
    isr_mode = false;
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);

    print(serial, "  a six-byte write: ", hi, " host interrupts, ", ci,
          " client interrupts (", hits, " address, ", data, " data, ", stops, " stop)", crlf);
    verdict("the transaction ran on the vectors", started && host_done &&
            Host::status() == i2c_ok);
    verdict("one host interrupt per byte plus the address (7)", hi == 7);
    verdict("the client got address + six data + stop (8)", ci == 8 && hits == 1 &&
            data == 6 && stops == 1);
    bool ok = rxn == 6;
    for (uint8_t i = 0; i < 6; ++i) ok = ok && cl_rx[i] == tx_buf[i];
    verdict("and the bytes are exact", ok);

    // No storm: with the transaction over and the flags served, the
    // vectors must be silent.
    const uint16_t h0 = host_ints, c0 = cl_ints;
    cli();
    T::enable_read_interrupt(true);
    T::enable_write_interrupt(true);
    sei();
    delay_us(clock, 5000);
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    print(serial, "  5 ms idle with both enables on: ", host_ints - h0, " host, ",
          cl_ints - c0, " client interrupts", crlf);
    verdict("an idle bus raises no interrupt at all",
            host_ints == h0 && cl_ints == c0);

    quiesce();
}

// ---- j: a commit under traffic, and the arbiter -------------------------------

/// A tiny AO: somewhere for the arbiter's reply to land.
struct Sink {
    using Event = I2cDone;
    static inline EventQueue<Event, 4, P> queue;
};

bool rebase_step(uint32_t hz, const char* what) {
    for (uint8_t i = 0; i < 4; ++i) tx_buf[i] = static_cast<uint8_t>(hz / 1'000'000u + i);
    const uint8_t st = run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 4, {}, 0, {}});
    bool ok = st == i2c_ok && cl_rx_n == 4;
    for (uint8_t i = 0; i < 4; ++i) ok = ok && cl_rx[i] == tx_buf[i];
    verdict("the exchange is exact ", what, ok);

    const uint8_t baud = T::baud();
    ChScl::source(EvPin<Scl>{});
    meter_mode = 0;
    SclFreq::init(DynClock{}, ChScl{}, TcbClock::div1);
    meter_reset();
    nack_traffic(6);
    meter_stop();
    const uint16_t period = meter_min;
    const SclReading run = scl_reading();
    const uint16_t floor_ticks = static_cast<uint16_t>(twi_period_ticks(hz, baud, 0));
    const uint16_t budget = static_cast<uint16_t>(
        twi_period_ticks(hz, baud, twi_rise_budget_ns(I2cSpeed::standard_100k)));
    print(serial, "  ", what, ": CLK_PER = ", hz, " Hz, MBAUD = ", baud, ", SCL period ",
          period, " ticks = ", period ? hz / period : 0, " Hz (window ", floor_ticks,
          "..", budget, "), actual_scl_hz(0) = ", Host::actual_scl_hz(0), crlf);
    const bool tracked = period >= floor_ticks && period <= budget;
    verdict("MBAUD was re-derived and SCL stayed in the window ", what, tracked);
    // Against 100 kHz asked, on the meter's ticks of the CLK_PER in force
    // - the clock itself being what the DynamicClock says it set.
    scl_verdict(what, run, hz, I2cSpeed::standard_100k,
                twi_fall_budget_ns(I2cSpeed::standard_100k),
                period > floor_ticks ? period - floor_ticks : 0u);
    return ok && tracked;
}

void tj_rebase() {
    print(serial, at24 ? "j 24 -> 12 -> 24 MHz under traffic, then the I2cBus/BusMaster stack "
                         "over the engine"
                       : "j 20 -> 10 -> 20 MHz under traffic, then the I2cBus/BusMaster stack "
                         "over the engine", crlf);
    quiesce();
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    verdict("host init on the dynamic clock", Host::init(DynClock{}));
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    verdict("client init on the dynamic clock",
            Client::init(DynClock{}, {.address = client_addr}));

    (void)rebase_step(SysClock::hz, at24 ? "at 24 MHz" : "at 20 MHz");
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    (void)rebase_step(SysClock::hz / 2u, at24 ? "at 12 MHz" : "at 10 MHz");
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    (void)rebase_step(SysClock::hz, at24 ? "back at 24 MHz" : "back at 20 MHz");

    // The arbiter, on the real bus, against this instance's own client.
    Bus::init();
    cl_reset();
    cl_tx_seed = 0x33;
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
    cli();
    host_done = false;
    isr_mode = true;
    bus_mode = true;
    T::enable_read_interrupt(true);
    T::enable_write_interrupt(true);
    sei();
    tx_buf[0] = 0x7B;
    post<Bus>(Host::Request{client_addr, lend<Lease::reply>(tx_buf), 1, lend<Lease::reply>(rx_buf), 2,
                            reply_to<Sink, I2cDone>()});
    uint8_t status = 0xFF;
    // 500 ms against a three-frame tenure under a millisecond; the answer
    // is the verdict's `replied` below.
    bool replied = brio::wait_ticks<P>(
        [&] {
            service_client<Client>();
            (void)serve_one<Bus>();   // in its slot: the arbiter holds what waits
            if (const auto r = Sink::queue.pop()) {
                status = r->status;
                return true;
            }
            return false;
        },
        brio::ticks_from_ms<P>(500));
    isr_mode = false;
    bus_mode = false;
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    print(serial, "  the arbitrated write-then-read replied ", status, " (i2c_ok = ",
          i2c_ok, "), read back ", hex(rx_buf[0]), " ", hex(rx_buf[1]), crlf);
    verdict("one arbitrated request end to end through I2cBus",
            replied && status == i2c_ok && cl_rx_n == 1 && cl_rx[0] == 0x7B &&
            rx_buf[0] == 0x33 && rx_buf[1] == 0x34);
    verdict("the arbiter rejected nothing", Bus::rejected_count() == 0);

    // A speed the clock in force cannot make is refused INSIDE start()
    // and reaches the requester through the arbiter as i2c_rejected:
    // nothing moves on the wire, and the arbiter's own tally stays (its
    // rejection is the full FIFO's, a different fact). The clock goes to
    // refusal_hz, where Fm+ has no MBAUD and the console still runs; where
    // no rate is both, the leg is not run - a switch the console cannot
    // follow is refused (its prepare() answers cannot), and a 1 MHz request
    // at a rate that makes Fm+ goes on the wire to a client this loop does
    // not serve, which holds SCL until the per-bus timeout answers
    // i2c_timeout (255).
    if constexpr (refusal_hz == 0u) {
        bench.skip("a speed the clock in force cannot make, refused inside start(): no rate of "
                   "this clock lets the console's 460800 baud run and leaves Fm+ without an MBAUD");
    } else {
        print(serial, "  the refusal leg at ", refusal_hz, " Hz", crlf);
        verdict("switch to the refusal leg's rate", switched(refusal_hz));
        verdict("speed_ok says no to 1 MHz there, yes to 100 kHz",
                !Host::speed_ok(I2cSpeed::fast_plus_1m) && Host::speed_ok(I2cSpeed::standard_100k));
        cl_reset();
        status = 0xFF;
        post<Bus>(Host::Request{client_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, reply_to<Sink, I2cDone>(),
                                I2cSpeed::fast_plus_1m});
        // The refusal comes inside start(), in the first dispatch: 50 ms is
        // generous; the answer is the verdict's `replied` below.
        replied = brio::wait_ticks<P>(
            [&] {
                (void)serve_one<Bus>();   // in its slot: the arbiter holds what waits
                if (const auto r = Sink::queue.pop()) {
                    status = r->status;
                    return true;
                }
                return false;
            },
            brio::ticks_from_ms<P>(50));
        print(serial, "  a 1 MHz request there replied ", status, " (i2c_rejected = ", i2c_rejected,
              "), the client saw ", cl_rx_n, " bytes", crlf);
        verdict("the request is answered i2c_rejected inside start(), the wire untouched",
                replied && status == i2c_rejected && cl_rx_n == 0 && Bus::rejected_count() == 0);
        verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    }

    // FMPEN across a round. The Fm+ pads (CTRLA.FMPEN, 29.5.1) are the
    // speed's, and CTRLA is one register for both halves: a round rewrites
    // MBAUD alone, so it never clears the pads a client asked for nor takes
    // the client half down. Register reads, exact.
    //  - combined: the host at 100 kHz, then the client asking for the Fm+
    //    pads (the other host of its bus runs Fm+): FMPEN set; a round to
    //    half the rate and back leaves FMPEN set and both halves enabled;
    //  - a released host: the host at 1 MHz (FMPEN set), released (CTRLA 0),
    //    the client alone on the instance: a round leaves FMPEN clear and the
    //    client enabled - a commit of a host that runs nothing writes no
    //    register (where 1 MHz has an MBAUD at half the rate, a commit that
    //    re-derived the released host's speed would set FMPEN there).
    quiesce();
    verdict("host init at 100 kHz", Host::init(DynClock{}));
    verdict("the client joins asking for the Fm+ pads",
            Client::init(DynClock{}, {.address = client_addr, .fm_plus = true}));
    verdict("FMPEN set, both halves enabled", T::fm_plus() && T::host_enabled() && T::client_enabled());
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    const bool pads_half = T::fm_plus() && T::host_enabled() && T::client_enabled();
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    const bool pads_full = T::fm_plus() && T::host_enabled() && T::client_enabled();
    verdict("the client's FMPEN and both halves kept across the rounds", pads_half && pads_full);
    quiesce();
    verdict("host init at 1 MHz", Host::init(DynClock{}, {.speed = I2cSpeed::fast_plus_1m}));
    const bool fmp_host = T::fm_plus();
    Host::release();
    verdict("the client alone on the instance", Client::init(DynClock{}, {.address = client_addr}));
    verdict("FMPEN set by the 1 MHz host, clear once it is released and the client runs alone",
            fmp_host && !T::fm_plus() && !T::host_enabled() && T::client_enabled());
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    const bool alone_half = !T::fm_plus() && T::client_enabled() && !T::host_enabled();
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    const bool alone_full = !T::fm_plus() && T::client_enabled() && !T::host_enabled();
    verdict("the released host's commit wrote nothing: FMPEN clear, the client enabled",
            alone_half && alone_full);
    quiesce();
}

// ---- u, v: the AVR EA's own TWI facts (DS40002443A ch. 27) ---------------------
// Letters only the AVR EA carries (the CTRLA.FMEN bit is the probe): the
// SCL clock its chapter describes with new equations (u), and the facts
// its time base and its errata sheet move (v).
#if defined(TWI_FMEN_bm)

/// The minimum HIGH width on the SCL node under NACK traffic (the in-byte
/// high; the idle bus between attempts is the maximum).
uint16_t measure_high() {
    meter_mode = 1;
    SclLow::init(clock, ChScl{}, TcbClock::div1, false);
    meter_reset();
    nack_traffic(8);
    meter_stop();
    return meter_min;
}

/// u: SCL's low and high times against MBAUD with FMEN and FMPEN off and
/// on. 27.3.2.2.1 gives the period as equation 1 (the DA/DB's 29-2), the
/// low phase as BAUD + 6 in Sm (equation 3.2, where the DA/DB's 29-4 says
/// BAUD + 5) and BAUD + 6 + min(SCLDUTY, BAUD) in Fm/Fm+ (3.1), SCLDUTY
/// defined nowhere; 27.5.1 says FMEN "adjusts the SCL duty cycle" for the
/// host and does nothing under FMPEN. The sweep reads, at each MBAUD, the
/// period (TCB0 frequency meter) and the shortest low and high pulses on
/// PA3 under NACK traffic, in each of the three duties the driver uses.
///
/// THE BOUNDS. A capture of an asynchronous pin event is true within one
/// CLK_PER; each figure is the shortest of some 70 pulses, so it reads
/// the true width or one tick less. The period against equation 1 with
/// the bus's own rise r (read once, at MBAUD 95 in Sm) is therefore +-1.
/// The low phase against the driver's model twi_low_ticks() is read as
/// the model less ONE offset o - the bus's fall and the input path's
/// delay, read once at MBAUD 95 in Sm - so each low is within +-1 of
/// model - o: the model's duty is what is judged, not the bus. Below
/// twi_baud_min() the host makes no regular clock (printed; the
/// verdicts below judge only MBAUD 3 with FMPEN off and 0, 1 with it on,
/// where it makes none at all).
void tu_scl_duty() {
    {
        print(serial, "u the AVR EA's SCL: period, low and high against MBAUD in Sm, Fm (FMEN) "
                      "and Fm+ (FMPEN) (27.3.2.2.1, 27.5.1), NACK traffic on PA3", crlf);
        quiesce();
        ChScl::source(EvPin<Scl>{});
        verdict("host init", host_polled());
        static const uint8_t bauds[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 20, 32, 64, 95};
        constexpr uint8_t nb = sizeof bauds;
        // The reference: MBAUD 95 in Sm gives the bus's rise and offset.
        T::set_baud(95);
        const uint16_t per95 = measure(0);
        const uint16_t lo95 = measure(1);
        const int16_t r = static_cast<int16_t>(per95 - (10u + 2u * 95u));
        const int16_t o = static_cast<int16_t>(twi_low_ticks(95) - lo95);
        print(serial, "  reference at MBAUD 95, Sm: period ", per95, " = 10 + 2 x 95 + r, r = ", r,
              " (the bus's rise); low ", lo95, " = twi_low_ticks - o, o = ", o, crlf);
        // The three duties: Sm (both off), Fm (FMEN), Fm+ (FMPEN; FMEN on as
        // well, to show it does nothing there).
        const I2cSpeed modes[3] = {I2cSpeed::standard_100k, I2cSpeed::fast_400k,
                                   I2cSpeed::fast_plus_1m};
        const char* const names[3] = {"Sm", "Fm (FMEN)", "Fm+ (FMPEN, FMEN on too)"};
        bool period_ok[3] = {true, true, true};
        bool low_ok[3] = {true, true, true};
        bool none_below = true;
        for (uint8_t m = 0; m < 3; ++m) {
            T::fm_plus(m == 2);
            T::fm_duty(m != 0);
            print(serial, "  ", names[m], ": BAUD period low high (model low - o)", crlf);
            for (uint8_t i = 0; i < nb; ++i) {
                const uint8_t b = bauds[i];
                T::set_baud(b);
                const uint16_t per = measure(0);
                const uint16_t lo = measure(1);
                const uint16_t hi = measure_high();
                const int16_t model = static_cast<int16_t>(twi_low_ticks(b, modes[m]) - o);
                print(serial, "    ", b, " ", per, " ", lo, " ", hi, " (", model, ")", crlf);
                if (b < twi_baud_min(modes[m])) {
                    const bool judged = (m != 2 && b == 3) || (m == 2 && b <= 1);
                    if (judged) none_below = none_below && per == 0xFFFFu && lo == 0xFFFFu;
                    continue;
                }
                const int16_t want_per = static_cast<int16_t>(10u + 2u * b) + r;
                if (per == 0xFFFFu || static_cast<int16_t>(per) - want_per > 1 ||
                    want_per - static_cast<int16_t>(per) > 1) {
                    period_ok[m] = false;
                }
                if (lo == 0xFFFFu || static_cast<int16_t>(lo) - model > 1 ||
                    model - static_cast<int16_t>(lo) > 1) {
                    low_ok[m] = false;
                }
            }
        }
        T::fm_duty(false);
        T::fm_plus(false);
        for (uint8_t m = 0; m < 3; ++m) {
            verdict("the period is equation 1 at every MBAUD from twi_baud_min (+-1) in ",
                    names[m], period_ok[m]);
            verdict("the low phase is twi_low_ticks less one offset (+-1) in ", names[m], low_ok[m]);
        }
        verdict("no clock at all at MBAUD 3 with FMPEN off, nor at 0 and 1 with it on",
                none_below);
        quiesce();
    }
}

/// The SDA-hold window: LUT0 high while SCL is low and SDA high (SCL by
/// its pin event on event input A, SDA on LUT0's own IN2 = PA2), its
/// output event into TCB0's pulse-width meter. Under NACK traffic to 0x77
/// (0xEE on the wire, two 1-to-0 data transitions a byte) the SHORTEST
/// such window is SCL's fall to the host's SDA change: the hold.
uint16_t hold_window(TwiSdaHold h) {
    {
        T::sda_hold(h);
        using L = Lut<0>;
        Ccl::disable();
        (void)L::init({.in0 = LutInput::event_a,
                       .in2 = LutInput::pin,
                       .truth = lut_truth([](bool scl, bool, bool sda) { return !scl && sda; })});
        ChScl::source(EvPin<Scl>{});
        L::event_a_on(ChScl{});
        Ccl::enable();
        EventChannel<1>::source(EvLut<0>{});
        meter_mode = 1;
        SclLow::init(clock, EventChannel<1>{}, TcbClock::div1, false);
        meter_reset();
        nack_traffic(16);
        meter_stop();
        Ccl::disable();
        L::EventA::unlisten();
        EventChannel<1>::off();
        return meter_min;
    }
}

/// One time-out leg of letter v, every moment a CLK_PER tick of the
/// stopwatch (TCB1, counting from 0 at the leg's start): the injector's
/// four edges - its START (SDA pulled low with SCL high), SCL pulled low,
/// SDA released, SCL released (the last bus activity) - its return one
/// phase later, and the first poll that saw BUSSTATE Idle (0xFFFF: not
/// within the budget).
struct TimeoutLeg {
    uint16_t start, scl_low, sda_up, last, ret, idle;
};

/// One turn of timeout_leg()'s poll in CLK_PER cycles, read in the release
/// listing (avr64ea48-release, test_avr_twi-1.lst) with the AVRxt column
/// of the instruction set manual: three LDS of 3 cycles (MSTATUS, then
/// the stopwatch's two bytes), andi, cpi, an untaken breq, two ldi, cp,
/// cpc at 1, the taken brcs at 2 - 18. The stopwatch's low byte is read 3
/// cycles after the state, so a reading is late by 3 to 18 + 3 cycles.
constexpr int16_t poll_turn = 18;
constexpr int16_t poll_late = poll_turn + 3;
/// How far the last edge's stamp lags the release it times, in cycles,
/// from the same listing: the release helper's DIRCLR store, then its
/// PINCTRL read-modify-write (LDS 3, ANDI 1, STS 2), its RET (4) and the
/// stopwatch's first LDS (about 2) - 12, give or take 2.
constexpr int16_t release_lag = 12;

/// The budget of a leg: four times the longest time-out timed (200 us of
/// the clock's time base; 16000 ticks, 0.8 ms at 20 MHz), under the
/// 16-bit stopwatch's wrap so a reading never folds over it. A leg runs
/// with interrupts masked, so a leg that fails holds them that long and
/// no longer.
constexpr uint16_t leg_budget = static_cast<uint16_t>(4u * 200u * mhz);
static_assert(static_cast<uint32_t>(leg_budget) >= 4ul * 200ul * mhz && leg_budget < 32768u,
              "the budget must outlast the 200 us setting, within half the wrap");

/// The injector of inject_start_and_leave(), its edges stamped as they
/// are made, then the bus state polled from its return. Each stamp is
/// read right after the pin write it times (the START's and SCL's fall
/// 1..3 cycles after an inline store, the two releases release_lag after
/// theirs, which sit in a called helper); the poll reads the state
/// first and the stopwatch after, so a reading is late by 3..poll_late
/// cycles and never early. Called with interrupts masked.
TimeoutLeg timeout_leg() {
    TimeoutLeg s{};
    Stopwatch::init({.mode = TcbMode::capture, .clock = TcbClock::div1, .compare = 0});
    Stopwatch::count(0);
    inj_sda(true);
    s.start = Stopwatch::count();
    delay_us(clock, inj_us);
    inj_scl(true);
    s.scl_low = Stopwatch::count();
    delay_us(clock, inj_us);
    inj_sda(false);
    s.sda_up = Stopwatch::count();
    delay_us(clock, inj_us);
    inj_scl(false);
    s.last = Stopwatch::count();
    delay_us(clock, inj_us);
    s.ret = Stopwatch::count();
    s.idle = 0xFFFF;
    for (;;) {
        const bool idle = T::bus_state() == TwiBusState::idle;
        const uint16_t t = Stopwatch::count();
        if (idle) {
            s.idle = t;
            break;
        }
        if (t > leg_budget) break;
    }
    Stopwatch::disable();
    return s;
}

/// v: the inactive-bus time-out against CLKCTRL.MCLKTIMEBASE (27.3.3.1:
/// "it is necessary to configure the TIMEBASE bit field"), the SDA hold
/// codes (the DA swaps two of them, DS80000882C 2.14.2; DS80001048D has no
/// TWI item), the PORT.OUT override the DA/DB's errata name (DB 2.15.1,
/// DA 2.14.1; none on this die), and MCTRLB.FLUSH (DB 2.15.2 / DA 2.14.3).
///
/// THE BOUNDS. The time-out: each leg is timeout_leg() above, with the
/// console drained first, interrupts masked for the leg, and every print
/// after the nine legs, so nothing but the injector and the poll runs
/// inside a leg. 27.5.4 returns the bus to Idle once it "is inactive for
/// longer than the TIMEOUT setting": the count runs from the last bus
/// activity, the injector's last edge (SCL released). A reading is taken
/// from that edge, R = Idle's stamp - the last edge's stamp, in CLK_PER
/// ticks; a supervisor "microsecond" is u = MCLKTIMEBASE ticks and a
/// setting of N microseconds is N x u ticks:
///  - the supervisor itself: counting N units from the edge, with a
///    microsecond prescaler that may run free (its first unit 0..u short)
///    and "longer than" read either way (N or N + 1 unit edges), it fires
///    between N u - u and N u + u after the edge, plus the bus's rise and
///    the TWI's input synchronizer, for which the chapter gives no figure:
///    7 ticks allowed (the bus rises in about 150 ns here, twi.md);
///  - the instrument: Idle's stamp is late by 3..poll_late ticks
///    (poll_turn's comment), and the last edge's stamp by release_lag
///    +-2: the release's store sits in a called helper that also writes
///    PINCTRL and returns before the stopwatch is read;
///  - so R lies within [N u - u + 3 - (release_lag + 2), N u + u + 7 +
///    poll_late - (release_lag - 2)];
///  - and the DIFFERENCES between the three settings, which cancel every
///    fixed lag: R(100) - R(50) = 50 u and R(200) - R(100) = 100 u, each
///    within +-(poll_turn + u) ticks (two readings' lateness differ by at
///    most a turn, two first units by at most u).
/// Both are judged at the clock's time base and at half of it. At a time
/// base of 0 - its reset value, which the chapter does not describe and
/// nothing in brio leaves in place (Clock writes it) - the readings are
/// printed, not judged. The SDA
/// hold: the window from SCL's fall to the host's
/// SDA change, each the shortest of some 30 and true within a tick (one
/// tick, 50 ns, each side); table 35-21 gives 300..900 ns for code 3 and
/// nothing for codes 1 and 2, which are judged by their order alone.
void tv_ea_facts() {
    {
        print(serial, "v the AVR EA: the time-out on MCLKTIMEBASE, the SDA hold codes, the "
                      "OUT override, FLUSH", crlf);
        quiesce();
        verdict("the injector's pins really are the host's own bus node", node_tied(true));
        verdict("host init", host_polled());
        verdict("client init", client_polled());
        const uint8_t tb_clock = ClockTimebase::read();
        print(serial, "  MCLKTIMEBASE as the clock wrote it: ", tb_clock, crlf);
        verdict("the clock wrote MCLKTIMEBASE = ceil(CLK_PER / 1 MHz)",
                tb_clock == clock_timebase_for(SysClock::hz));
        // 1. The time-out at three time bases: the clock's, half of it, 0 -
        // nine legs on a drained console, each with interrupts masked,
        // printed after the last.
        const uint8_t tbs[3] = {tb_clock, static_cast<uint8_t>(tb_clock / 2u), 0};
        const TwiTimeout tos[3] = {TwiTimeout::us50, TwiTimeout::us100, TwiTimeout::us200};
        const uint16_t nominal[3] = {50, 100, 200};
        TimeoutLeg legs[3][3];
        if (!console_drain()) {
            verdict("the console drained before the timed legs", false);
            quiesce();
            return;
        }
        for (uint8_t k = 0; k < 3; ++k) {
            ClockTimebase::write(tbs[k]);
            for (uint8_t i = 0; i < 3; ++i) {
                T::timeout(tos[i]);
                {
                    P::CriticalSection cs;
                    legs[k][i] = timeout_leg();
                }
                T::timeout(TwiTimeout::disabled);
                inject_stop();
                T::force_idle();
            }
        }
        ClockTimebase::write(tb_clock);
        bool full_diff = true, full_abs = true, half_diff = true, half_abs = true;
        // Every figure below fits 16 bits: a stamp is under leg_budget,
        // which `came` checks first, and a setting is at most 200 x 20
        // ticks; the differences are taken between two such readings.
        for (uint8_t k = 0; k < 3; ++k) {
            const TimeoutLeg* l = legs[k];
            const int16_t u = tbs[k];                      // ticks a supervisor microsecond
            print(serial, "  TIMEBASE ", tbs[k], ", injector edges at ", l[0].start, " / ",
                  l[0].scl_low, " / ", l[0].sda_up, " / ", l[0].last, ", return ", l[0].ret,
                  " ticks; 50/100/200 us:", crlf);
            int16_t r[3] = {0, 0, 0};
            bool all_came = true;
            for (uint8_t i = 0; i < 3; ++i) {
                const bool came = l[i].idle != 0xFFFFu;
                all_came = all_came && came;
                if (!came) {
                    print(serial, "    Idle never within the budget", crlf);
                    if (k == 0) full_abs = false;
                    else if (k == 1) half_abs = false;
                    continue;
                }
                r[i] = static_cast<int16_t>(l[i].idle - l[i].last);
                const int16_t nu = static_cast<int16_t>(nominal[i] * static_cast<uint16_t>(u));
                print(serial, "    Idle ", r[i], " ticks after the last edge (the setting ", nu,
                      "), ", static_cast<int16_t>(l[i].idle - l[i].ret), " after the return",
                      crlf);
                if (k == 2) continue;
                const bool in = r[i] >= nu - u + 3 - (release_lag + 2) &&
                                r[i] <= nu + u + 7 + poll_late - (release_lag - 2);
                if (k == 0) full_abs = full_abs && in;
                else half_abs = half_abs && in;
            }
            if (k == 2) continue;
            const int16_t d1 = static_cast<int16_t>(r[1] - r[0]);
            const int16_t d2 = static_cast<int16_t>(r[2] - r[1]);
            const int16_t slack = static_cast<int16_t>(poll_turn + u);
            const bool diff = all_came && d1 >= 50 * u - slack && d1 <= 50 * u + slack &&
                              d2 >= 100 * u - slack && d2 <= 100 * u + slack;
            print(serial, "    differences ", d1, " and ", d2, " ticks (want ", 50 * u, " and ",
                  100 * u, ", +-", slack, ")", crlf);
            if (k == 0) full_diff = diff;
            else half_diff = diff;
        }
        verdict("with the clock's time base each setting is counted from the last bus "
                "activity (27.5.4: 'inactive for longer than')", full_abs);
        verdict("and the settings differ by 50 and 100 us of it (+- one poll turn and one unit)",
                full_diff);
        verdict("with half of it each is its halved setting from the last activity: the "
                "supervisor counts MCLKTIMEBASE clocks a microsecond", half_abs);
        verdict("and the differences are halved too", half_diff);
        // 2. The SDA hold codes, read as the window from SCL's fall.
        const TwiSdaHold holds[4] = {TwiSdaHold::off, TwiSdaHold::ns50, TwiSdaHold::ns300,
                                     TwiSdaHold::ns500};
        uint16_t w[4];
        for (uint8_t k = 0; k < 4; ++k) {
            w[k] = hold_window(holds[k]);
        }
        T::sda_hold(TwiSdaHold::off);
        const uint16_t mhz16 = static_cast<uint16_t>(mhz);
        print(serial, "  SDA-hold window (CLK_PER ticks), codes 0..3: ", w[0], " ", w[1], " ",
              w[2], " ", w[3], "; codes 1..3 add ", static_cast<int16_t>(w[1] - w[0]) * 1000 / mhz16,
              " / ", static_cast<int16_t>(w[2] - w[0]) * 1000 / mhz16, " / ",
              static_cast<int16_t>(w[3] - w[0]) * 1000 / mhz16, " ns", crlf);
        verdict("the window was measured at every code", w[0] != 0xFFFFu && w[1] != 0xFFFFu &&
                                                              w[2] != 0xFFFFu && w[3] != 0xFFFFu);
        verdict("the codes are in their own order, short to long (no swap: code 1 the "
                "shortest added hold)", w[0] <= w[1] && w[1] < w[2] && w[2] < w[3]);
        // Each window is read to a tick, so a difference of two carries two.
        verdict("code 1 adds at most two ticks (its 50 ns, a tick in each window)",
                w[1] - w[0] <= 2u);
        verdict("code 3 adds 300..900 ns (table 35-21; a tick in each window)",
                w[3] > w[0] &&
                    static_cast<uint32_t>(w[3] - w[0] + 2u) * 1000u >= 300ul * mhz16 &&
                    static_cast<uint32_t>(w[3] - w[0]) * 1000u <= 900ul * mhz16 + 2000u);
        // 3. PORT.OUT = 1 on both pins under the enabled TWI.
        Sda::set();
        Scl::set();
        for (uint8_t i = 0; i < 2; ++i) tx_buf[i] = static_cast<uint8_t>(0x6A + i);
        const uint8_t st = run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}});
        const bool out_ok = st == i2c_ok && cl_rx_n == 2 && cl_rx[0] == 0x6A && cl_rx[1] == 0x6B;
        Sda::clear();
        Scl::clear();
        // Printed, not judged: whether an erratum the AVR EA's errata do not
        // list shows on a die is that die's business, and the driver clears
        // PORT.OUT at init either way.
        print(serial, "  with PORT.OUT = 1 on PA2/PA3 under the TWI: status ", st, ", client got ",
              cl_rx_n, out_ok ? " (a write completes: no twin of DB 2.15.1 / DA 2.14.1 here)"
                              : " (the bus held: a twin of DB 2.15.1 / DA 2.14.1 here)", crlf);
        // 4. FLUSH strobed a thousand times on an idle host.
        uint16_t not_idle = 0;
        for (uint16_t i = 0; i < 1000; ++i) {
            TWI0.MCTRLB = TWI_FLUSH_bm;
            if (T::bus_state() != TwiBusState::idle) {
                ++not_idle;
                T::force_idle();
            }
        }
        const uint8_t st2 = run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}});
        // Printed, not judged, for the same reason: the driver recovers with
        // an ENABLE cycle, never FLUSH, whatever a die does with it. What a
        // correct program relies on - the bus usable afterwards - is judged.
        print(serial, "  1000 FLUSH strobes: BUSSTATE left not Idle after ", not_idle,
              "; a write after them: status ", st2, crlf);
        verdict("and the bus works after them", st2 == i2c_ok);
        quiesce();
    }
}
#endif

// ==== TWO BOARDS (k..t): the far board runs twi_peer ==========================

/// Is `label` (an Ident's NUL-padded USERROW label) this board's own id?
bool same_board(const char* label, std::string_view mine) {
    uint8_t n = 0;
    while (n < 8 && label[n] != 0) ++n;
    if (n != mine.size()) return false;
    for (uint8_t i = 0; i < n; ++i) {
        if (label[i] != mine[i]) return false;
    }
    return true;
}
//
// The command channel is the bus itself: a WRITE tenure to
// twilink::command_addr carries one command frame, a READ tenure of
// twilink::response_bytes collects the answer. Ack before act - the peer
// prepares its acknowledgement and enters the commanded action only when
// that read has completed, so the DUT knows it is armed before it puts a
// measured edge on the wire.

using twilink::Op;

void wait_ms(uint16_t ms) { delay_us(clock, static_cast<uint32_t>(ms) * 1000u); }

/// The path twi_link_client.hpp drives the command channel over: one
/// tenure is one run_request() of the polled host (the vectors silent),
/// a failed attempt is followed by the engine's recover() - an ENABLE
/// cycle that keeps the baud the letter set, a committed one included - and
/// the client's waits are fixed delays on this clock.
struct LinkPort {
    static uint8_t tenure(uint8_t addr, const uint8_t* tx, uint8_t tx_len, uint8_t* rx,
                          uint8_t rx_len) {
        return run_request<Client>(
            {addr, lend<Lease::reply>(tx), tx_len, lend<Lease::reply>(rx), rx_len, {}});
    }
    static void ready() { Host::recover(); }
    /// A wait of at least `ms`: the delay verb on the board's static rate,
    /// so under letter s's halved DynamicClock it lasts twice as long -
    /// every wait here is a floor (the peer's recovery, the arm margin),
    /// never a deadline, so a longer one is still right.
    static void wait_ms(uint32_t ms) { delay_us(clock, ms * 1000ul); }
};
/// The shared choreography: three attempts with the peer's 400 ms
/// recovery bound between them, twi_link.hpp's arm margin after an
/// acknowledged command, the report asked up to four times.
using Link = TwiLinkClient<LinkPort>;

/// Letter k's raw frames (a corrupted one, a truncated one) and the
/// answer a raw exchange decodes into.
uint8_t link_tx[twilink::max_payload + 4];
twilink::Frame link_ans{};

/// One command: the frame out, the answer back. RAW - no retry, no
/// verdict on what came back (test k needs the nak as an answer).
bool link_once(Op op, const uint8_t* p, uint8_t len) {
    if (!Link::send_frame(op, p, len)) return false;
    wait_ms(2);
    return Link::recv_frame(link_ans);
}

/// A command that must be acknowledged (twi_link_client.hpp's command()).
bool link_cmd(Op op, const uint8_t* p = nullptr, uint8_t len = 0) {
    return Link::command(op, p, len);
}

/// Command an action; the arm margin is the client's.
bool peer_action(Op op, const twilink::Params& a) { return Link::act(op, a); }

/// What the peer saw: the ack, then the data frame with a second read.
bool peer_report(twilink::Report& out) { return Link::report(out); }

void print_report(const twilink::Report& r) {
    print(serial, "    peer: op=", hex(r.op), " count=", r.count, " (rx ", r.aux0,
          " tx ", r.aux1, ") hits=", r.addr_hits, " stops=", r.stops, " flags=",
          hex(r.flags), " sum=", hex(r.sum), " first=", hex(r.first), " lastaddr=",
          hex(r.last_addr), " SSTATUS=", hex(r.sstatus), " MSTATUS=", hex(r.mstatus),
          " ms=", r.ms, crlf);
}

/// The peer back in command mode after an action that ended early.
void peer_settle() { wait_ms(12); }

/// The two-board standing configuration: this board's host, polled, at
/// 100 kHz, with the command channel proven alive.
bool link_up() {
    if (!host_polled()) return false;
    return link_cmd(Op::ping);
}

/// Which implementation the peer is: Ident::version's high byte
/// (twi_link.hpp), 0 when ident does not come back. A few verdicts of this
/// half are facts about an AVR128DB peer (a raw register bit of its
/// report, its held START released by a bit-banged STOP): drawn against
/// that peer, read the peer's own way or SKIPPED, with the reason, against
/// another.
uint8_t peer_kind() {
    twilink::Ident id{};
    return Link::ident(id) ? twilink::peer_kind(id.version) : 0u;
}

/// The client's RXACK in the peer's own SSTATUS, which a Report carries
/// raw: the AVR TWI's SSTATUS.RXACK, or the SAM C21 SERCOM's
/// I2CS STATUS.RXNACK - bit 2 (DS60001479M, the client's STATUS register).
uint8_t peer_rxack_bit(uint8_t kind) {
    return kind == twilink::peer_samc21 ? 0x04u : static_cast<uint8_t>(TWI_RXACK_bm);
}

// ---- k: bring-up over the wire -----------------------------------------------

void tk_bringup() {
    print(serial, "k the command channel: ping, ident, a corrupted frame, a truncated "
                  "one, and the retry", crlf);
    quiesce();
    verdict("host init", host_polled());
    verdict("the peer answers a ping", link_cmd(Op::ping));

    verdict("ident acknowledged", link_cmd(Op::ident));
    wait_ms(2);
    const bool got = Link::recv_frame(link_ans) && link_ans.op == Op::ident_data &&
                     link_ans.len == twilink::ident_size;
    twilink::Ident d{};
    if (got) d = twilink::get_ident(link_ans.data);
    print(serial, "  peer ident: label=", d.label[0], d.label[1], d.label[2], d.label[3],
          d.label[4], d.label[5], " xtal=", d.xtal, " sanity=", hex(d.sanity),
          " fw=", hex(d.version), crlf);
    verdict("the ident frame came back", got);
    verdict("its sanity byte says twi_peer", d.sanity == twilink::ident_sanity);
    // A SECOND CHIP, not a name: the peer's label is a USERROW id like
    // this board's own, and what the two-board half needs of it is
    // only that it is NOT this board. Which board sits where is the
    // manifest's business, never the firmware's.
    verdict("the peer names a board, and not this one",
            got && d.label[0] != 0 && !same_board(d.label, board_id()));
    // The peer's crystal is its board's fact, not the bus's: no verdict
    // rests on it (letter l judges the peer's commanded holds within a
    // fifth, wider than an internal oscillator's few per cent; l and r
    // print its turnaround), so a peer that runs none is said, not failed.
    if (got && d.xtal != 1) {
        bench.skip("the peer's crystal: it reports none, so its turnaround is its internal "
                   "oscillator's");
    }

    // A frame whose checksum does not match must be NAKed by op, and the
    // channel must be usable straight afterwards.
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof link_tx) link_tx[n++] = b;
        },
        Op::ping, nullptr, 0);
    link_tx[n - 1] ^= 0xFFu;                  // the checksum, ruined
    bool naked = false;
    if (run_request<Client>({twilink::command_addr, lend<Lease::reply>(link_tx), n, {}, 0, {}}) == i2c_ok) {
        wait_ms(2);
        naked = Link::recv_frame(link_ans) && link_ans.op == Op::nak && link_ans.len >= 1 &&
                link_ans.data[0] == twilink::byte_of(Op::ping);
    }
    verdict("a corrupted frame is NAKed, naming the op it claimed", naked);
    verdict("and the channel still works", link_cmd(Op::ping));

    // Half a frame, then a STOP: the peer resets its decoder at every
    // address packet, so the next command cannot be eaten by it.
    link_tx[0] = 0xC3;
    link_tx[1] = twilink::byte_of(Op::ping);
    link_tx[2] = 0;
    const uint8_t st = run_request<Client>({twilink::command_addr, lend<Lease::reply>(link_tx), 3,
                                            {}, 0, {}});
    verdict("a truncated frame is accepted on the wire", st == i2c_ok);
    verdict("and does not wedge the channel: the next ping is answered",
            link_cmd(Op::ping));

    // An op the peer does not have: NAKed by name, not obeyed.
    uint8_t p[1] = {0};
    const bool answered = link_once(static_cast<Op>(0x7Eu), p, 1);
    verdict("an unknown op is NAKed by name, never acknowledged",
            answered && link_ans.op == Op::nak && link_ans.len >= 1 &&
            link_ans.data[0] == 0x7Eu);
    verdict("and the channel is alive after it", link_cmd(Op::ping));

    quiesce();
}

// ---- l: clock stretching by a foreign client ---------------------------------

struct Stretch {
    uint32_t ticks = 0;      ///< the whole tenure, CLK_PER ticks
    uint16_t low_max = 0;    ///< the longest SCL low, CLK_PER ticks
    uint16_t low_min = 0;
    uint8_t status = 0xFE;
    bool clkhold = false;    ///< the HOST held the clock while its own flag stood
    bool owner = false;
};

constexpr uint8_t stretch_bytes = 6;

Stretch stretch_round(uint16_t hold_us) {
    Stretch res{};
    twilink::Params a{};
    a.count = stretch_bytes;
    a.ms = 400;
    a.addr = twilink::command_addr;
    a.hold_us = hold_us;
    a.flags = twilink::flag_stop_interrupt;
    if (!peer_action(Op::serve, a)) return res;

    for (uint8_t i = 0; i < stretch_bytes; ++i) tx_buf[i] = static_cast<uint8_t>(0x50 + i);
    meter_mode = 1;
    SclLow::init(clock, ChScl{}, TcbClock::div1, true);
    meter_reset();
    Watch::reset();
    Host::start({twilink::command_addr, lend<Lease::reply>(tx_buf), stretch_bytes, {}, 0, {}});
    // 100 ms against the longest tenure, six bytes held 1 ms each; a
    // tenure that never ends is reported 0xFE, never as its engine's
    // status (valid only once isr() said the tenure is over).
    const bool ended = brio::wait_ticks<P>(
        [&] {
            const uint8_t s = T::host_status();
            if (s & (TWI_RIF_bm | TWI_WIF_bm)) {
                if (s & TWI_CLKHOLD_bm) res.clkhold = true;
                if ((s & TWI_BUSSTATE_gm) == TWI_BUSSTATE_OWNER_gc) res.owner = true;
            }
            return (s & host_flags) != 0u && Host::isr();
        },
        brio::ticks_from_ms<P>(100));
    res.ticks = Watch::read();
    meter_stop();
    res.low_max = meter_max;
    res.low_min = meter_min;
    res.status = ended ? Host::status() : uint8_t{0xFE};
    peer_settle();
    return res;
}

void tl_stretch() {
    print(serial, "l clock stretching: the peer holds DIF for a commanded time per "
                  "byte, and the wire shows it", crlf);
    quiesce();
    verdict("link up", link_up());
    ChScl::source(EvPin<Scl>{});
    Watch::init(TcbClock::div1, ChCarry{}, ChSnap{});

    const uint16_t tiers[4] = {0, 100, 1000, 0};
    const char* names[4] = {"no hold", "100 us/byte", "1 ms/byte", "no hold again"};
    Stretch r[4];
    for (uint8_t i = 0; i < 4; ++i) {
        r[i] = stretch_round(tiers[i]);
        print(serial, "  ", names[i], ": ", r[i].ticks, " ticks = ", r[i].ticks / mhz,
              " us for ", stretch_bytes, " bytes; SCL low min ", r[i].low_min,
              " max ", r[i].low_max, " ticks (", r[i].low_max / mhz,
              " us); status ", r[i].status, crlf);
        verdict("the stretched write still lands exactly ", names[i],
                r[i].status == i2c_ok);
    }

    // The elongation is the peer's hold times the number of data bytes:
    // the address packet is answered from APIF, which this action does
    // not hold.
    const uint32_t base = r[0].ticks;
    for (uint8_t i = 1; i <= 2; ++i) {
        const uint32_t want = static_cast<uint32_t>(tiers[i]) * stretch_bytes * mhz;
        const uint32_t got = r[i].ticks > base ? r[i].ticks - base : 0;
        print(serial, "  elongation at ", names[i], ": ", got, " ticks, model ", want,
              " (", stretch_bytes, " bytes x ", tiers[i], " us)", crlf);
        // The peer times its hold on its own core clock; the SAM C21 peer
        // runs on OSC48M, within 5 % (DS60001479M table 45-57, standard
        // calibration) - the widest of the peers. Each held byte also ends
        // up to a few microseconds late (the spin's last turn, a SysTick
        // handler): 5 us a byte. A byte more or less held is a sixth of the
        // model, outside either bound.
        verdict("the tenure grows by count x hold ", names[i],
                got > want - want / 20u &&
                    got < want + want / 20u + static_cast<uint32_t>(stretch_bytes) * 5u * mhz);
        verdict("and the longest SCL low is that hold, not the divider's ", names[i],
                r[i].low_max > static_cast<uint16_t>(static_cast<uint32_t>(tiers[i]) * mhz * 19u / 20u));
    }

    verdict("the HOST holds the clock while its own flag stands (CLKHOLD)",
            r[0].clkhold && r[2].clkhold);
    verdict("the bus reads Owner throughout", r[0].owner && r[2].owner);
    print(serial, "  the peer's own software turnaround, unstretched: SCL low up to ",
          r[0].low_max, " ticks = ", r[0].low_max * 1000ul / mhz, " ns (the register's "
          "own low time is ", twi_low_ticks(T::baud()), " ticks)", crlf);
    verdict("an unstretched exchange right after the 1 ms one is back to nominal",
            r[3].low_max < r[2].low_max / 4u && r[3].ticks < base * 2u);

    twilink::Report rep{};
    if (peer_report(rep)) print_report(rep);
    verdict("the peer took all six bytes", rep.aux0 == stretch_bytes);
    quiesce();
}

// ---- m: NACK injection -------------------------------------------------------

void tm_nacks() {
    print(serial, "m the two NACKs a host can meet, injected by a board that is alive "
                  "and listening", crlf);
    quiesce();
    verdict("link up", link_up());

    // (1) ADDRESS NACK: the peer parks its client where nobody sends.
    twilink::Params a{};
    a.ms = 250;
    a.flags = twilink::flag_deaf | twilink::flag_stop_interrupt;
    verdict("the peer commanded deaf (its address parked elsewhere)",
            peer_action(Op::serve, a));
    last_mstatus = 0;
    uint8_t st = run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}});
    print(serial, "  a write to a deaf board: engine says ", st, " (i2c_nack_addr = ",
          i2c_nack_addr, "), MSTATUS at the failure = ", hex(last_mstatus), " on host flag ",
          last_events, crlf);
    verdict("the engine reports nack_addr", st == i2c_nack_addr);
    verdict("MSTATUS shows WIF with RXACK on the first host flag, the address's: nobody "
            "acknowledged it",
            last_events == 1u && (last_mstatus & TWI_WIF_bm) && (last_mstatus & TWI_RXACK_bm));
    wait_ms(280);
    twilink::Report rep{};
    if (peer_report(rep)) print_report(rep);
    verdict("the peer matched nothing at all while it was deaf", rep.addr_hits == 0);
    verdict("and it is answering its own address again", link_cmd(Op::ping));

    // (2) DATA NACK at a commanded byte.
    const uint8_t nack_at = 3;
    a = twilink::Params{};
    a.ms = 300;
    a.addr = twilink::command_addr;
    a.count = nack_at;
    a.nack_at = nack_at;
    a.flags = twilink::flag_stop_interrupt;
    verdict("the peer armed to NACK its third byte", peer_action(Op::serve, a));
    for (uint8_t i = 0; i < 6; ++i) tx_buf[i] = static_cast<uint8_t>(0x91 + i);
    last_mstatus = 0;
    st = run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 6, {}, 0, {}});
    print(serial, "  a six-byte write into that: engine says ", st, " (i2c_nack_data = ",
          i2c_nack_data, "), MSTATUS = ", hex(last_mstatus), " on host flag ", last_events,
          crlf);
    verdict("the engine reports nack_data", st == i2c_nack_data);
    // The address and two data bytes were acknowledged, so the NACK is
    // the fourth host flag's: the third data byte's, not the address's.
    verdict("MSTATUS shows RXACK on a DATA byte, not on the address (WIF with RXACK on "
            "host flag 4: the address and two bytes acknowledged before it)",
            last_events == nack_at + 1u && (last_mstatus & TWI_WIF_bm) &&
                (last_mstatus & TWI_RXACK_bm));
    peer_settle();
    if (peer_report(rep)) print_report(rep);
    verdict("the peer accepted exactly the three bytes it acknowledged",
            rep.aux0 == nack_at);
    verdict("and says it NACKed on purpose", (rep.flags & twilink::report_nacked) != 0);
    verdict("the bytes it kept are the ones that were sent",
            rep.first == 0x91 &&
            rep.sum == static_cast<uint16_t>(0x91 + 0x92 + 0x93));

    // (3) The host's own closing NACK, seen from the client side.
    a = twilink::Params{};
    a.ms = 300;
    a.addr = twilink::command_addr;
    a.count = 4;
    a.seed = 0x64;
    a.flags = twilink::flag_stop_interrupt;
    verdict("the peer armed to serve four bytes", peer_action(Op::serve, a));
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
    st = run_request<Client>({twilink::command_addr, {}, 0, lend<Lease::reply>(rx_buf), 4, {}});
    bool exact = st == i2c_ok;
    for (uint8_t i = 0; i < 4; ++i) exact = exact && rx_buf[i] == static_cast<uint8_t>(0x64 + i);
    verdict("four bytes read back exactly from the peer", exact);
    peer_settle();
    if (peer_report(rep)) print_report(rep);
    const uint8_t rxack = peer_rxack_bit(peer_kind());
    print(serial, "  the peer's SSTATUS at the host's closing NACK = ",
          hex(rep.mstatus), " (RXACK = ", (rep.mstatus & rxack) ? 1 : 0, ")", crlf);
    verdict("the client saw the host's closing NACK as RXACK",
            (rep.mstatus & rxack) != 0);

    quiesce();
}

// ---- n: multi-host arbitration -----------------------------------------------
//
// A software rendezvous cannot put two STARTs on a bus inside the hundred
// nanoseconds a genuine race needs. The hardware could: a host told to start
// while the bus is BUSY holds its START and releases it by itself the moment
// the bus goes Idle (29.3.2.2.3), and two hosts armed behind one injected
// Busy would leave on its STOP together. But this host no longer holds a
// START: start() reads BUSSTATE first and answers a bus Busy with another
// owner i2c_bus_busy, nothing written (util/i2c_bus.hpp), because a held START
// is answered by nothing but the bus timeout when the foreign tenure never
// ends cleanly (letter w). So the race between two of these hosts is not
// stageable through start(); what this letter judges is that refusal against
// the injector's foreign tenure, the peer's own START held behind it by its
// resource (twi_peer's arb), and that the peer's tenure then completes alone.
// The live race of two hosts behind a real STOP is staged from the SAM C21's
// side (test_samc_i2c o), where the later START reads the bus Busy.

void tn_arbitration() {
    print(serial, "n multi-host arbitration: a START into a foreign tenure refused, the peer's "
                  "held START alone on the injected STOP", crlf);
    quiesce();
    verdict("link up", link_up());
    if (const uint8_t kind = peer_kind(); kind != twilink::peer_avrxt) {
        // The peer's half is a START held by its resource behind a bit-banged
        // Busy and released by the injected STOP. A SAM C21's held START does
        // not fire when a phantom hold releases (docs/samc21/i2c.md, its
        // letter g), so against it there is nothing to stage here.
        print(serial, "  the peer is of kind ", kind, crlf);
        bench.skip("the peer does not fire a START held behind a phantom hold - the race "
                   "is test_samc_i2c's letter o there");
        quiesce();
        return;
    }
    verdict("this board's client joins its host (combined)",
            client_polled(twilink::dut_addr));
    twilink::Params a{};
    a.ms = 600;
    a.addr = twilink::low_addr;
    a.target = twilink::dut_addr;
    a.count = 4;
    a.seed = 0x40;
    a.flags = twilink::flag_stop_interrupt;
    a.aux16 = 0;
    verdict("the peer accepted the arbitration command", peer_action(Op::arb, a));
    cl_reset();
    inject_start_and_byte();               // the bus is Busy for BOTH boards
    inj_scl(true);                         // its clock held low: a tenure, not a wedge
    const bool busy = T::bus_state() == TwiBusState::busy;
    for (uint8_t i = 0; i < 5; ++i) tx_buf[i] = static_cast<uint8_t>(0xD0 + i);
    const bool refused = Host::start({twilink::low_addr, lend<Lease::reply>(tx_buf), 5, {}, 0, {}});
    const uint8_t st = Host::status();
    delay_us(clock, 250);                  // the peer arms into the same Busy bus
    inject_stop();                         // its held START goes out alone
    serve_client_for<Client, 20>();
    twilink::Report rep{};
    const bool got = peer_report(rep);
    print(serial, "  a START into the injected Busy: ", refused ? "answered in start() " : "ON THE WIRE ", st,
          " (i2c_bus_busy = ", i2c_bus_busy, "); this board's client took ", cl_rx_n, " (", hex(cl_rx[0]),
          ") | the peer: flags ", hex(rep.flags), " hits ", rep.addr_hits, crlf);
    verdict("the stage: the injector's START and byte leave the bus Busy", busy);
    verdict("A START INTO A FOREIGN TENURE IS REFUSED: i2c_bus_busy inside start(), nothing written",
            refused && st == i2c_bus_busy);
    verdict("the peer's held START went out alone on the injected STOP: its four bytes reached this "
            "board's client, its host completed, nothing of this board's write reached the peer",
            cl_rx_n == 4 && cl_rx[0] == 0x40 && cl_addr_hits == 1 && got &&
                (rep.flags & twilink::report_host_ok) != 0 && (rep.flags & twilink::report_arblost) == 0 &&
                rep.addr_hits == 0);
    peer_settle();
    quiesce();
}

// ---- o: the client collision, case S4 ----------------------------------------

/// The peer's `coll` deadline, waited out before every report: a client
/// that collides drops out of the tenure (the SAM C21's does) and never
/// reaches its count, so only the deadline ends its action.
constexpr uint16_t coll_ms = 100;

void to_collision() {
    print(serial, "o case S4: two clients on ONE address, one host reading - the wire is "
                  "the AND of the two answers", crlf);
    quiesce();
    verdict("link up", link_up());
    verdict("this board's client takes the shared address",
            client_polled(twilink::shared_addr));
    cl_fixed_tx = true;

    // The client whose byte has a HIGH bit where the other's is low
    // cannot drive it: that one collides, the other does not.
    const uint8_t mine[2] = {0xFF, 0x55};
    const uint8_t theirs[2] = {0x55, 0xFF};
    for (uint8_t round = 0; round < 2; ++round) {
        cl_tx_seed = mine[round];
        T::clear_client_flags(TWI_COLL_bm);
        twilink::Params a{};
        a.ms = coll_ms;
        a.addr = twilink::shared_addr;
        a.seed = theirs[round];
        a.count = 4;
        a.flags = twilink::flag_stop_interrupt;
        verdict("the peer's client joined the shared address", peer_action(Op::coll, a));

        for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
        const uint8_t st = run_request<Client>({twilink::shared_addr, {}, 0,
                                                lend<Lease::reply>(rx_buf), 4, {}});
        const bool a_coll = T::collision();
        const uint16_t served = cl_sent;
        const uint16_t a_hits = cl_addr_hits;   // the report command resets these
        twilink::Report rep{};
        wait_ms(coll_ms + 10u);   // a client that collided may never reach its count
        const bool got = peer_report(rep);
        const bool b_coll = got && (rep.flags & twilink::report_coll) != 0;
        print(serial, "  A serves ", hex(mine[round]), ", B serves ", hex(theirs[round]),
              ": host read ", hex(rx_buf[0]), " ", hex(rx_buf[1]), " ", hex(rx_buf[2]),
              " ", hex(rx_buf[3]), " (status ", st, "); A COLL=", a_coll ? 1 : 0,
              " matched ", a_hits, " served ", served, " | B COLL=", b_coll ? 1 : 0,
              " matched ", rep.addr_hits, " served ", rep.aux1, crlf);
        verdict("both clients acknowledged the address", st == i2c_ok && a_hits == 1 &&
                got && rep.addr_hits >= 1);
        verdict("the host read the wired-AND of the two answers",
                rx_buf[0] == static_cast<uint8_t>(mine[round] & theirs[round]));
        if (mine[round] == 0xFF) {
            verdict("A raised COLL: it could not put a high bit against B's low", a_coll);
            verdict("B did not: every bit it sent survived", !b_coll);
        } else {
            verdict("B raised COLL: it could not put a high bit against A's low", b_coll);
            verdict("A did not: every bit it sent survived", !a_coll);
        }
    }

    // COLL clears on any Start condition (29.5.12) - so a collision that
    // is not read before the next START is gone.
    cl_tx_seed = 0xFF;
    T::clear_client_flags(TWI_COLL_bm);
    twilink::Params a{};
    a.ms = coll_ms;
    a.addr = twilink::shared_addr;
    a.seed = 0x55;
    a.count = 4;
    a.flags = twilink::flag_stop_interrupt;
    verdict("one more collision armed", peer_action(Op::coll, a));
    (void)run_request<Client>({twilink::shared_addr, {}, 0, lend<Lease::reply>(rx_buf), 4, {}});
    const bool coll_now = T::collision();
    (void)run_request<Client>({twilink::shared_addr, {}, 0, lend<Lease::reply>(rx_buf), 2, {}});
    const bool coll_after = T::collision();
    print(serial, "  COLL after the colliding read = ", coll_now ? 1 : 0,
          ", after the NEXT Start condition = ", coll_after ? 1 : 0, crlf);
    verdict("COLL stood after the collision", coll_now);
    verdict("and cleared itself on the next Start condition", !coll_after);
    wait_ms(coll_ms + 10u);
    quiesce();
}

// ---- p: bus recovery, the WIRE and not the peripheral -------------------------

void tp_recovery() {
    print(serial, "p unstick(): nine clocks and a STOP against a client that is really "
                  "holding SDA down", crlf);
    quiesce();
    verdict("link up", link_up());

    // The negative arm first: what the remedy costs on a healthy bus.
    const uint8_t healthy = T::unstick();
    print(serial, "  unstick() on a healthy idle bus returned ", healthy,
          " pulses (SDA was already high)", crlf);
    verdict("unstick() on a healthy bus needs no pulse at all", healthy == 0);
    verdict("it leaves the bus Idle", T::bus_state() == TwiBusState::idle);
    verdict("and the channel still works after it", link_cmd(Op::ping));

    // The stuck arm: the peer holds SDA low from PORT and lets go after
    // a commanded number of SCL falling edges - which is exactly what a
    // client interrupted mid-byte does, and what makes the pulse count a
    // measurement rather than a hope.
    const uint8_t release_after = 4;
    twilink::Params a{};
    a.ms = 500;
    a.aux8 = release_after;
    verdict("the peer commanded to hold SDA low", peer_action(Op::hold_sda, a));
    wait_ms(2);
    const bool sda_low = !Sda::read();
    const bool scl_high = Scl::read();
    const TwiBusState held_state = T::bus_state();
    print(serial, "  with the peer holding: SDA reads ", sda_low ? 0 : 1, ", SCL reads ",
          scl_high ? 1 : 0, ", BUSSTATE ", static_cast<uint8_t>(held_state),
          " (1 Idle, 3 Busy)", crlf);
    verdict("SDA is held low while SCL is free", sda_low && scl_high);
    // The peer takes SDA after this board's STOP (twi_link.hpp's ack
    // before act; the samc21 peer waits for that STOP), so the fall lands
    // on an Idle bus with SCL high: a Start condition to the bus state
    // machine (figure 29-4).
    verdict("the falling SDA on the idle bus reads as a Start: BUSSTATE Busy",
            held_state == TwiBusState::busy);

    // A host cannot even produce a START on that bus.
    T::clear_host_flags(TWI_WIF_bm | TWI_RIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm);
    T::address_write(twilink::command_addr);
    bool went_out = false;
    for (uint16_t i = 0; i < 2000; ++i) {
        delay_us(clock, 1);
        if (T::write_flag()) { went_out = true; break; }
    }
    print(serial, "  a host told to start on it: MSTATUS=", hex(T::host_status()),
          " after 2 ms, WIF=", went_out ? 1 : 0, crlf);
    verdict("the address never goes out while SDA is held", !went_out);

    // THE TASK ON THE SAME BUS (util/i2c_bus.hpp): start() reads BUSSTATE and
    // the pads before it writes MADDR. Busy under the hold - and a START of the
    // resource's own parked in it - the request is answered i2c_bus_busy; after
    // recover()'s ENABLE cycle and forced Idle over the line still held, the
    // pads read low and the answer is i2c_line_held. Neither writes MADDR, so
    // the falls the peer releases on below stay unstick()'s.
    const bool busy_sync = Host::start({twilink::command_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    const uint8_t busy_st = Host::status();
    Host::recover();
    const TwiBusState rec_state = T::bus_state();
    const bool held_sync = Host::start({twilink::command_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    const uint8_t held_st = Host::status();
    print(serial, "  the task into it: ", busy_st, " (i2c_bus_busy = ", i2c_bus_busy, "); after recover() (BUSSTATE ",
          static_cast<uint8_t>(rec_state), "): ", held_st, " (i2c_line_held = ", i2c_line_held, ")", crlf);
    verdict("a request into the held bus, BUSSTATE Busy, is answered i2c_bus_busy inside start()",
            busy_sync && busy_st == i2c_bus_busy);
    verdict("after recover()'s forced Idle over the held SDA, the next is answered i2c_line_held inside start()",
            rec_state == TwiBusState::idle && held_sync && held_st == i2c_line_held);

    const uint8_t pulses = T::unstick();
    const bool freed = Sda::read();
    print(serial, "  unstick() took ", pulses, " SCL pulses (the peer was told to let go "
          "after ", release_after, "); SDA now reads ", freed ? 1 : 0, crlf);
    verdict("unstick() clocked the line free", pulses != T::unstick_failed && freed);
    verdict("and it took no more than nine pulses", pulses <= 9);
    verdict("the peer released on the clock it was told to",
            pulses == release_after || pulses == release_after + 1);
    verdict("the bus is Idle again", T::bus_state() == TwiBusState::idle);
    wait_ms(20);
    verdict("and a normal exchange runs on it", link_cmd(Op::ping));

    // The unrecoverable arm: a line held by something that is not
    // counting clocks. unstick() must SAY so rather than pretend.
    a = twilink::Params{};
    a.ms = 400;
    a.aux8 = 0;                          // only the deadline releases it
    verdict("the peer commanded to hold SDA until its deadline",
            peer_action(Op::hold_sda, a));
    wait_ms(2);
    const uint8_t failed = T::unstick();
    print(serial, "  unstick() against a line nothing will release returned ", failed,
          " (unstick_failed = ", T::unstick_failed, "), SDA reads ",
          Sda::read() ? 1 : 0, crlf);
    verdict("unstick() reports failure instead of claiming success",
            failed == T::unstick_failed);
    verdict("SDA is still down, which is the honest answer", !Sda::read());
    wait_ms(450);
    verdict("once the peer lets go, SDA is back up", Sda::read());
    verdict("the bus works again", link_cmd(Op::ping));

    verdict("unstick() left the route's pins inputs with OUT = 0 (errata hygiene)",
            !Sda::is_output() && !Scl::is_output());
    quiesce();
}

// ---- q: the reserved addresses across two boards, and a quick command ------

void tq_reserved() {
    print(serial, "q the reserved addresses refused with two clients listening, and a quick "
                  "command a real second chip acknowledges", crlf);
    quiesce();
    verdict("link up", link_up());
    verdict("this board's client answers 0x2C and the General Call",
            client_polled(twilink::dut_addr, {.general_call = true}));
    cl_read_address = true;

    // Both clients answer the general call, and the peer's sits at the
    // command address too: a write to 0x00 or to 0x7A (a 10-bit prefix) is
    // an address no Request may name (util/i2c_bus.hpp) and is refused
    // inside start(), so neither client sees an address packet; the write
    // to the command address after them is the peer's one match, and its
    // three bytes end the counted action.
    twilink::Params a{};
    a.ms = 400;
    a.addr = twilink::command_addr;
    a.count = 3;
    a.flags = twilink::flag_general_call | twilink::flag_stop_interrupt;
    verdict("the peer's client answers the General Call too",
            peer_action(Op::serve, a));
    cl_reset();
    tx_buf[0] = 0x71;
    const bool sync_call = Host::start({0x00, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    const uint8_t st_call = Host::status();
    const bool sync_prefix = Host::start({0x7A, lend<Lease::reply>(tx_buf), 1, {}, 0, {}});
    const uint8_t st_prefix = Host::status();
    serve_client_for<Client, 10>();
    const uint16_t local_hits = cl_addr_hits;
    for (uint8_t i = 0; i < 3; ++i) tx_buf[i] = static_cast<uint8_t>(0x81 + i);
    const uint8_t st2 = run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 3,
                                             {}, 0, {}});
    peer_settle();
    twilink::Report rep{};
    const bool got = peer_report(rep);
    if (got) print_report(rep);
    print(serial, "  0x00: ", sync_call ? "refused at start()" : "STARTED", " ", st_call, "; 0x7A: ",
          sync_prefix ? "refused at start()" : "STARTED", " ", st_prefix, "; this board's client matched ",
          local_hits, crlf);
    verdict("0x00 and 0x7A are answered i2c_rejected inside start()",
            sync_call && st_call == i2c_rejected && sync_prefix && st_prefix == i2c_rejected);
    verdict("... and nothing reaches the wire: this board's client, answering the general call, "
            "matched nothing",
            local_hits == 0u);
    verdict("the exact address still reaches the peer", st2 == i2c_ok);
    verdict("and the peer, answering the general call, heard ONLY the exact address",
            got && rep.addr_hits == 1 && rep.last_addr == twilink::command_addr &&
            rep.aux0 == 3 && rep.first == 0x81);

    // A quick command with a real chip at the other end.
    a = twilink::Params{};
    a.ms = 300;
    a.addr = twilink::command_addr;
    a.count = 0;
    a.flags = twilink::flag_stop_interrupt;
    verdict("the peer armed to answer address packets", peer_action(Op::serve, a));
    ChScl::source(EvPin<Scl>{});
    Host::quick_command(true);
    const uint16_t edges = count_edges_of([] {
        (void)run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 4, {}, 0, {}});
    });
    const uint8_t qst = Host::status();
    last_mstatus = 0;
    const uint8_t qabsent = run_request<Client>({absent_addr, {}, 0, {}, 0, {}});
    Host::quick_command(false);
    print(serial, "  quick command to a real second chip: ", edges, " SCL rising edges, "
          "status ", qst, "; to an address nobody holds: ", qabsent, crlf);
    verdict("a quick command across the wire is one frame plus the STOP's rise",
            edges == 10 && qst == i2c_ok);
    verdict("and one to an empty address is a nack_addr", qabsent == i2c_nack_addr);
    wait_ms(320);
    quiesce();
}

// ---- r: the three speeds against a real client -------------------------------

void speed_round(I2cSpeed s, const char* name) {
    twilink::Params a{};
    a.ms = 400;
    a.addr = twilink::command_addr;
    // The action must span BOTH tenures below - the write-then-read and
    // the plain read - or it ends at the first STOP and the second read
    // is answered by the command-mode client instead: four written plus
    // eight served.
    a.count = 12;
    a.seed = 0x20;
    a.flags = twilink::flag_stop_interrupt;
    if (!peer_action(Op::serve, a)) {
        verdict("the peer armed for ", name, false);
        return;
    }
    for (uint8_t i = 0; i < 4; ++i) tx_buf[i] = static_cast<uint8_t>(0xB1 + i);
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;

    meter_mode = 0;
    SclFreq::init(clock, ChScl{}, TcbClock::div1);
    meter_reset();
    const uint8_t st = run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 4,
                                            lend<Lease::reply>(rx_buf), 4, {}, s});
    const uint16_t period = meter_min;
    const SclReading run = scl_reading();
    meter_stop();
    const uint8_t baud = T::baud();

    meter_mode = 1;
    SclLow::init(clock, ChScl{}, TcbClock::div1, true);
    meter_reset();
    const uint8_t st2 = run_request<Client>({twilink::command_addr, {}, 0,
                                             lend<Lease::reply>(rx_buf + 4), 4, {}, s});
    const uint16_t low_max = meter_max;
    const uint16_t low_min = meter_min;
    meter_stop();

    bool exact = st == i2c_ok && st2 == i2c_ok;
    for (uint8_t i = 0; i < 4; ++i) exact = exact && rx_buf[i] == static_cast<uint8_t>(0x20 + i);
    for (uint8_t i = 0; i < 4; ++i) {
        exact = exact && rx_buf[4 + i] == static_cast<uint8_t>(0x24 + i);
    }
    const uint32_t hz = period ? SysClock::hz / period : 0;
    const uint16_t floor_ticks = static_cast<uint16_t>(twi_period_ticks(SysClock::hz, baud, 0));
    print(serial, "  ", name, ": MBAUD=", baud, " min period ", period, " ticks = ", hz,
          " Hz (register floor ", floor_ticks, "); SCL low min ", low_min, " max ",
          low_max, " ticks = ", low_max * 1000ul / mhz, " ns", crlf);
    print(serial, "    write-then-read (", st, ") gave ", hex(rx_buf[0]), " ",
          hex(rx_buf[1]), " ", hex(rx_buf[2]), " ", hex(rx_buf[3]), ", the read (", st2,
          ") gave ", hex(rx_buf[4]), " ", hex(rx_buf[5]), " ", hex(rx_buf[6]), " ",
          hex(rx_buf[7]), crlf);
    verdict("the exchange is exact against the peer at ", name, exact);
    // The meter's reading is the bus's within a tick (a capture reads one
    // short, letter b): each bound grants it.
    verdict("SCL never runs faster than the register allows at ", name,
            period + 1u >= floor_ticks);
    verdict("nor above the mode's nominal rate at ", name,
            period != 0u && SysClock::hz / (period + 1u) <= twi_scl_hz(s));
    scl_verdict(name, run, SysClock::hz, s, twi_fall_budget_ns(s),
                period > floor_ticks ? period - floor_ticks : 0u);
    const uint16_t nominal_low = twi_low_ticks(baud, s);
    print(serial, "    the peer's turnaround stretches the longest SCL low to ",
          low_max, " ticks against the register's ", nominal_low, crlf);
    peer_settle();
}

void tr_speeds() {
    print(serial, "r the three bus speeds against a REAL client on the other board", crlf);
    quiesce();
    verdict("link up", link_up());
    ChScl::source(EvPin<Scl>{});
    speed_round(I2cSpeed::standard_100k, "Sm 100 kHz");
    speed_round(I2cSpeed::fast_400k, "Fm 400 kHz");
    speed_round(I2cSpeed::fast_plus_1m, "Fm+ 1 MHz");
    verdict("the host is back at 100 kHz for the command channel",
            link_cmd(Op::ping));
    quiesce();
}

// ---- s: a clock commit under two-board traffic -------------------------------

bool two_board_step(uint32_t hz, const char* what) {
    twilink::Params a{};
    a.ms = 400;
    a.addr = twilink::command_addr;
    a.count = 8;
    a.seed = static_cast<uint8_t>(hz / 1'000'000u);
    a.flags = twilink::flag_stop_interrupt;
    if (!peer_action(Op::serve, a)) {
        verdict("the peer answered ", what, false);
        return false;
    }
    for (uint8_t i = 0; i < 4; ++i) tx_buf[i] = static_cast<uint8_t>(0xE1 + i);
    for (uint8_t i = 0; i < 8; ++i) rx_buf[i] = 0;
    // The exchange's own SCL on the meter, the CLK_PER in force its tick.
    ChScl::source(EvPin<Scl>{});
    meter_mode = 0;
    SclFreq::init(DynClock{}, ChScl{}, TcbClock::div1);
    meter_reset();
    const uint8_t st = run_request<Client>({twilink::command_addr, lend<Lease::reply>(tx_buf), 4,
                                            lend<Lease::reply>(rx_buf), 4, {}});
    const uint16_t period = meter_min;
    const SclReading run = scl_reading();
    meter_stop();
    bool exact = st == i2c_ok;
    for (uint8_t i = 0; i < 4; ++i) {
        exact = exact && rx_buf[i] == static_cast<uint8_t>(a.seed + i);
    }
    const uint8_t baud = T::baud();
    print(serial, "  ", what, ": CLK_PER = ", hz, " Hz, MBAUD = ", baud,
          ", actual_scl_hz(0) = ", Host::actual_scl_hz(0), " Hz, actual_scl_hz(166 ns) = ",
          Host::actual_scl_hz(166), " Hz; exchange status ", st, crlf);
    verdict("the exchange across the wire is exact ", what, exact);
    // A BAUD left from the other clock is a factor of two off (about 50 or
    // 200 kHz); a re-derived one is at most 100 kHz and at least the tLOW
    // floor's rate with the rise charged (4.7 + 0.3 us low, as long high,
    // 1 us of rise: 91 kHz): 80 kHz parts the two.
    if constexpr (twi_ea_scl) {
        // The AVR EA's duty: at tR = 0 the floor step's period runs a
        // percent fast (letter b), at the rise the speed charges it does not.
        const uint32_t at_budget =
            Host::actual_scl_hz(twi_rise_budget_ns(I2cSpeed::standard_100k));
        verdict("MBAUD was re-derived for this clock (at the rise the speed charges) ", what,
                at_budget <= 100'000u && at_budget > 80'000u);
    } else {
        verdict("MBAUD was re-derived for this clock ", what,
                Host::actual_scl_hz(0) <= 100'000u && Host::actual_scl_hz(0) > 80'000u);
    }
    const uint16_t floor_ticks = static_cast<uint16_t>(twi_period_ticks(hz, baud, 0));
    scl_verdict(what, run, hz, I2cSpeed::standard_100k, twi_fall_budget_ns(I2cSpeed::standard_100k),
                period > floor_ticks ? period - floor_ticks : 0u);
    peer_settle();
    return exact;
}

void ts_rebase() {
    print(serial, at24 ? "s 24 -> 12 -> 24 MHz with the command channel and the peer's client "
                         "live on the wire"
                       : "s 20 -> 10 -> 20 MHz with the command channel and the peer's client "
                         "live on the wire", crlf);
    quiesce();
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    verdict("host init on the dynamic clock", Host::init(DynClock{}));
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    verdict(at24 ? "the peer answers at 24 MHz" : "the peer answers at 20 MHz", link_cmd(Op::ping));

    (void)two_board_step(SysClock::hz, at24 ? "at 24 MHz" : "at 20 MHz");
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    verdict("the command channel survived the switch", link_cmd(Op::ping));
    (void)two_board_step(SysClock::hz / 2u, at24 ? "at 12 MHz" : "at 10 MHz");
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    verdict("the command channel survived the switch back", link_cmd(Op::ping));
    (void)two_board_step(SysClock::hz, at24 ? "back at 24 MHz" : "back at 20 MHz");

    quiesce();
}

// ---- t: the timed bus over a wedge -------------------------------------------
//
// util/bus_master.hpp's per-bus timeout over THIS engine, and a real wedge:
// the peer holds SDA low from its PORT, and a START written into that bus
// would park in hardware (letter p: the address never goes out) with no
// interrupt to follow - so start() reads the wire first (util/i2c_bus.hpp)
// and answers the request itself. Legs on one timed I2cBus: a client
// stretching every byte by 1 ms (flow control: completes i2c_ok under the
// limit); a tenure into the held wire (i2c_bus_busy from start(), BUSSTATE
// Busy under the hold, the arbiter replying in the same dispatch with no
// timeout armed, SDA still held at the reply); a tenure posted into that
// still-held SDA behind recover()'s ENABLE cycle and forced Idle (BUSSTATE
// Idle over the low line: i2c_line_held from start(), no vector's answer);
// the give-back, the same bus AO carrying the next tenure once the wire is
// free; and recover() as the bus's Owner mid-byte, the peer stretching 60 ms
// a byte, answered i2c_timeout on the arbiter's clock, the next tenure judged
// by the peer's report. The kernel's clock is the RTC PIT at 1024 Hz, running
// since boot (main()); this letter is the one that arms time events on it.
//
// THE BOUND on an answer from start(): the arbiter's dispatch serves the post
// in the first turn of timed_request()'s loop and the reply is popped in the
// same turn, so millis() moves at most one tick (0.98 ms) between the post
// and the reading, plus its own jitter of one: a reading of at most 2 ms,
// against the arbiter's limit of 36 ticks (35.16 ms) it is told from. The
// hold ends no earlier than 60 ms: the reply lands while SDA is still low,
// read on the pad.

struct TimedRun {
    bool replied = false;
    uint8_t status = 0xFE;
    uint32_t ms = 0;
};

TimedRun timed_request(uint8_t len, uint32_t deadline_ms) {
    TimedRun t{};
    for (uint8_t i = 0; i < len; ++i) tx_buf[i] = static_cast<uint8_t>(0x11u * (i + 1u));
    cli();
    host_done = false;
    isr_mode = true;
    timed_mode = true;
    T::enable_read_interrupt(true);
    T::enable_write_interrupt(true);
    sei();
    post<TimedBus>(Host::Request{twilink::command_addr, lend<Lease::reply>(tx_buf), len, {}, 0,
                                 reply_to<Sink, I2cDone>()});
    const uint32_t t0 = Ticker::millis();
    while (!t.replied && Ticker::millis() - t0 < deadline_ms) {
        TimeEvents<P>::process();
        (void)serve_one<TimedBus>();
        if (const auto r = Sink::queue.pop()) {
            t.replied = true;
            t.status = r->status;
            t.ms = Ticker::millis() - t0;
        }
    }
    cli();
    isr_mode = false;
    timed_mode = false;
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    sei();
    return t;
}

void tt_timed() {
    print(serial, "t the timed bus: a wedged tenure answered by start() from the wire", crlf);
    quiesce();
    verdict("link up", link_up());
    TimedBus::init();
    while (Sink::queue.pop()) {
    }

    // Leg 1: legal stretching under the timed arbiter.
    twilink::Params st{};
    st.count = 64;
    st.ms = 400;
    st.addr = twilink::command_addr;
    st.hold_us = 1000;
    verdict("the peer commanded to stretch every byte by 1 ms", peer_action(Op::serve, st));
    const TimedRun s1 = timed_request(8, 400);
    wait_ms(450);
    print(serial, "  stretched tenure (1 ms/byte, 8 bytes) under a ", timed_ms,
          " ms arbiter: status ", s1.status, " in ", s1.ms, " ms", crlf);
    verdict("a client stretching every byte completes i2c_ok UNDER the timed arbiter: "
            "stretching is flow control and the limit sits above the tenure",
            s1.replied && s1.status == i2c_ok && s1.ms >= 8u && s1.ms < timed_ms);

    // Leg 2: the wedge.
    twilink::Params h{};
    h.ms = 60;        // the peer's hold: its deadline, nothing on SCL releases it
    h.aux16 = 60000;  // the same bound for a peer that reads it here
    h.aux8 = 0;
    verdict("the peer commanded to hold SDA for 60 ms", peer_action(Op::hold_sda, h));
    wait_ms(2);
    const bool held_before = !Sda::read();
    const TimedRun w = timed_request(2, 200);
    const bool held_after = !Sda::read();
    const TwiBusState held_state = T::bus_state();
    print(serial, "  tenure into the held wire: status ", w.status, " (i2c_bus_busy = ",
          i2c_bus_busy, ") at ", w.ms, " ms, SDA low before ", held_before, " and at the reply ",
          held_after, ", stale ", TimedBus::stale_events(), ", BUSSTATE after ",
          static_cast<uint8_t>(held_state), crlf);
    verdict("the wedged tenure is answered BY start() ITSELF: i2c_bus_busy (BUSSTATE Busy under the hold) "
            "within 2 ms of the post, never the arbiter's timeout",
            held_before && w.replied && w.status == i2c_bus_busy && w.ms <= 2u &&
                held_state == TwiBusState::busy);
    verdict("and it lands while SDA is STILL HELD: the diagnosis is the host's, from the wire, not the "
            "release's",
            held_after);
    // Leg 2b: a tenure posted into the still-held SDA behind recover()'s forced
    // Idle - the ENABLE cycle and the forced Idle a timed arbiter runs on a
    // timeout, run here by hand since leg 2's answer armed none. The bus is
    // declared Idle over the low line, so start() reads the pads, finds SDA low
    // and answers i2c_line_held itself, no MADDR written: no ARBLOST, no answer
    // from the host's vector (a START written there would go out onto the held
    // wire and lose its first address bit, i2c_arb_lost). Posted some 3 ms into
    // the 60 ms hold; judged: that answer, within leg 2's 2 ms, and no vector's.
    Host::recover();
    const TwiBusState rec_state = T::bus_state();
    cli();
    host_completions = 0;
    sei();
    const TimedRun lost = timed_request(2, 100);
    const bool held_lost = !Sda::read();
    wait_ms(10);
    const uint8_t lost_answers = host_completions;
    print(serial, "  a tenure into the held SDA behind the forced Idle (BUSSTATE ", static_cast<uint8_t>(rec_state),
          "): status ", lost.status, " (i2c_line_held = ", i2c_line_held, ") at ", lost.ms,
          " ms, SDA low at the reply ", held_lost, ", vector answers ", lost_answers, ", stale ",
          TimedBus::stale_events(), crlf);
    verdict("A TENURE INTO A HELD SDA BEHIND THE FORCED IDLE IS ANSWERED BY start(): i2c_line_held within 2 ms, "
            "SDA still held, no answer from the host's vector",
            rec_state == TwiBusState::idle && lost.replied && lost.status == i2c_line_held && lost.ms <= 2u &&
                held_lost && lost_answers == 0u);

    // Leg 3: the give-back, through the same arbiter.
    wait_ms(120);     // the hold over, the peer back on its command address
    verdict("SDA is free again", Sda::read());
    twilink::Params a{};
    a.count = 64;
    a.ms = 300;
    a.addr = twilink::command_addr;
    verdict("the peer commanded to serve", peer_action(Op::serve, a));
    const TimedRun g = timed_request(4, 300);
    wait_ms(320);
    print(serial, "  after the release: status ", g.status, " in ", g.ms, " ms, stale ",
          TimedBus::stale_events(), crlf);
    verdict("the bus SURVIVED the wedge: the same engine carries the next tenure i2c_ok through the "
            "same arbiter",
            g.replied && g.status == i2c_ok);
    verdict("no stale event: the refused tenures never went asynchronous, there was no straggler",
            TimedBus::stale_events() == 0u);

    // Leg 4: recover() AS OWNER MID-BYTE. The peer serves stretching 60 ms after
    // each data byte, past the 35 ms limit: the host owns the bus, the first
    // data byte gone, SCL held by the peer, when the arbiter's clock answers
    // i2c_timeout and runs recover() - the ENABLE cycle and the forced Idle on a
    // tenure this host owns. THE BOUND on the reply: the limit is
    // ticks_from_ms(35) = 36 ticks of 1024 Hz = 35.16 ms; the time event armed at
    // start() matures on the 36th tick boundary after it, between 35.16 and
    // 36.13 ms after the post, and millis() reads that through its own jitter of
    // up to one tick (0.98 ms): a reading in [34, 38] ms.
    // Then the peer's own deadline (400 ms) restores it, and the next tenure
    // through the same arbiter is judged by what the peer received: its
    // report's count, sum and first byte, one address match.
    twilink::Params own{};
    own.count = 64;
    own.ms = 400;
    own.addr = twilink::command_addr;
    own.hold_us = 60000;
    verdict("the peer commanded to stretch every byte by 60 ms", peer_action(Op::serve, own));
    const TimedRun cut = timed_request(4, 200);
    wait_ms(450);
    twilink::Report cut_rep{};
    const bool cut_got = peer_report(cut_rep);
    if (cut_got) print_report(cut_rep);
    print(serial, "  a tenure cut as Owner mid-byte: status ", cut.status, " at ", cut.ms, " ms", crlf);
    verdict("the owned tenure comes back i2c_timeout on the arbiter's clock, inside [34, 38] ms",
            cut.replied && cut.status == i2c_timeout && cut.ms >= 34u && cut.ms <= 38u);
    verdict("and the peer took fewer than its four bytes: the tenure was cut, not finished",
            cut_got && cut_rep.count < 4u);
    twilink::Params next{};
    next.count = 64;
    next.ms = 300;
    next.addr = twilink::command_addr;
    verdict("the peer commanded to serve", peer_action(Op::serve, next));
    const TimedRun after = timed_request(4, 300);
    wait_ms(320);
    twilink::Report after_rep{};
    const bool after_got = peer_report(after_rep);
    if (after_got) print_report(after_rep);
    // timed_request() writes 0x11, 0x22, 0x33, 0x44: their sum 0xAA.
    verdict("THE NEXT TENURE AFTER A recover() AS OWNER IS EXACT AT THE PEER: i2c_ok, four bytes, "
            "their sum and first byte, one address match",
            after.replied && after.status == i2c_ok && after_got && after_rep.count == 4u &&
                after_rep.sum == 0xAAu && after_rep.first == 0x11u && after_rep.addr_hits == 1u);
    verdict("and the command channel is whole", link_cmd(Op::ping));
    quiesce();
}

// ---- w: a write into a foreign tenure, and a held clock ------------------------
//
// THE FOREIGN TENURE, THROUGH THE TASK: letter h measured on the resource that
// the DA/DB host raises BUSERR when a STOP lands inside a foreign byte while it
// holds a START, and that clearing BUSERR and declaring the bus Idle then lets
// the held START go (docs/avrxt/twi.md, "Where the bus is left matters"); the
// AVR EA's host instead takes that STOP as the foreign tenure's end, and a held
// START a foreign tenure never ends is answered by nothing but the bus timeout.
// So the host holds no START: start() reads BUSSTATE first and answers a bus
// Busy with another owner i2c_bus_busy (util/i2c_bus.hpp); the interrupt body's
// BUSERR branch, which cycles the host (recover(), dropping what it held) and
// answers a tenure once, stays for a START the wire took between that read and
// MADDR. This leg runs the same bus through Host::start(): the injector's START
// and one clock leave the bus Busy, the injector holding the clock low after
// them (a tenure: a Busy over two still, high lines is one start() forces Idle),
// a six-byte write is started into it, then the injector's STOP lands mid-byte.
// Judged on any family: the write answered i2c_bus_busy inside start(), no
// vector's answer to follow and nothing on the wire (the client's address count
// still zero 10 ms after the STOP). Then that other Busy - both lines released
// and still - forced Idle by start(), and a line taken right behind its address
// write: ARBLOST, i2c_arb_lost from the vector. Then the next six-byte write
// exact.
//
// THE HELD CLOCK: unstick() frees a client holding SDA by clocking SCL, and
// reads the clock first. Here the injector holds SCL low with SDA free and
// unstick() must answer unstick_clock_held, driving nothing.
//
// THE BOUNDS. The look for an answer through the vector is 30 ms, a six-byte
// write at 100 kHz being 0.6 ms; the look for a straggler is 10 ms more,
// sixteen times that write.
// THE BUS-ERROR BRANCH THROUGH THE VECTOR: a probe of twilink::deaf_addr,
// where nobody answers, and inside its ninth clock - the acknowledge, where
// the host drives nothing and the pull-up holds SDA high - the injector pulls
// SDA down and lets it up again with SCL high: a START directly followed by a
// STOP, the protocol violation 29.5.6 names, inside the host's own tenure.
// The injector counts SCL's rising edges on PC3 with interrupts masked (the
// host shifts the address by itself, and its vector waits for the byte's
// end) and makes the pair within a microsecond of the ninth: some 40 cycles
// at 24 MHz in a high phase of about 5 us, 120 cycles. Judged: the request
// answered through the vector, once, i2c_bus_error - M4 (29.3.2.2.3) sets
// ARBLOST beside BUSERR for a bus error, and the host asks BUSERR first -
// nothing after it in the 10 ms more, and the next probe answered
// i2c_nack_addr on a clean bus. The entry's MSTATUS is printed: a BUSERR that
// raised no WIF would enter no vector, and the request would stand unanswered
// (the case only a timed arbiter answers, docs/avrxt/twi.md). The bounds: the
// edge count has 20000 turns, 2.5 ms at the least, where the probe's nine
// clocks are 90 us; the answer's look is letter w's 30 ms.
void tw_bus_error_in_ack() {
    print(serial, "  a START and a STOP inside the host's own acknowledge clock", crlf);
    quiesce();
    verdict("host init", Host::init(clock));
    cli();
    host_done = false;
    host_completions = 0;
    host_entry_status = 0;
    isr_mode = true;
    sei();
    const bool went = !Host::start({twilink::deaf_addr, {}, 0, {}, 0, {}});
    uint8_t rises = 0;
    {
        P::CriticalSection cs;   // the host shifts the address by itself; its vector waits
        bool high = InjScl::read();
        for (uint16_t turn = 0; turn < 20000u && rises < 9u; ++turn) {
            const bool now = InjScl::read();
            if (now && !high) {
                rises = static_cast<uint8_t>(rises + 1u);
            }
            high = now;
        }
        if (rises == 9u) {
            inj_sda(true);       // SDA down under a high SCL: a START
            delay_us(clock, 1);
            inj_sda(false);      // and up again under it: a STOP
        }
    }
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(30));
    wait_ms(10);
    const uint8_t answers = host_completions;
    const uint8_t status = Host::status();
    const uint8_t entry = host_entry_status;
    cli();
    host_done = false;
    sei();
    const bool next_went = !Host::start({twilink::deaf_addr, {}, 0, {}, 0, {}});
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(30));
    const uint8_t next_status = Host::status();
    cli();
    isr_mode = false;
    sei();
    print(serial, "  the probe ", went ? "went" : "was answered in start()", ", the ninth clock ",
          rises == 9u ? "met" : "NOT met", "; MSTATUS at the answering entry ", hex(entry),
          ", answers ", answers, ", status ", status, " (i2c_bus_error = ", i2c_bus_error,
          ", i2c_arb_lost = ", i2c_arb_lost, "); the next probe ", next_status, crlf);
    verdict("the stage: the probe went and its ninth clock was met", went && rises == 9u);
    verdict("A BUS ERROR IN THE HOST'S OWN TENURE IS ANSWERED THROUGH THE VECTOR, ONCE: i2c_bus_error",
            answers == 1u && status == i2c_bus_error);
    verdict("and the next probe runs on a clean bus: i2c_nack_addr",
            next_went && host_done && next_status == i2c_nack_addr);
    quiesce();
}

// UNSTICK() ON A CLIENT-ONLY INSTANCE AFTER A ROUND: unstick() times its
// half periods from the clock the resource last noted (Twi<n>::unstick(),
// clk_per_hz_), which a client alone on the instance writes in its commit().
// The client alone on TWI0 under a dynamic clock that lists it and not the
// host (ClientClock: the host's commit() writes the same figure, so a clock
// listing both could not tell which wrote it), the injector holding SDA
// low so unstick() clocks all nine pulses and its STOP (it answers
// unstick_failed only then: neither SDA freed nor SCL held), at the board
// rate, then after a round to half of it. Two readings per rate:
//
//  - the figure itself, Twi<0>::clk_per_hz(), against the rate of the leg;
//  - the whole call on the 32-bit watch (TCB2 + TCB3 at CLK_PER, no
//    interrupt), the console drained and every interrupt masked around
//    it, so the count is the call's instructions alone - no capture
//    interrupt of a meter, no transmit interrupt of the console, no tick.
//    The call makes 23 half-period waits (one before the first pulse, two
//    per pulse, four in the STOP), each delay_us_runtime()'s
//    (cycles_per_us x 5 + 3) / 4 turns of four cycles, and around them the
//    same instructions at either rate, but one: the figure's division
//    (__udivmodsi4, 32 turns) costs three cycles more for each 1 bit of
//    its quotient, cycles_per_us (the listing: BRCS taken, two cycles,
//    against not taken and four SUB/SBC, five). So the two readings, in
//    CLK_PER ticks, differ by 92 x (the turns at the board rate less those
//    at half of it) + 3 x (the 1 bits of the one cycles_per_us less the
//    other's): 92 x (30 - 15) + 3 x (2 - 2) = 1380 at 24 and 12 MHz,
//    92 x (25 - 13) + 0 = 1104 at 20 and 10 MHz. A half period timed from
//    the board rate's figure at half of it would make them differ by 0.
//    Each reading is the watch's from its start to the software snapshot,
//    both one store of the CPU, the snapshot's event two or three CLK_PER
//    behind it (the data sheet's event latency): one tick each, so the
//    difference is judged to two.
//
// Masked for one call: about 23 x 5 us and the call's own few hundred
// cycles, under 200 us at either rate; the RTC PIT's tick that falls inside
// waits, it is not lost.
struct UnstickRun {
    uint32_t ticks = 0;
    uint32_t figure = 0;
    uint16_t rises = 0;
    uint8_t answer = 0;
};

UnstickRun unstick_timed() {
    UnstickRun r{};
    r.figure = T::clk_per_hz();
    ChScl::source(EvPin<Scl>{});
    SclCount::init(ChScl{});
    SclCount::reset();
    Watch::init(TcbClock::div1, ChCarry{}, ChSnap{});
    (void)console_drain();
    inj_sda(true);                       // SDA held: every pulse is clocked
    {
        P::CriticalSection cs;
        Watch::reset();
        r.answer = T::unstick();
        r.ticks = Watch::read();
    }
    r.rises = SclCount::count();
    inj_sda(false);
    Stopwatch::disable();
    WatchLo::disable();
    WatchHi::disable();
    return r;
}

void tw_unstick_after_round() {
    constexpr uint32_t half = SysClock::hz / 2u;
    constexpr uint8_t cpu_full = cycles_per_us(SysClock::hz);
    constexpr uint8_t cpu_half = cycles_per_us(half);
    constexpr uint16_t turns_full = static_cast<uint16_t>((cpu_full * T::unstick_half_us + 3u) >> 2);
    constexpr uint16_t turns_half = static_cast<uint16_t>((cpu_half * T::unstick_half_us + 3u) >> 2);
    constexpr uint8_t waits = 1u + 2u * 9u + 4u;   // before the pulses, nine pulses, the STOP
    constexpr int32_t expected =
        4 * static_cast<int32_t>(waits) * (static_cast<int32_t>(turns_full) - static_cast<int32_t>(turns_half)) +
        3 * (std::popcount(cpu_full) - std::popcount(cpu_half));
    print(serial, "  unstick() on a client alone, at the board rate and after a round to half of it",
          crlf);
    quiesce();
    verdict("a dynamic clock that lists the client and not the host (boot = the crystal)",
            ClientClock::init());
    verdict("the client alone on TWI0, on that clock",
            Client::init(ClientClock{}, {.address = client_addr}) && !T::host_enabled());
    const UnstickRun full = unstick_timed();
    const bool down = ClientClockRounds::set(half) == brio::RateChange::done;
    const UnstickRun at_half = unstick_timed();
    const bool up = ClientClockRounds::set(SysClock::hz) == brio::RateChange::done;
    (void)DynClock::init();   // the suite's own clock again, for the letters after
    const int32_t diff = static_cast<int32_t>(full.ticks) - static_cast<int32_t>(at_half.ticks);
    print(serial, "  the call took ", full.ticks, " ticks at ", SysClock::hz, " Hz (figure ", full.figure,
          ", answer ", full.answer, ", SCL rises ", full.rises, "), ", at_half.ticks, " at ", half,
          " Hz (figure ", at_half.figure, ", answer ", at_half.answer, ", SCL rises ", at_half.rises,
          "): ", diff, " apart (", expected, " for half periods timed from each rate)", crlf);
    verdict("the stage: nine pulses and the STOP at each rate against the held SDA (unstick_failed, "
            "ten SCL rises), the round down and back done",
            full.answer == T::unstick_failed && at_half.answer == T::unstick_failed && full.rises == 10u &&
                at_half.rises == 10u && down && up);
    verdict("the figure unstick() reads is the board rate, then the rate the client's commit wrote",
            full.figure == SysClock::hz && at_half.figure == half);
    verdict("UNSTICK() ON A CLIENT ALONE TIMES ITS PULSES FROM THE RATE THE CLIENT'S COMMIT WROTE",
            diff >= expected - 2 && diff <= expected + 2);
    quiesce();
}

void tw_bus_error_and_held_clock() {
    print(serial, "w a bus error answered through the vector; unstick() against a held clock", crlf);
    quiesce();
    verdict("host init", Host::init(clock));
    verdict("client init", Client::init(clock, {.address = client_addr,
                                                .stop_interrupt = true,
                                                .data_interrupt = true,
                                                .address_interrupt = true}));
    cl_reset();
    cli();
    host_done = false;
    host_completions = 0;
    isr_mode = true;
    sei();

    inject_start_and_leave();
    inj_scl(true);   // the foreign host's clock held low: a tenure, not a wedge
    const bool busy = T::bus_state() == TwiBusState::busy;
    for (uint8_t i = 0; i < 6; ++i) tx_buf[i] = static_cast<uint8_t>(0x61 + i);
    const bool refused = Host::start({client_addr, lend<Lease::reply>(tx_buf), 6, {}, 0, {}});
    const uint8_t first = Host::status();
    wait_ms(2);
    inject_stop();
    const uint8_t imm = T::host_status();
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(30));
    wait_ms(10);
    const uint8_t answers = host_completions;
    const uint16_t hits_after = cl_addr_hits;
    const uint8_t rx_n = cl_rx_n;
    print(serial, "  a write into a foreign START, then its STOP mid-byte: ", refused ? "answered in start() " : "ON THE WIRE ",
          first, " (i2c_bus_busy = ", i2c_bus_busy, "); MSTATUS ", hex(imm), "; answers through the vector ",
          answers, ", client addresses 10 ms on ", hits_after, ", bytes ", rx_n, crlf);
    verdict("the stage: the bus Busy with the injector's START", busy);
    verdict("THE WRITE INTO A FOREIGN TENURE IS REFUSED: i2c_bus_busy inside start(), no answer through the "
            "vector, nothing reaching the client after the foreign STOP",
            refused && first == i2c_bus_busy && answers == 0u && hits_after == 0u && rx_n == 0u);

    // A START THE WIRE TAKES AFTER THE READ: the injector's START and one clock
    // with both lines then released and still leave the bus Busy with no tenure
    // to explain it; start() watches 100 us, forces the bus Idle (judge_busy())
    // and writes the address - and the injector takes SDA right behind that
    // write, a line low the host's read did not see. The host's START is out
    // (its own SDA fall), so its address's first one bit reads low: ARBLOST,
    // answered i2c_arb_lost from the vector, slow()'s branch, once. The SDA is
    // taken within microseconds of start()'s return, inside the START's hold
    // time (some 4 us at 100 kHz) before the first bit - which is why the stage
    // is a race this board wins by its own timing, and the print says how.
    cl_reset();
    cli();
    host_done = false;
    host_completions = 0;
    sei();
    inject_start_and_leave();
    const uint8_t unwedged0 = Host::unwedges();
    const bool went = !Host::start({client_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}});
    inj_sda(true);   // the line taken right behind the address write
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(30));
    const uint8_t lost_status = Host::status();
    const uint8_t lost_answers = host_completions;
    const bool forced = Host::unwedges() == static_cast<uint8_t>(unwedged0 + 1u);
    inj_sda(false);
    wait_ms(1);
    print(serial, "  a Busy no tenure explains, forced Idle by start() ", forced ? 1 : 0, ", the address written ",
          went ? 1 : 0, ", SDA taken behind it: status ", lost_status, " (i2c_arb_lost = ", i2c_arb_lost,
          "), answers ", lost_answers, crlf);
    verdict("A BUSY NO TENURE EXPLAINS IS FORCED IDLE BY start(), AND A LINE TAKEN BEHIND THE ADDRESS IS LOST: "
            "the address written, i2c_arb_lost from the vector, once",
            forced && went && host_done && lost_status == i2c_arb_lost && lost_answers == 1u);

    // The next write, on the bus as the answer left it, after recover().
    Host::recover();
    wait_ms(1);
    cl_reset();
    host_done = false;
    for (uint8_t i = 0; i < 6; ++i) tx_buf[i] = static_cast<uint8_t>(0x71 + i);
    const bool started2 = !Host::start({client_addr, lend<Lease::reply>(tx_buf), 6, {}, 0, {}});
    (void)brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(30));
    wait_ms(2);
    bool next = started2 && host_done && Host::status() == i2c_ok && cl_rx_n == 6;
    for (uint8_t i = 0; i < 6; ++i) next = next && cl_rx[i] == tx_buf[i];
    verdict("and the next six-byte write is exact", next);
    cli();
    isr_mode = false;
    sei();
    quiesce();

    // The held clock.
    verdict("host init, polled", host_polled());
    inj_scl(true);
    delay_us(clock, 20);
    const bool scl_low = !Scl::read();
    const bool sda_high = Sda::read();
    const uint8_t answer = T::unstick();
    inj_scl(false);
    delay_us(clock, 20);
    print(serial, "  SCL held low by the injector (read ", scl_low ? 0 : 1, "), SDA ", sda_high ? 1 : 0,
          ": unstick() answered ", answer, crlf);
    verdict("the stage: SCL held low, SDA free", scl_low && sda_high);
    verdict("UNSTICK() DOES NOT CALL A HELD CLOCK HEALTHY: it answers unstick_clock_held",
            answer == T::unstick_clock_held);
    T::recover();
    verdict("and once the clock is let go the bus is Idle and a write runs",
            T::bus_state() == TwiBusState::idle && client_polled() &&
                run_request<Client>({client_addr, lend<Lease::reply>(tx_buf), 2, {}, 0, {}}) == i2c_ok);
    quiesce();

    tw_bus_error_in_ack();
    tw_unstick_after_round();
}

// ---- G: the client's general call, from the injector ------------------------------
//
// Every brio host refuses address 0x00 (the reserved addresses,
// docs/design/i2c-bus.md), this chip's and the peer's, so the general call
// reaches the client from the injector alone: PC2/PC3 bit-bang a write to
// 0x00 with one data byte, each clock released and waited high (the
// client stretches SCL while its vector answers), the ninth clock's SDA
// read back as the ACK. The client runs on its vector (letter i's) with
// SADDR[0] set, then clear: with it, the address is acknowledged, the
// byte received and the address recorded as 0x00; without it, the address
// is not acknowledged and nothing reaches the client.

/// SCL released by the injector and waited high - a client may stretch
/// it - bounded at 1000 turns of at least 1 us: false when it stays low.
bool inj_scl_rise() {
    inj_scl(false);
    for (uint16_t turn = 0; turn < 1000u; ++turn) {
        if (InjScl::read()) return true;
        delay_us(clock, 1);
    }
    return InjScl::read();
}

/// One byte by hand, MSB first, SCL low on entry and on return; the ninth
/// clock's SDA read as the ACK. False when a clock stayed stretched.
bool inj_write_byte(uint8_t b, bool& ack) {
    bool clocks = true;
    for (uint8_t i = 0; i < 8; ++i) {
        inj_sda((b & 0x80u) == 0u);
        b = static_cast<uint8_t>(b << 1);
        delay_us(clock, inj_us);
        clocks = inj_scl_rise() && clocks;
        delay_us(clock, inj_us);
        inj_scl(true);
    }
    inj_sda(false);
    delay_us(clock, inj_us);
    clocks = inj_scl_rise() && clocks;
    ack = !InjSda::read();
    delay_us(clock, inj_us);
    inj_scl(true);
    return clocks;
}

struct GcallRun {
    bool clocks = false;
    bool addr_ack = false;
    bool data_ack = false;
};

/// START, 0x00 + W, one data byte (only when the address was ACKed),
/// STOP - each clock released to the stretching client.
GcallRun inject_general_call(uint8_t data) {
    GcallRun g{};
    inj_sda(true);                 // START: SDA falls under a high SCL
    delay_us(clock, inj_us);
    inj_scl(true);
    delay_us(clock, inj_us);
    g.clocks = inj_write_byte(0x00, g.addr_ack);
    if (g.addr_ack) g.clocks = inj_write_byte(data, g.data_ack) && g.clocks;
    inj_sda(true);                 // STOP: SDA low, SCL up, SDA up
    delay_us(clock, inj_us);
    g.clocks = inj_scl_rise() && g.clocks;
    delay_us(clock, inj_us);
    inj_sda(false);
    delay_us(clock, inj_us);
    return g;
}

void tG_general_call() {
    print(serial, "G the client's general call (SADDR[0]): a write to 0x00 from the injector", crlf);
    GcallRun on{}, off{};
    uint8_t on_rx_n = 0, on_rx0 = 0, on_addr = 0xFF, off_rx_n = 0;
    uint16_t on_hits = 0, on_stops = 0, off_hits = 0;
    for (uint8_t leg = 0; leg < 2; ++leg) {
        quiesce();
        const bool gc = leg == 0;
        verdict(gc ? "client init, general call on" : "client init, general call off",
                Client::init(clock, {.address = client_addr,
                                     .general_call = gc,
                                     .stop_interrupt = true,
                                     .data_interrupt = true,
                                     .address_interrupt = true}));
        cl_reset();
        cl_read_address = true;
        const GcallRun g = inject_general_call(0x5A);
        delay_us(clock, 200);      // the STOP's vector entry, some microseconds
        if (gc) {
            on = g; on_rx_n = cl_rx_n; on_rx0 = cl_rx[0]; on_addr = cl_last_addr;
            on_hits = cl_addr_hits; on_stops = cl_stops;
        } else {
            off = g; off_rx_n = cl_rx_n; off_hits = cl_addr_hits;
        }
    }
    quiesce();
    print(serial, "  general call on: address ", on.addr_ack ? "ACK" : "NACK", ", data ",
          on.data_ack ? "ACK" : "NACK", "; the client: ", on_hits, " match(es), address ", hex(on_addr),
          ", ", on_rx_n, " byte(s) (", hex(on_rx0), "), ", on_stops, " stop(s)", crlf);
    print(serial, "  general call off: address ", off.addr_ack ? "ACK" : "NACK", "; the client: ", off_hits,
          " match(es), ", off_rx_n, " byte(s)", crlf);
    verdict("the injector's clocks were never held past 1 ms", on.clocks && off.clocks);
    verdict("WITH SADDR[0]: 0x00 acknowledged, the byte received whole, the address recorded 0x00, "
            "the Stop seen",
            on.addr_ack && on.data_ack && on_hits == 1u && on_addr == 0x00u && on_rx_n == 1u &&
                on_rx0 == 0x5Au && on_stops == 1u);
    verdict("WITHOUT IT: 0x00 not acknowledged, nothing reaches the client",
            !off.addr_ack && off_hits == 0u && off_rx_n == 0u);
}

// ---- x: the race behind one STOP, against a SAM C21 peer -----------------------
//
// The host's i2c_arb_lost on a lost arbitration, this chip the DUT. Two
// STARTs inside each other's detection need two hosts leaving on ONE
// event; this host's start() and the SAM C21's both refuse a Busy bus, so
// neither parks a START behind a tenure, and the event both leave on is
// the end of one: this board's tenure T1 (a byte to deaf_addr: START,
// nine bits, an address NACK, STOP), which the peer's `arb` with
// flag_after_stop (twi_link.hpp) watches go Busy and then Idle, starting
// its own write 40 us after that Stop; this board starts T2 a LAG after
// the same Stop, its own bus monitor's Idle. Below some lag T2 goes first and the peer, finding
// the bus Busy, is refused by its start(); above it the peer goes first
// and T2 is refused (i2c_bus_busy, or i2c_line_held where its read meets
// the peer's SDA fall before the bus monitor registers it) - or waits the
// peer's tenure out and runs after it, both completing one after the
// other (a class of its own, printed, never a fault); AT it the two
// STARTs fall inside each other's detection and the wired AND arbitrates:
// the host whose address has the first 1 where the other has a 0 loses.
// The lag is the two chips' latencies and nothing assumed: a coarse pass
// (every 32 CLK_PER from 0 to 4096, 171 us at 24 MHz, over the peer's
// 40 us lead and both latencies) finds the first lag at which this board
// no longer goes first, and a fine pass sweeps 96 cycles below it to 32 above in
// steps of 4, each way until that way has seen its collision (at most 14
// passes, sized from the measured rate where the passes are counted): this board aiming deaf_addr (above the
// peer's low_addr: a collision is this board's i2c_arb_lost, the peer's
// write completing to its address NACK - nobody holds low_addr while the
// peer's client is off and this board's is not started) and aiming 0x08
// (below it: the peer's ARBLOST, this board's T2 completing to its
// address NACK). A collision is a window of a few cycles in a sweep of
// 32 lags: its count is printed with the attempts it came from, the
// rate; the verdict asks for one at least, each way, and no attempt the
// classification cannot name.

/// Spin 4 x n CLK_PER cycles (an SBIW and a taken BRNE a turn), n >= 1.
[[gnu::always_inline]] inline void spin4(uint16_t n) {
    __asm__ __volatile__("1: sbiw %0, 1\n\tbrne 1b" : "+w"(n));
}

struct RaceRun {
    uint8_t t1 = 0xEE;
    uint8_t t2 = 0xEE;
    bool rep = false;
    twilink::Report r{};
};

/// The peer's `arb` deadline: its Host::init, the rendezvous (T1 follows
/// 2 ms after the ack), the 40 us lead, its write's 0.1 ms - 20 ms is an
/// order of magnitude over it; this board waits it out and 10 ms more
/// before asking for the report.
constexpr uint16_t race_peer_ms = 20;

RaceRun race_once(uint8_t t2_addr, uint16_t lag_cycles) {
    RaceRun x{};
    isr_mode = false;
    if (!host_polled()) return x;
    twilink::Params a{};
    a.count = 1;
    a.ms = race_peer_ms;
    a.addr = twilink::low_addr;
    a.target = twilink::low_addr;   // nobody answers it: the peer's client is off for the action
    a.seed = 0x40;
    a.pattern = twilink::pattern_counting;
    a.aux16 = 40;                   // its START 40 us after T1's Stop
    a.flags = twilink::flag_host | twilink::flag_after_stop;
    if (!peer_action(Op::arb, a)) return x;
    wait_ms(2);                     // the peer's host up and watching
    tx_buf[0] = 0xA1;
    tx_buf[1] = 0xA2;
    cli();
    host_done = false;
    isr_mode = true;
    T::enable_read_interrupt(true);
    T::enable_write_interrupt(true);
    sei();
    if (Host::start({twilink::deaf_addr, lend<Lease::reply>(tx_buf), 1, {}, 0, {}})) {
        x.t1 = Host::status();
    } else if (brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(10))) {
        x.t1 = Host::status();
        // The lag counts from T1's Stop on the wire, the event the peer
        // watches too: the completion is told when the Stop is commanded,
        // so the bus is polled bare to Idle first - bounded at 2000 turns,
        // each at least three cycles (the status load, the compare, the
        // branch), so over 250 us, twenty times a Stop's 10 us at 100 kHz.
        for (uint16_t turn = 0; turn < 2000u && T::bus_state() != TwiBusState::idle; ++turn) {
        }
        if (lag_cycles >= 4u) spin4(static_cast<uint16_t>(lag_cycles / 4u));
        cli();
        host_done = false;
        sei();
        if (Host::start({t2_addr, lend<Lease::reply>(tx_buf + 1), 1, {}, 0, {}})) {
            x.t2 = Host::status();
        } else if (brio::wait_ticks<P>([] { return host_done; }, brio::ticks_from_ms<P>(10))) {
            x.t2 = Host::status();
        }
    }
    isr_mode = false;
    T::enable_read_interrupt(false);
    T::enable_write_interrupt(false);
    wait_ms(race_peer_ms + 10u);
    if (x.t2 == 0xEE) T::recover();   // a tenure left unanswered: the engine back to Idle
    x.rep = peer_report(x.r);
    return x;
}

enum class Race : uint8_t { here_first, there_first, lost_here, lost_there, sequential, broken };

Race classify(const RaceRun& x) {
    if (x.t1 != i2c_nack_addr || !x.rep || (x.r.flags & twilink::report_host_ran) == 0u) return Race::broken;
    const uint8_t peer = x.r.mstatus;
    const bool peer_lost = (x.r.flags & twilink::report_arblost) != 0u;
    const bool peer_refused = peer == i2c_bus_busy || peer == i2c_line_held;
    const bool here_refused = x.t2 == i2c_bus_busy || x.t2 == i2c_line_held;
    if (x.t2 == i2c_arb_lost && peer == i2c_nack_addr && !peer_lost) return Race::lost_here;
    if (here_refused && peer == i2c_nack_addr && !peer_lost) return Race::there_first;
    if (x.t2 == i2c_nack_addr && peer_lost) return Race::lost_there;
    if (x.t2 == i2c_nack_addr && peer_refused) return Race::here_first;
    // Both tenures complete, one after the other, nobody losing: a START
    // that met the other's tenure waited it out (this host's start() on a
    // Busy bus watches the lines before it answers, judge_busy(); and
    // either START parks when the other lands between its bus check and its
    // address write). Not a collision, not a fault: counted apart.
    if (x.t2 == i2c_nack_addr && peer == i2c_nack_addr && !peer_lost) return Race::sequential;
    return Race::broken;
}

void tx_race() {
    print(serial, "x the race behind one STOP against a SAM C21 peer: the host's i2c_arb_lost", crlf);
    quiesce();
    verdict("link up", link_up());
    if (const uint8_t kind = peer_kind(); kind != twilink::peer_samc21) {
        print(serial, "  the peer is of kind ", kind, crlf);
        bench.skip("the race is staged against a SAM C21 peer (an AVR peer: letter n)");
        quiesce();
        return;
    }
    uint16_t cross = 0;
    uint8_t coarse_broken = 0;
    const Race at0 = classify(race_once(twilink::deaf_addr, 0));
    for (uint16_t lag = 32; lag <= 4096u && cross == 0u; lag = static_cast<uint16_t>(lag + 32u)) {
        const Race k = classify(race_once(twilink::deaf_addr, lag));
        if (k == Race::broken) ++coarse_broken;
        if (k != Race::here_first && k != Race::broken) cross = lag;   // the crossing: no longer this board's first
    }
    print(serial, "  the coarse pass: this board first at lag 0 ", at0 == Race::here_first ? "yes" : "NO",
          ", no longer first from a lag of ", cross, " cycles (", coarse_broken, " broken)", crlf);
    uint16_t count[2][6] = {};
    uint16_t attempts[2] = {0, 0};
    // THE PASSES' COUNT, from the rate measured on the AVR128DB64 against a
    // SAM C21 (ten runs of four passes, 132 attempts a direction each):
    // lost here 24 of 1320, lost there 21 of 1320 - the lower, p = 0.0159,
    // sizes both. A direction stops at the end of the pass that saw its
    // collision, and gives up after 14 passes of 33 lags, 462 attempts:
    // (1 - p)^462 = e^(462 x ln 0.9841) = e^-7.4 = 6e-4, under 1e-3 for a
    // direction that never sees one. At some 70 ms an attempt, two passes
    // a direction are the typical letter (5 s), the cap's worst 65 s: by
    // name with brio run's --timeout 120.
    constexpr uint8_t max_passes = 14;
    const uint32_t t_fine = P::now();
    if (cross != 0u) {
        const uint16_t from = cross > 96u ? static_cast<uint16_t>(cross - 96u) : 0u;
        for (uint8_t dir = 0; dir < 2; ++dir) {
            const uint8_t t2_addr = dir == 0 ? twilink::deaf_addr : uint8_t{0x08};
            const uint8_t hit = dir == 0 ? static_cast<uint8_t>(Race::lost_here)
                                         : static_cast<uint8_t>(Race::lost_there);
            for (uint8_t pass = 0; pass < max_passes && count[dir][hit] == 0u; ++pass) {
                for (uint16_t lag = from; lag <= cross + 32u; lag = static_cast<uint16_t>(lag + 4u)) {
                    const RaceRun x = race_once(t2_addr, lag);
                    const Race k = classify(x);
                    ++count[dir][static_cast<uint8_t>(k)];
                    ++attempts[dir];
                    if (k == Race::broken) {
                        print(serial, "    broken at lag ", lag, ": T1 ", hex(x.t1), " T2 ", hex(x.t2),
                              ", the peer's status ", hex(x.r.mstatus), " flags ", hex(x.r.flags), crlf);
                    }
                }
            }
        }
    }
    const uint32_t fine_ms = (P::now() - t_fine) * 1000u / P::ticks_per_second;
    print(serial, "  the fine passes took ", fine_ms, " ms", crlf);
    for (uint8_t dir = 0; dir < 2; ++dir) {
        print(serial, "  aiming ", hex(dir == 0 ? twilink::deaf_addr : uint8_t{0x08}), ", ", attempts[dir],
              " attempts: this board first ", count[dir][0], ", the peer first ", count[dir][1],
              ", COLLISIONS lost here ", count[dir][2], ", lost there ", count[dir][3],
              ", one after the other ", count[dir][4], ", broken ", count[dir][5], crlf);
    }
    verdict("the two hosts' latencies cross: at lag 0 this board's T2 goes first, from some lag "
            "it does not (the peer first, or the two one after the other)",
            at0 == Race::here_first && cross != 0u && coarse_broken == 0u);
    verdict("A LIVE COLLISION, LOST HERE: aiming above the peer's address, an attempt inside the "
            "window answered i2c_arb_lost while the peer's write completes",
            count[0][2] != 0u && count[0][3] == 0u && count[0][5] == 0u);
    verdict("A LIVE COLLISION, LOST THERE: aiming below it, the peer reports ARBLOST while this "
            "board's tenure completes - the wired AND decides by the address",
            count[1][3] != 0u && count[1][2] == 0u && count[1][5] == 0u);
    isr_mode = false;
    verdict("and the bus is whole after the races: a command round trip is clean", link_up());
    peer_settle();
    quiesce();
}

// ---- the menu ----------------------------------------------------------------

void register_tests() {
    if constexpr (brio::test_letters_carry_any("klmnopqrstx")) {
        bench.peer_proof(link_up, "the TWI link (twi_peer's ping)");
    }
    bench.letter('a', "routes", ta_routes);
    bench.letter('b', "bus speeds", tb_speeds);
    bench.letter('c', "combined and dual loops", tc_loops);
    bench.letter('d', "address match", td_addresses);
    bench.letter('e', "the chapter's cases", te_cases);
    bench.letter('f', "smart modes", tf_smart);
    bench.letter('g', "quick command", tg_quick);
    bench.letter('h', "bus state and the injector", th_busstate);
    bench.letter('i', "isr bodies", ti_interrupts);
    bench.letter('j', "rebase and the arbiter", tj_rebase);
    bench.letter('w', "a write into a foreign tenure refused; unstick() against a held clock",
                 tw_bus_error_and_held_clock);
    bench.letter('G', "the client's general call from the injector", tG_general_call);
#if defined(TWI_FMEN_bm)
    bench.letter('u', "the AVR EA's SCL duty (FMEN)", tu_scl_duty);
    bench.letter('v', "the AVR EA's time base, SDA hold, OUT, FLUSH", tv_ea_facts);
#endif
    bench.second_letter('k', "bring-up", tk_bringup);
    bench.second_letter('l', "clock stretching", tl_stretch);
    bench.second_letter('m', "NACK injection", tm_nacks);
    bench.second_letter('n', "a START into a foreign tenure refused, the peer's alone", tn_arbitration);
    bench.second_letter('o', "collision S4", to_collision);
    bench.second_letter('p', "bus recovery", tp_recovery);
    bench.second_letter('q', "the reserved addresses refused, a quick command", tq_reserved);
    bench.second_letter('r', "the three speeds", tr_speeds);
    bench.second_letter('s', "rebase", ts_rebase);
    bench.second_letter('t', "the timed bus", tt_timed);
    bench.second_letter('x', "the race behind one STOP: the host's i2c_arb_lost (a SAM C21 peer)", tx_race);
}

void help() {
    print(serial, "test_avr_twi: z = the single-board letters, y = the two-board ones (the peer "
                  "board running twi_peer)", crlf);
    bench.menu();
#if defined(TWI1)
    print(serial, "  ONE open-drain bus, three taps of this board: PA2/PA3 (the host and "
                  "the combined client), PC2/PC3 (the DUAL client, and the bit-bang "
                  "injector of tests h and n while Dual mode is off) and PB2/PB3; the "
                  "peer board taps it with its own PA2/PA3. 1.5k pull-ups to +5 V; TWI1 stays "
                  "disabled.", crlf);
#else
    print(serial, "  ONE open-drain bus, three taps of this board: PA2/PA3 (the host and "
                  "the combined client), PC2/PC3 (the DUAL client, and the bit-bang "
                  "injector of tests h and n while Dual mode is off) and PB2/PB3; the "
                  "peer board taps it with its own pair. 1.5k pull-ups to +5 V; the part "
                  "has no TWI1.", crlf);
#endif
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }

ISR(TWI0_TWIM_vect) {
    host_ints = host_ints + 1;
    if (!isr_mode) {
        // Never expected: the polled tests keep RIEN/WIEN down. Silence
        // the source rather than storm.
        T::enable_read_interrupt(false);
        T::enable_write_interrupt(false);
        return;
    }
    host_entry_status = T::host_status();
    if (Host::isr()) {
        host_done = true;
        host_completions = static_cast<uint8_t>(host_completions + 1u);
        if (bus_mode) post<Bus>(TransferDone{Host::status()});
        if (timed_mode) post<TimedBus>(TransferDone{Host::status()});
    }
}

ISR(TWI0_TWIS_vect) { service_client<Client>(); }

ISR(RTC_PIT_vect) { Ticker::pit(); }

ISR(TCB0_INT_vect) {
    const uint16_t t = meter_mode == 0 ? SclFreq::period_ticks() : SclLow::width_ticks();
    meter_caps = meter_caps + 1;
    if (meter_caps <= 2) return;        // the arming capture is not traffic
    if (t < meter_min) meter_min = t;
    if (t > meter_max) meter_max = t;
    const uint8_t k = meter_logged;
    if (meter_mode == 0 && k < meter_log_size) {
        meter_log[k] = t;
        meter_logged = static_cast<uint8_t>(k + 1u);
    }
}

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();       // the kernel's tick: every time-out of the suite counts it
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    print(serial, crlf, "test_avr_twi - TWI/I2C test suite (board ", board,
          ", clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
          at24 ? " 24 MHz, silicon rev " : " 20 MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
    (void)wire_sane(true);
    register_tests();
    help();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
