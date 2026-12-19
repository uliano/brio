// test_avr_serial - the USART test SUITE for the AVR DA/DB/EA target, in
// two halves.
//
// SINGLE BOARD (a..i, I, T, R, H, N, C, D, E, `z`): instance and route handling (including
// the pinless NONE route and the teardown), the whole frame-format matrix
// through the internal loop-back, the receive FIFO's overflow, the
// multiprocessor filter, the TXC/DRE semantics, an ELECTRICAL check of
// the fractional baud generator (the start bit measured by a TCB
// through the event system), the clock commit, auto-baud and Host SPI;
// then the Uart task's own two contracts - errors injected into a stream
// cost exactly the frames they hit (I), tx_idle() is the wire's,
// timed on the pad (T), and a clock change after release() waits for
// nothing the released port still holds (R); and the two refusals that
// never wait - a baud change answered busy under a queued run and made
// once the wire is idle, judged by the run's content round the loop-back
// (C), and a dynamic clock's switch answered busy under the console's own
// line and made once the console is idle (D), both util/test_rate.hpp's
// letters; and the forced commit after a clock failure the detector's
// test bit stages (E, on the DB and the EA); and the transmit ring's room
// and edge with the platform's in_handler() (H, util/test_tx_room.hpp);
// and a clock round a polled task's baud refuses, the task's generator
// timed unchanged after it, and one each synchronous host's XCK ceiling
// refuses (N).
// Every lower-case letter was taken, hence the capitals.
//
// THE RATE ON THE WIRE, which a loop alone cannot tell (both ends share
// one BAUD register): every single-board letter that moves frames also
// times a run of them on the ruler (TCB1 + TCB2 cascaded at CLK_PER)
// from the first store to the last stop bit's end, against the run's
// length at the rate ASKED, and judges the reading in thousandths, +-1 %
// (the generator's rounding and the run's fixed cost) - b every one of the 36 formats at 115200 (the frame's length:
// parity and stop bits really sent) and USART0, USART1 and USART3 each on
// its own generator (on a 64-pin part USART4's ALT1 and USART5's two
// routes too); c 8N1 and d nine data bits at 115200; e 8N1 at 9600;
// f every rung from the register's floor (1465 baud) through every rate
// the two-board matrix k sets to both ceilings (1.5 Mbaud, and 3 Mbaud at
// CLK2X); g through the task at 24, 12 and 24 MHz again; h at the BAUD
// auto-baud learned, against the sender's 19200; i XCK in Host SPI mode
// at 1 MHz; I and T through the task's transmit path. Letter a moves no
// frame. The two-board letters' rates are all rungs of f, on the same
// generator.
//
// TWO BOARDS (j..u and w, `y`): a second board runs `usart_peer` and is
// driven IN BAND over the very link under test (protocol:
// usart_link.hpp) -
// the baud and frame matrices cross the wire, errors are injected on
// purpose, a cycle-counted bit-banger makes waveforms no clean UART can
// produce, a foreign clock feeds auto-baud, the synchronous roles run
// on a real XCK, RS-485's XDIR guard time is measured, IRCOM's pulses
// are proven on the wire, and the loop-back receiver is asked whether
// it can hear an external driver on its own TXD pad.
//
// Reference test of avrxt/usart.hpp (docs/avrxt/usart.md): keep it
// passing.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console on
// USART2 ALT1 (PF4/PF5) at 460800 - USART2 is never reconfigured here.
// The RTC PIT drives brio::Ticker, the kernel tick (1024 Hz on CLK_RTC,
// which no letter touches): every time-out here is a wait on it
// (util/test_wait.hpp's wait_ticks), and every two-board bound is
// milliseconds.
//
// Wires: the single-board half needs none - everything that needs a
// loop-back runs on USART4 at its default position (TXD PE0, RXD PE1,
// XCK PE2) with LBME, and the internal loop-back is taken at the TXD
// PAD, so a pinless route receives nothing (measured, and what
// usart.hpp refuses). The two-board half needs the crossed pair - this
// board's PE0 to the peer's PE1, PE1 to the peer's PE0, PE2 to PE2,
// GND to GND - with `usart_peer` flashed on the peer. Test `w` wants a
// shared wire on this board's TXD pad: a single PE0-PE0 wire to an avrxt
// peer, or the crossed pair itself against a samc21 peer, which puts its
// single wire on this board's TXD pad by itself (its RXD pin meets PE0);
// it is NOT part of `y`.
// USART0's default route is NOT usable on this board: TXD would be PA0,
// the 24 MHz crystal pin. The per-instance loop-back smoke therefore
// uses USART0 ALT1 (PA4/PA5), USART1 default (PC0/PC1) and USART3 ALT1
// (PB4/PB5); on this bench PC0 and PB4 are traffic LEDs (harmless) and
// PA4 doubles as SPI0 MOSI and traffic button 2 - do not hold a button
// down while test b runs.
//
// THE AVR EA (DS40002443A ch. 25, the DB's USART register for register,
// a route table of another shape - 17.3.3/17.3.4). No USART reaches PORTE
// there, so THE LINK - every loop-back letter and the two-board half - is
// USART1 on ALT1: TXD PC4, RXD PC5, XCK PC6, XDIR PC7, which the AVR64EA48
// board jumpers onto PE0..PE3 (board.hpp's board::pc_pe_jumpers), the
// same four nets to the peer; the PE pads stay inputs, one driver a net.
// The instance smoke is USART0 ALT1 and USART1 DEFAULT (there is no
// USART3), letter a reads every USART0/USART1 route back in USARTROUTEA,
// and letter F - the EA's own - asks whether SFDEN set in Active mode
// corrupts a frame (the DB's 2.16.2, absent from DS80001048D). Every rate
// and bound derives from SysClock::hz: 20 MHz on that board.
//
// Commands: ? for the menu, z = all single-board, y = all two-board.

// Its groups (the line below; docs/avrxt/README.md, "The group axis")
// are the images a board type of the split tier builds it as, held to
// the ATmega4809's 48 KB: the single-board set in one, the two-board set
// in two halves with the by-name letters in the second - and N, a
// single-board letter, beside the first half, the first image left under
// 5 % of the tier with it. The 128 KB DA and DB build one image.
//
// build: boards = db48,db64,da48,ea48
// build: groups = abcdefghiITRHF,jklmnopqN,rstuvwxBCDE
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "kernel/time.hpp"
#include "util/print.hpp"
#include "util/test_rate.hpp"
#include "util/test_tx_room.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "usart_link.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;

/// The clock in MHz and whether it is the DA/DB boards' 24 MHz (the AVR
/// EA board runs 20): every clock-dependent figure below derives from
/// SysClock::hz, the strings name one or the other.
constexpr bool at24 = SysClock::hz == 24'000'000u;
static_assert(at24 || SysClock::hz == 20'000'000u, "the strings below name 24 or 20 MHz");

using U0 = Usart<0>;
using U1 = Usart<1>;
#if defined(USART3)
using U3 = Usart<3>;
#endif
#if defined(USART5)   // the 64-pin packages
using U5 = Usart<5>;
#endif

/// THE LINK: the USART whose pads are the board-to-board wires PE0..PE3.
/// On the AVR DA/DB it is USART4 at its default route (TXD PE0, RXD PE1,
/// XCK PE2, XDIR PE3). The AVR EA has no USART on PORTE: there it is
/// USART1 on ALT1 (TXD PC4, RXD PC5, XCK PC6, XDIR PC7), which this board
/// jumpers onto PE0..PE3 (board.hpp's board::pc_pe_jumpers) - the same
/// four nets, each with one driver: the PE pads stay inputs throughout.
constexpr bool link_on_porte = usart_count >= 5;
static_assert(link_on_porte || board::pc_pe_jumpers,
              "the link reaches the board-to-board wires through the PC4..PC7 jumpers");
constexpr uint8_t link_n = link_on_porte ? 4 : 1;
constexpr UsartRoute link_route = link_on_porte ? UsartRoute::def : UsartRoute::alt1;
constexpr char link_port = link_on_porte ? 'E' : 'C';
constexpr uint8_t link_pin0 = link_on_porte ? 0 : 4;
using Ul = Usart<link_n>;
#if defined(USART4)
#define LINK_USART "USART4"
#define LINK_TXD "PE0"
#define LINK_RXD "PE1"
#define LINK_XCK "PE2"
#define LINK_XDIR "PE3"
#else
#define LINK_USART "USART1 ALT1"
#define LINK_TXD "PC4"
#define LINK_RXD "PC5"
#define LINK_XCK "PC6"
#define LINK_XDIR "PC7"
#endif

using TxPin = Pin<link_port, link_pin0>;                                    // the link's TXD
using RxPin = Pin<link_port, static_cast<uint8_t>(link_pin0 + 1u)>;         // its RXD
using XckPin = Pin<link_port, static_cast<uint8_t>(link_pin0 + 2u)>;        // its XCK
using ChTx = EventChannel<4>;              // PORTE/PORTF pin events: channels 4-5 (any, on the EA)

// The start-bit meter: a TCB measuring the LOW pulse on the TX line.
using T0 = Tcb<0>;
using Meter = PulseWidthMeter<T0>;
// TCB0's vector writes the isr_ cells; a letter reads them only through
// copy_meter(), which copies both whole in one masked section (util/
// test_wait.hpp's whole_of(): two-byte values a capture landing between
// their loads would tear) into last_width and captures, the copies it
// prints and judges. wait_captures() takes the copy when it returns.
volatile uint16_t isr_last_width = 0;
volatile uint16_t isr_captures = 0;
uint16_t last_width = 0;
uint16_t captures = 0;
struct Seen { uint16_t w, n; };
void copy_meter() {
    const Seen c = brio::whole_of<AvrPlatform>([] { return Seen{isr_last_width, isr_captures}; });
    last_width = c.w;
    captures = c.n;
}

// THE RULER of the wire-time verdicts (docs/design/benchmark.md, the
// family's row): TCB1 and TCB2 cascaded into one 32-bit count of CLK_PER
// cycles, the carry on event channel 2 and the snapshot on channel 3 -
// a timer pair and two channels nothing else in this suite touches. A
// read is a software pulse and two captures, some thirty cycles; one
// cycle is the ruler's tick.
using RulerLo = Tcb<1>;
using RulerHi = Tcb<2>;
using Ruler = CascadedCounter<RulerLo, RulerHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<3>;

void ruler_up() {
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Ruler::reset();
}

void ruler_down() {
    RulerLo::disable();
    RulerHi::disable();
    ChCarry::off();
    ChSnap::off();
}

/// The cascaded pair as a CycleRuler (util/bench.hpp), for the spans read
/// with util/test_wait.hpp's verbs: valid while ruler_up() has it running
/// and CLK_PER is the board clock (letters e and B; g and t, which halve
/// the clock, time their runs with Ruler::read() and their own hz).
struct Cycles {
    static uint32_t now() { return Ruler::read(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

// The transport task, used only by the commit test (its ISRs are bound
// unconditionally; they are harmless while USART4 is configured as a
// bare resource, because the resource never enables those interrupts).
using UlTx = Uart<link_n, link_route, 32, 32>;
/// A polled task on the same instance, letter R's last leg: listed after
/// the Uart, so a commit it should not make would land last.
using UlPolled = OneWire<link_n, link_route>;
/// The two synchronous hosts on the same instance, letter N's XCK legs:
/// users of the clock whose ceiling, XCK at CLK_PER / 2, is a rate's.
using DynClock = DynamicClock<SysClock, Serial, UlTx, Meter, UlPolled, MspiHost<link_n, link_route>,
                              SyncHost<link_n, link_route>>;
using DynClockRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, DynClock>>;   // its one switch: a clock round

/// z runs the single-board letters, y the two-board ones; v, w and x are
/// run by name. The table holds every letter of the suite where the
/// image carries them all, a group's where it carries one group.
///
/// suite_keys is every key register_tests() registers, under the same
/// conditions: the whole suite's table is sized from it, and every
/// registration names its key through key<>(), which fails the build for
/// a key missing here - so the table cannot be too small for the suite.
constexpr char suite_keys[] = "abcdefghiITRHN"
#if !defined(USART4)
                              "F"
#endif
                              "jklmnopqrstuvwxBCD"
#if defined(CLKCTRL_CFDEN_bm)
                              "E"
#endif
    ;
constexpr bool suite_lists(char k) {
    for (const char c : suite_keys) {
        if (c == k) {
            return true;
        }
    }
    return false;
}
template <char K>
constexpr char key() {
    static_assert(suite_lists(K), "test_avr_serial: a registered key missing from suite_keys");
    return K;
}
constexpr uint8_t letters_max = test_letters == nullptr ? static_cast<uint8_t>(sizeof suite_keys - 1u)
                                                        : test_letters_default_max();
/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("jklmnopqrstuB", 'y');
TwoKeyTestBench<Serial, second_key, letters_max> bench;
/// The wire the peer proof and every letter's own check name.
constexpr char peer_wire[] = "the USART link (usart_peer's ping)";

/// A leg the peer REFUSED (usart_link.hpp: report_cfg_failed, a
/// capability it has not got) is skipped, never judged: peer_report()
/// raises this when it reads the refusal, every verdict of the leg after
/// it is a skip (TestBench::skip(), counted apart from passes and
/// fails), and the next peer_act() - or the next letter - lowers it. A
/// sweep over several legs raises it again for its closing verdict when
/// any of its legs was refused.
bool leg_refused = false;

void verdict(const char* name, bool ok) {
    if (leg_refused) {
        bench.skip(name);
        return;
    }
    bench.verdict(name, ok);
}
void verdict(const char* a, const char* b, bool ok) {
    if (leg_refused) {
        bench.skip(a, b);
        return;
    }
    bench.verdict(a, b, ok);
}

/// The kernel tick's platform: every time-out of the suite counts its
/// ticks (util/test_wait.hpp's wait_ticks; main() starts the tick).
using P = AvrPlatform;

/// Every queued console byte off the wire, bounded on the kernel tick
/// (the TCBs belong to the letters): false on a wedged console.
bool console_drain() {
    return brio::wait_ticks<P>([] { return Serial::tx_idle(); }, brio::ticks_from_ms<P>(200));
}

/// A switch of the dynamic clock from a letter: the console - one of the
/// clock's users, kept busy by the letter's own prints - drained first,
/// then the switch once, its answer judged (docs/design/clock.md: a user
/// with a byte in flight answers busy and nothing moves).
bool switched(uint32_t hz) {
    (void)console_drain();
    return DynClockRounds::set(hz) == brio::RateChange::done;
}

/// The rate in force judged on the silicon: the main prescaler read back
/// (MCLKCTRLB) is the one `hz` needs - /1 for the board rate, /2 for half
/// of it - and the clock's record agrees. False, the console drained, the
/// board put back at its rate (DynClock::init(), the console's BAUD written
/// for it by hand) and the letter's to end: a red leaves no later letter
/// at another rate.
bool on_rate(uint32_t hz) {
    const ClockDiv want = hz == SysClock::hz ? ClockDiv::div1 : ClockDiv::div2;
    const bool ok = MainClock::prescaler() == want && DynClock::hz() == hz;
    verdict(hz == SysClock::hz ? "the main prescaler reads back /1 (the board rate), the clock's record too"
                               : "the main prescaler reads back /2 (half the rate), the clock's record too",
            ok);
    if (!ok) {
        (void)console_drain();   // the failed verdict off the wire before the clock and BAUD move
        (void)DynClock::init();
        Serial::commit(SysClock::hz);
        print(serial, "  the board put back at its rate; the letter ends here", crlf);
    }
    return ok;
}

/// The drain a timed window opens with, acted on: a console that did not
/// drain fails a verdict, and the window is not opened.
bool drained_for_window() {
    if (console_drain()) return true;
    verdict("the console drained before the timed window", false);
    return false;
}
bool near(int32_t a, int32_t b, int32_t tol) {
    const int32_t d = a > b ? a - b : b - a;
    return d <= tol;
}

/// Everything back to a known quiet state: USART0/1/3/4 released (pins
/// handed to PORT), the meter and its channels off - USART3 where the
/// part has it (the AVR EA carries USART0..2, the link its USART1).
/// The link's polled tasks are released through their own release(), not
/// the instance's alone: a task keeps the rate it was started at until
/// then (avrxt/usart.hpp's UsartTaskBase), and three of them are users of
/// DynClock - one a letter left bound would answer every later round for
/// that rate against the mode of whatever owns the instance next, and
/// commit its BAUD over that owner's. The one-wire task's release covers
/// every asynchronous task of the link (RS-485, auto-baud), whose rate is
/// the same word, and the synchronous host's the synchronous client's.
void quiesce() {
    U0::release();
    U1::release();
#if defined(USART3)
    U3::release();
#endif
    UlPolled::release();
    MspiHost<link_n, link_route>::release();
    SyncHost<link_n, link_route>::release();
    Ul::release();
    T0::disable();
    T0::enable_capt_interrupt(false);
    ChTx::off();
    EventChannel<5>::off();
    ruler_down();
    isr_captures = 0;      // the vector is off: T0 disabled, its interrupt down
    isr_last_width = 0;
    captures = 0;
    last_width = 0;
}

/// USART4 in internal loop-back on its default route: the transmitter
/// feeds the receiver through the TXD pad (PE0 also carries the frames
/// out to the neighbour board's input, which is harmless).
bool lbme4(const UsartFormat& f, uint32_t baud, UsartRxMode rx = UsartRxMode::normal,
           bool mpcm = false) {
    const uint16_t r = usart_baud_reg(SysClock::hz, baud, usart_samples(UsartMode::async, rx));
    if (r == 0) return false;
    return Ul::init({.route = link_route, .bits = f.bits, .parity = f.parity,
                     .two_stop = f.two_stop, .rx_mode = rx, .baud = r,
                     .loop_back = true, .multiprocessor = mpcm});
}

/// One frame out and back through the loop-back.
std::optional<UsartFrame> roundtrip(uint16_t v) {
    if (!Ul::send(v)) return {};
    return Ul::wait();
}

/// "5N1", "9LE2": the frame format as a label.
char fmt_buf[8];
const char* fmt_name(const UsartFormat& f) {
    uint8_t i = 0;
    fmt_buf[i++] = static_cast<char>('0' + usart_data_bits(f.bits));
    if (usart_is_9bit(f.bits)) {
        fmt_buf[i++] = f.bits == UsartBits::nine_low_first ? 'L' : 'H';
    }
    fmt_buf[i++] = f.parity == UsartParity::none ? 'N'
                 : (f.parity == UsartParity::even ? 'E' : 'O');
    fmt_buf[i++] = f.two_stop ? '2' : '1';
    fmt_buf[i] = 0;
    return fmt_buf;
}

// ---- the rate on the wire ------------------------------------------------------
// A loop cannot tell a wrong rate: the transmitter and the receiver share
// one BAUD register, so a wrong divisor is a slower or a faster loop and
// nothing else. Every letter below that moves frames therefore also times
// A RUN of them on the ruler, from the first store to the last stop bit's
// end (TXCIF, 27.3.2.3), against the run's length AT THE RATE ASKED - never
// at the rate the register produced, which is what a wrong divisor would
// hide - and judges the reading in thousandths. The fractional generator
// rounds BAUD to the nearest 64th of a sample (27.3.2.2.1), at most 0.78 %
// at BAUD = 64, the register's floor (0.16 % at every rung these letters
// ask); the run's fixed cost stays under a thousandth (wire_run()'s
// length), and the reading truncates one more: +-1 %, 990..1010. Both
// ends are the crystal's, and a wrong divisor - a sample count, a clock
// rate - is a factor, not a per cent.

/// A frame's bit periods: the start bit, the data, the parity, the stops.
uint8_t frame_bits(const UsartFormat& f) {
    return static_cast<uint8_t>(1u + usart_data_bits(f.bits) +
                                (f.parity != UsartParity::none ? 1u : 0u) + (f.two_stop ? 2u : 1u));
}

/// `frames` frames of `bits` bit periods at `baud`, in cycles of a
/// CLK_PER at `hz` - the run's length at the rate asked.
uint64_t wire_cycles(uint32_t hz, uint32_t baud, uint8_t bits, uint16_t frames) {
    return baud == 0u ? 0u : static_cast<uint64_t>(frames) * bits * hz / baud;
}

uint32_t permille(uint32_t took, uint64_t wire) {
    return wire == 0u ? 0u : static_cast<uint32_t>(1000ull * took / wire);
}

bool wire_ok(uint32_t pm) { return pm >= 990u && pm <= 1010u; }

/// A run long enough that the ruler's tick and the run's fixed cost (the
/// two reads and the TXCIF poll, under a hundred cycles) stay under a
/// thousandth: a hundredth of a second of frames, 16 at least, 1024 at
/// most.
uint16_t run_frames(uint32_t baud) {
    const uint32_t f = baud / 100u;
    return f < 16u ? 16u : (f > 1024u ? 1024u : static_cast<uint16_t>(f));
}

/// The longest frame any letter times - ten bits at the register's floor
/// (baud_floor below: 1221 baud at 20 MHz) - is 8.2 ms: a wait for one
/// frame's DREIF gets more than twice that.
constexpr uint32_t frame_wait_ms = 22;

/// Through the RESOURCE: `frames` copies of `value` stored the moment
/// DREIF rises, TXCIF cleared behind the LAST store - masked with it, so
/// an interrupt between the two cannot let the run end and the clear wipe
/// the edge - and the ruler read when it rises. What a loop brings back
/// is flushed after it. 0 when the run never ended, or the console did
/// not drain before it. The loop is the suite's own: a frame whose DREIF
/// is already up costs the flag's read (a call of dre_flag() in the
/// release listing) and the store, and one whose DREIF is not up enters
/// the shared wait, bounded on the tick, whose turn is the flag and one
/// read of the tick count - some forty-five cycles. The
/// transmit path is three frames deep (TXDATA, the buffer, the shifter:
/// docs/avrxt/usart.md), so DREIF rises with a frame and more still to
/// shift and the store's lateness is slack, not line time. The resource's
/// send() - out of line, with a 32-bit spin bound and transmit()'s switch
/// on the character size - takes 92 cycles a frame and idles the line at
/// 3 Mbaud (80 a frame; measured), and the generator is what is timed
/// here.
template <typename U, UsartBits B = UsartBits::eight>
uint32_t wire_permille(uint32_t baud, uint8_t bits, uint16_t frames, uint16_t value = 0x55,
                       uint32_t hz = SysClock::hz) {
    const auto dre = [] { return U::dre_flag(); };
    // What an earlier store still shifts out is not this run's: the
    // buffer empty, then two frames' time.
    if (!brio::wait_ticks<P>(dre, brio::ticks_from_ms<P>(frame_wait_ms))) return 0u;
    delay_us(clock, 2u * bits * 1'000'000u / baud + 10u);
    // And the console quiet: its transmit vector, some hundred cycles an
    // entry, is longer than the slack a frame leaves the loop at the top
    // rates.
    if (!drained_for_window()) return 0u;
    ruler_up();
    U::clear_txc();
    const uint32_t t0 = Ruler::read();
    bool fed = true;
    for (uint16_t i = 1; fed && i < frames; ++i) {
        fed = U::dre_flag() || brio::wait_ticks<P>(dre, brio::ticks_from_ms<P>(frame_wait_ms));
        if (fed) U::template transmit_as<B>(value);
    }
    fed = fed && (U::dre_flag() || brio::wait_ticks<P>(dre, brio::ticks_from_ms<P>(frame_wait_ms)));
    bool done = false;
    if (fed) {
        cli();
        U::template transmit_as<B>(value);
        U::clear_txc();
        sei();
        // The last store's frame and the two ahead of it.
        done = brio::wait_ticks<P>([] { return U::txc_flag(); },
                                   brio::ticks_from_ms<P>(3u * frame_wait_ms));
    }
    const uint32_t took = Ruler::read() - t0;
    ruler_down();
    U::clear_txc();
    U::flush_rx();
    return done ? permille(took, wire_cycles(hz, baud, bits, frames)) : 0u;
}

/// Through the Uart TASK's transmit path: write_bulk() into its ring, one
/// DRE entry a frame, and tx_idle() - TXCIF, which dre() clears behind a
/// run's last byte - for the end. A receiver left on is the caller's to
/// drain.
/// The callers' runs through the task are 1024 frames at 115200 at most:
/// 89 ms, against which the run and its drain get a quarter of a second.
template <typename Port>
uint32_t task_wire_permille(uint32_t baud, uint16_t frames, uint8_t value = 0x55,
                            uint32_t hz = SysClock::hz) {
    uint8_t run[16];
    for (uint8_t& b : run) {
        b = value;
    }
    // What the task still had queued: its 32-byte ring at 115200 is 3 ms.
    if (!brio::wait_ticks<P>([] { return Port::tx_idle(); }, brio::ticks_from_ms<P>(50))) return 0u;
    if (!drained_for_window()) return 0u;
    ruler_up();
    const uint32_t t0 = Ruler::read();
    uint16_t queued = 0;
    // The run into the ring as dre() makes room: bounded, since a DRE
    // vector that never ran would leave write_bulk() taking nothing.
    const bool all_in = brio::wait_ticks<P>(
        [&] {
            const uint16_t want =
                frames - queued < 16u ? static_cast<uint16_t>(frames - queued) : 16u;
            queued = static_cast<uint16_t>(queued + Port::write_bulk({run, want}));
            return queued >= frames;
        },
        brio::ticks_from_ms<P>(250));
    const bool done =
        all_in && brio::wait_ticks<P>([] { return Port::tx_idle(); }, brio::ticks_from_ms<P>(50));
    const uint32_t took = Ruler::read() - t0;
    ruler_down();
    return done ? permille(took, wire_cycles(hz, baud, 10u, frames)) : 0u;
}

/// The reading printed and judged, one line each.
void wire_verdict(const char* what, uint32_t baud, uint16_t frames, uint32_t pm) {
    print(serial, "  ", what, ": ", frames, " frames at ", baud, " baud in ", pm,
          " thousandths of their wire time", crlf);
    verdict("the line runs at the rate asked (+-1 %): ", what, wire_ok(pm));
}

// ---- a: instances, routes, teardown ------------------------------------------

/// Every instance this package has, pinless: the peripheral runs with
/// PORTMUX at NONE, which is what lets the matrix below touch USART0,
/// USART1 and USART3 on a board whose PA0 carries a crystal.
template <typename U>
void pinless_smoke(const char* name) {
    const bool ok = U::init({.route = UsartRoute::none,
                             .baud = usart_baud_reg(SysClock::hz, 115'200u)});
    verdict(name, " pinless init", ok);
    verdict(name, " PORTMUX reads NONE", U::routed() == UsartRoute::none);
    verdict(name, " both directions enabled", U::rx_enabled() && U::tx_enabled());
    U::disable();
    verdict(name, " disable() stops both", !U::rx_enabled() && !U::tx_enabled());
    U::release();
}

#if !defined(USART4)
/// Every route of the AVR EA's USART0 and USART1, read back (below).
template <typename R = UsartRoute>
void ea_route_legs();
#endif

#if defined(USART4)
void ta_instances() {
    print(serial, "a instances and routes (USART0/1/3 pinless, USART4 routed and released)", crlf);
    quiesce();
    pinless_smoke<U0>("USART0");
    pinless_smoke<U1>("USART1");
    pinless_smoke<U3>("USART3");
    pinless_smoke<Ul>("USART4");

    // USART4's default route claims PE0 (TXD, driven) and PE1 (RXD, input).
    const bool ok = Ul::init({.route = link_route,
                              .baud = usart_baud_reg(SysClock::hz, 115'200u)});
    verdict("USART4 default route init", ok);
    verdict("PORTMUX reads DEFAULT", Ul::routed() == UsartRoute::def);
    verdict("TXD PE0 driven as an output", TxPin::is_output());
    verdict("RXD PE1 left an input", !RxPin::is_output());
    verdict("the route table names PE0/PE1/PE2/PE3",
            Ul::txd(UsartRoute::def).port == 'E' && Ul::txd(UsartRoute::def).pin == 0 &&
            Ul::rxd(UsartRoute::def).pin == 1 && Ul::xck(UsartRoute::def).pin == 2 &&
            Ul::xdir(UsartRoute::def).pin == 3);
    // USART4's ALT1 pads are PE4..PE7 (the device headers' route enum),
    // which only the 64-pin packages bond (port_exists() says the port,
    // the data sheets' pinout its upper half): the route is offered
    // exactly where its pads are, at PE4 and up.
    constexpr bool alt1_pads = brio::port_exists('E') && brio::package_pins >= 64u;
    verdict(alt1_pads ? "this package bonds PE4..PE7: USART4 ALT1 offered, TXD on PE4"
                      : "this package bonds no PE4..PE7: no USART4 ALT1",
            Ul::has_route(UsartRoute::alt1) == alt1_pads &&
                (!alt1_pads || (Ul::txd(UsartRoute::alt1).port == 'E' && Ul::txd(UsartRoute::alt1).pin == 4)));
    Ul::release();
    verdict("release() routes back to NONE", Ul::routed() == UsartRoute::none);
    verdict("release() hands PE0 back as an input", !TxPin::is_output());
    quiesce();
}

#else
void ta_instances() {
    print(serial, "a instances and routes (USART0/1 pinless, USART1 ALT1 routed and released, "
                  "every USART0/USART1 route read back)", crlf);
    quiesce();
    pinless_smoke<U0>("USART0");
    pinless_smoke<U1>("USART1");

    // The AVR EA's link: USART1 ALT1 claims PC4 (TXD, driven) and PC5
    // (RXD, input); their jumpered partners PE0/PE1 stay inputs.
    const bool ok = Ul::init({.route = link_route,
                              .baud = usart_baud_reg(SysClock::hz, 115'200u)});
    verdict("USART1 ALT1 (the link) init", ok);
    verdict("PORTMUX reads ALT1", Ul::routed() == UsartRoute::alt1);
    verdict("TXD PC4 driven as an output", TxPin::is_output());
    verdict("RXD PC5 left an input", !RxPin::is_output());
    verdict("the route table names PC4/PC5/PC6/PC7",
            Ul::txd(link_route).port == 'C' && Ul::txd(link_route).pin == 4 &&
                Ul::rxd(link_route).pin == 5 && Ul::xck(link_route).pin == 6 &&
                Ul::xdir(link_route).pin == 7);
    verdict("their jumpered partners PE0..PE3 are inputs: one driver a net",
            !Pin<'E', 0>::is_output() && !Pin<'E', 1>::is_output() &&
                !Pin<'E', 2>::is_output() && !Pin<'E', 3>::is_output());
    Ul::release();
    verdict("release() routes back to NONE", Ul::routed() == UsartRoute::none);
    verdict("release() hands PC4 back as an input", !TxPin::is_output());
    ea_route_legs();
    quiesce();
}

#endif

// ---- b: the frame-format matrix in loop-back ---------------------------------

/// Send a few patterns that exercise every bit of the character size
/// (the ninth included) and check they come back untouched and clean.
bool frame_ok(const UsartFormat& f) {
    const uint8_t bits = usart_data_bits(f.bits);
    const uint16_t mask = static_cast<uint16_t>((1u << bits) - 1u);
    const uint16_t patterns[5] = {
        static_cast<uint16_t>(0x000),
        static_cast<uint16_t>(mask),
        static_cast<uint16_t>(0x155u & mask),
        static_cast<uint16_t>(0x0AAu & mask),
        static_cast<uint16_t>(0x101u & mask),
    };
    for (uint16_t p : patterns) {
        const auto got = roundtrip(p);
        if (!got || !got->clean() || got->data != p) return false;
    }
    return true;
}

/// One instance, one route, 8N1 through its own TXD pad.
template <typename U>
bool smoke(UsartRoute route) {
    if (!U::init({.route = route, .baud = usart_baud_reg(SysClock::hz, 115'200u),
                  .loop_back = true})) {
        return false;
    }
    for (uint8_t k = 0; k < 4; ++k) {
        const uint8_t v = static_cast<uint8_t>(0x5A + k);
        if (!U::send(v)) return false;
        const auto got = U::wait();
        if (!got || !got->clean() || got->data != v) return false;
    }
    U::release();
    return true;
}

/// One instance's own generator on the wire: 1024 frames of 8N1 at
/// 115200 through its loop-back, the instance released after.
template <typename U>
uint32_t instance_permille(UsartRoute route) {
    if (!U::init({.route = route, .baud = usart_baud_reg(SysClock::hz, 115'200u),
                  .loop_back = true})) {
        return 0;
    }
    const uint32_t pm = wire_permille<U>(115'200u, 10u, 1024u);
    U::release();
    return pm;
}

#if !defined(USART4)
/// smoke() with the route read back in the register while it stands:
/// `field()` reads the instance's field, `code` is what it must hold.
template <typename U, typename F>
bool smoke_routed(UsartRoute route, uint8_t code, F field) {
    if (!U::init({.route = route, .baud = usart_baud_reg(SysClock::hz, 115'200u),
                  .loop_back = true})) {
        return false;
    }
    bool ok = field() == code && U::routed() == route;
    for (uint8_t k = 0; ok && k < 4; ++k) {
        const uint8_t v = static_cast<uint8_t>(0xA5 + k);
        ok = U::send(v);
        const auto got = ok ? U::wait() : std::optional<UsartFrame>{};
        ok = ok && got && got->clean() && got->data == v;
    }
    U::release();
    return ok;
}

/// Every route of the AVR EA's USART0 and USART1 (DS40002443A 17.3.3:
/// USARTROUTEA, USART0's field three bits wide at [2:0], USART1's two at
/// [4:3]; USART2 alone in USARTROUTEB), each initialized and read back in
/// the register, then released and read back as NONE. A route whose TXD
/// pad is free runs a loop-back of four frames through it; one whose
/// pads are this board's - USART0 ALT2's PA2/PA3 (the I2C bus) and
/// USART1 ALT2's PD6/PD7 (the analog net) - is routed with both
/// directions off, which claims no pin, and read back alone. USART0's
/// DEFAULT (PA0/PA1, the quartz) is not routed at all, and USART2 is the
/// console: its field is only read.
template <typename R>
void ea_route_legs() {
    if constexpr (requires { R::alt2; R::alt3; R::alt4; }) {
        const auto u0 = [] { return static_cast<uint8_t>(PORTMUX.USARTROUTEA & 0x07u); };
        const auto u1 = [] { return static_cast<uint8_t>((PORTMUX.USARTROUTEA >> 3) & 0x03u); };
        verdict("released, USART0 reads NONE = 5 in USARTROUTEA[2:0] and USART1 NONE = 3 in "
                "[4:3]", u0() == 5u && u1() == 3u);
        verdict("USART2's field is in USARTROUTEB: the console's ALT1, code 1",
                (PORTMUX.USARTROUTEB & 0x03u) == 1u);
        struct Leg {
            uint8_t n;
            R route;
            uint8_t code;
            bool loop;
            const char* name;
        };
        static const Leg legs[] = {
            {0, R::alt1, 1, true, "USART0 ALT1 (TXD PA4)"},
            {0, R::alt2, 2, false, "USART0 ALT2 (PA2/PA3, routed with both directions off)"},
            {0, R::alt3, 3, true, "USART0 ALT3 (TXD PD4)"},
            {0, R::alt4, 4, true, "USART0 ALT4 (TXD PC1)"},
            {1, R::def, 0, true, "USART1 DEFAULT (TXD PC0)"},
            {1, R::alt1, 1, true, "USART1 ALT1 (TXD PC4, the link)"},
            {1, R::alt2, 2, false, "USART1 ALT2 (PD6/PD7, routed with both directions off)"},
        };
        for (const Leg& l : legs) {
            bool ok = false;
            if (l.loop) {
                ok = l.n == 0 ? smoke_routed<U0>(l.route, l.code, u0) : smoke_routed<U1>(l.route, l.code, u1);
            } else {
                const UsartConfig c{.route = l.route, .baud = usart_baud_reg(SysClock::hz, 115'200u),
                                    .rx = false, .tx = false};
                const bool up = l.n == 0 ? U0::init(c) : U1::init(c);
                const uint8_t got = l.n == 0 ? u0() : u1();
                const bool named = l.n == 0 ? U0::routed() == l.route : U1::routed() == l.route;
                if (l.n == 0) U0::release(); else U1::release();
                ok = up && got == l.code && named;
            }
            const bool back = l.n == 0 ? u0() == 5u : u1() == 3u;
            verdict(l.name, l.loop ? ": the code reads back, four frames loop, NONE after release"
                                   : ": the code reads back, NONE after release", ok && back);
        }
    }
}
#endif

void tb_frames() {
#if defined(USART4)
    print(serial, "b frame formats in loop-back on USART4 (default route, 115200)", crlf);
#else
    print(serial, "b frame formats in loop-back on USART1 (ALT1, 115200)", crlf);
#endif
    quiesce();
    const UsartBits sizes[6] = {UsartBits::five, UsartBits::six, UsartBits::seven,
                                UsartBits::eight, UsartBits::nine_low_first,
                                UsartBits::nine_high_first};
    const UsartParity pars[3] = {UsartParity::none, UsartParity::even, UsartParity::odd};
    // Each format's LENGTH on the wire too: 256 frames timed against
    // their bit periods at 115200 - a parity bit or a second stop bit the
    // transmitter did not send would show here and nowhere else.
    bool timed = true;
    uint32_t pm_low = 0xFFFFFFFFu;
    uint32_t pm_high = 0;
    for (UsartBits b : sizes) {
        for (UsartParity p : pars) {
            for (uint8_t s = 0; s < 2; ++s) {
                const UsartFormat f{.bits = b, .parity = p, .two_stop = s != 0};
                if (!lbme4(f, 115'200u)) { verdict("init ", fmt_name(f), false); continue; }
                verdict(LINK_USART " ", fmt_name(f), frame_ok(f));
                uint32_t pm = 0;
                if (b == UsartBits::nine_low_first) {
                    pm = wire_permille<Ul, UsartBits::nine_low_first>(115'200u, frame_bits(f), 256u);
                } else if (b == UsartBits::nine_high_first) {
                    pm = wire_permille<Ul, UsartBits::nine_high_first>(115'200u, frame_bits(f), 256u);
                } else {
                    pm = wire_permille<Ul>(115'200u, frame_bits(f), 256u);
                }
                timed = timed && wire_ok(pm);
                pm_low = pm < pm_low ? pm : pm_low;
                pm_high = pm > pm_high ? pm : pm_high;
            }
        }
    }
    print(serial, "  256 frames of each of the 36 formats in ", pm_low, " to ", pm_high,
          " thousandths of their wire time at 115200", crlf);
    verdict("EVERY FORMAT TAKES ITS FRAME'S LENGTH ON THE WIRE: start, data, parity and stops "
            "at the rate asked, +-1 %", timed);
    // The other instances get an 8N1 pass: same code path, other
    // silicon, and a real TXD pad each (see the header for the routes) -
    // and each its own baud generator, timed on the wire.
    verdict("USART0 ALT1 8N1 loop-back", smoke<U0>(UsartRoute::alt1));
    wire_verdict("USART0", 115'200u, 1024u, instance_permille<U0>(UsartRoute::alt1));
    verdict("USART1 default 8N1 loop-back", smoke<U1>(UsartRoute::def));
    wire_verdict("USART1", 115'200u, 1024u, instance_permille<U1>(UsartRoute::def));
#if defined(USART3)
    verdict("USART3 ALT1 8N1 loop-back", smoke<U3>(UsartRoute::alt1));
    wire_verdict("USART3", 115'200u, 1024u, instance_permille<U3>(UsartRoute::alt1));
#endif
#if defined(USART5)
    // The 64-pin packages' own: USART4's ALT1 (PE4..PE7, which 48 pins do
    // not bond) and USART5 on both its routes (PG0..PG3, PG4..PG7) - each
    // a real TXD pad, each instance its own generator.
    quiesce();
    verdict("USART4 ALT1 8N1 loop-back (PE4)", smoke<Ul>(UsartRoute::alt1));
    wire_verdict("USART4 ALT1", 115'200u, 1024u, instance_permille<Ul>(UsartRoute::alt1));
    verdict("USART5 default 8N1 loop-back (PG0)", smoke<U5>(UsartRoute::def));
    verdict("USART5 ALT1 8N1 loop-back (PG4)", smoke<U5>(UsartRoute::alt1));
    wire_verdict("USART5", 115'200u, 1024u, instance_permille<U5>(UsartRoute::def));
    U5::release();
#endif
    quiesce();
}

// ---- c: the receive FIFO overflows -------------------------------------------

void tc_overflow() {
    print(serial, "c BUFOVF: two buffered frames plus the shift register, then loss", crlf);
    quiesce();
    if (!lbme4({}, 115'200u)) { verdict("init", false); quiesce(); return; }
    // Six frames go out back to back with nothing read.
    for (uint8_t i = 0; i < 6; ++i) {
        (void)Ul::send(static_cast<uint16_t>(0xA0 + i));
    }
    (void)Ul::wait_line_idle();
    delay_us(clock, 500);

    UsartFrame got[8];
    uint8_t cnt = 0;
    while (Ul::rxc_flag() && cnt < 8) {
        got[cnt++] = Ul::receive();
    }
    print(serial, "  drained ", cnt, " frames:");
    for (uint8_t i = 0; i < cnt; ++i) {
        print(serial, " ", hex(got[i].data), got[i].overflow ? "(OVF)" : "");
    }
    print(serial, crlf);
    verdict("three frames survive (two buffered + the shifter)", cnt == 3);
    verdict("the two buffered frames are the two oldest",
            cnt == 3 && got[0].data == 0xA0 && got[1].data == 0xA1);
    // MEASURED, against the obvious reading of a full FIFO: the shift
    // register is NOT frozen at the third frame - it keeps taking new
    // ones while the buffer stays full, so the third read is the LAST
    // frame on the line, not the third one sent.
    verdict("the third is the last frame received, not the third sent",
            cnt == 3 && got[2].data == 0xA5);
    verdict("BUFOVF marks that frame and only that one",
            cnt == 3 && got[2].overflow && !got[0].overflow && !got[1].overflow);

    // Draining is the recovery: the next frame is clean.
    const auto again = roundtrip(0x5A);
    verdict("clean reception again after draining",
            again && again->clean() && again->data == 0x5A);
    wire_verdict("8N1 on the loop", 115'200u, 1024u, wire_permille<Ul>(115'200u, 10u, 1024u));
    quiesce();
}

// ---- d: the multiprocessor filter --------------------------------------------

void td_mpcm() {
    print(serial, "d MPCM: 9-bit address frames pass, data frames are dropped", crlf);
    quiesce();
    const UsartFormat f9{.bits = UsartBits::nine_low_first};
    if (!lbme4(f9, 115'200u, UsartRxMode::normal, /*mpcm=*/true)) {
        verdict("init", false); quiesce(); return;
    }
    (void)Ul::send(0x055);                       // bit 8 = 0: a data frame
    (void)Ul::wait_line_idle();
    delay_us(clock, 300);
    verdict("a data frame is filtered out", !Ul::rxc_flag());

    (void)Ul::send(0x133);                       // bit 8 = 1: an address frame
    const auto addr = Ul::wait();
    verdict("the address frame passes", addr && addr->data == 0x133);

    Ul::multiprocessor(false);                   // "this client is addressed"
    const auto data = roundtrip(0x055);
    verdict("data frames arrive once MPCM is cleared", data && data->data == 0x055);

    Ul::multiprocessor(true);                    // back to listening for addresses
    (void)Ul::send(0x066);
    (void)Ul::wait_line_idle();
    delay_us(clock, 300);
    verdict("filtered again after re-arming MPCM", !Ul::rxc_flag());
    // Nine data bits on the wire: eleven bit periods a frame, data
    // frames the filter drops.
    wire_verdict("9N1 data frames", 115'200u, 1024u,
                 wire_permille<Ul, UsartBits::nine_low_first>(115'200u, frame_bits(f9), 1024u, 0x055));
    quiesce();
}

// ---- e: what DRE and TXC actually mean ---------------------------------------

void te_txc_dre() {
    print(serial, "e DRE = TXDATA accepts, TXC = the line went idle (9600)", crlf);
    quiesce();
    if (!lbme4({}, 9600u)) { verdict("init", false); quiesce(); return; }
    const bool dre_idle = Ul::dre_flag();
    Ul::clear_txc();
    const bool txc_cleared = !Ul::txc_flag();

    // No printing between the writes and the measurement, and the console
    // drained before it: a console line at 460800 lasts longer than a
    // frame at 9600, every flag would already have settled, and the
    // console's transmit vector would land inside the spans.
    //
    // THREE frames are queued, not two: the transmit path is TXDATA, the
    // buffer and the shift register (27.3.2.3), and with only two loaded
    // the "TXDATA is full" state lasts a few dozen CPU cycles - long
    // enough to read once, far too short to survive an interrupt landing
    // in the middle. With all three slots taken DREIF stays low for a
    // whole frame time and the measurement is a fact rather than a race.
    // send() waits for DREIF BEFORE each write, so every frame really
    // lands in its own slot; three bare stores to TXDATA in a row are a
    // race - the second can arrive before the first has been handed on
    // and simply overwrite it.
    //
    // THE SPANS, on the ruler, and their bound derived: DREIF rises when
    // the first frame leaves the shifter and the two behind it move up
    // (docs/avrxt/usart.md: DREIF low a whole frame, TXCIF two more), so
    // from DREIF seen to TXCIF seen the shifter sends the two frames left,
    // twenty bit periods of the BAUD in force. Each end is seen one turn
    // of the poll late - a flag read and a ruler read, some forty cycles -
    // and a tick handler landing in a turn adds about a hundred: a bit
    // period either way (2083 CLK_PER at 20 MHz, 2500 at 24) holds them
    // twenty times over, and a TXCIF at DREIF or one frame after it fails.
    if (!drained_for_window()) { quiesce(); return; }
    ruler_up();
    (void)Ul::send(0xAA);                        // straight through to the shifter
    (void)Ul::send(0x55);                        // into the buffer
    (void)Ul::send(0x3C);                        // into TXDATA: all three slots full
    delay_us(clock, 20);                         // the last write lands
    const bool dre_busy = !Ul::dre_flag();
    const bool txc_busy = !Ul::txc_flag();
    // A frame at 9600 is 1.04 ms: five of them for the first span, ten for
    // the second.
    const std::optional<uint32_t> to_dre =
        brio::cycles_until<Cycles>([] { return Ul::dre_flag(); }, 5'200u);
    const bool txc_at_dre = Ul::txc_flag();
    const std::optional<uint32_t> to_txc =
        brio::cycles_until<Cycles>([] { return Ul::txc_flag(); }, 10'400u);
    ruler_down();
    const uint32_t bit = (static_cast<uint32_t>(Ul::baud_reg()) * Ul::samples()) / 64u;

    verdict("DREIF is set on an idle transmitter", dre_idle);
    verdict("TXCIF cleared by a plain write-one store", txc_cleared);
    verdict("DREIF low with three frames queued", dre_busy);
    verdict("TXCIF still low while shifting", txc_busy);
    print(serial, "  CLK_PER to DREIF: ", to_dre ? *to_dre : 0u, ", then to TXCIF: ",
          to_txc ? *to_txc : 0u, " (two frames are ", 20u * bit, ", a bit ", bit, ")", crlf);
    verdict("DREIF returns while the line is still busy", to_dre.has_value() && !txc_at_dre);
    verdict("TXCIF once the last frame has left: two frames after DREIF, within a bit",
            to_txc.has_value() && *to_txc + bit >= 20u * bit && *to_txc <= 21u * bit);

    const auto a = Ul::poll();
    const auto b = Ul::poll();
    const auto c = Ul::poll();
    verdict("all three frames arrived",
            a && b && c && a->data == 0xAA && b->data == 0x55 && c->data == 0x3C);
    Ul::clear_txc();
    wire_verdict("8N1 on the loop", 9600u, run_frames(9600u),
                 wire_permille<Ul>(9600u, 10u, run_frames(9600u)));
    quiesce();
}

// ---- f: the baud generator, measured on the wire ------------------------------
// TXD is driven out on PE0 and read back through the event system into
// a TCB in pulse-width mode: with a stream of 0xFF frames the start bit
// is the only low pulse on the line, so the measured low time IS one
// bit time. INVEN is deliberately NOT used (it would invert the
// physical line, not just the measurement): the TCB's own edge
// selection measures the low pulse.

void clear_captures() {
    cli();
    isr_captures = 0;
    isr_last_width = 0;
    sei();
    captures = 0;
    last_width = 0;
}

/// Wait for `n` captures of the meter, for at most `ms` milliseconds on
/// the kernel tick (a constant, so the conversion folds).
template <uint16_t ms>
bool wait_captures(uint16_t n) {
    const bool met = brio::wait_ticks<P>([n] { return brio::whole<P>(isr_captures) >= n; },
                                         brio::ticks_from_ms<P>(ms));
    copy_meter();
    return met;
}

void measure_baud(uint32_t baud, bool clk2x) {
    const uint8_t s = usart_samples(UsartMode::async,
                                    clk2x ? UsartRxMode::clk2x : UsartRxMode::normal);
    const uint16_t reg = usart_baud_reg(SysClock::hz, baud, s);
    if (reg == 0) { verdict("baud not expressible", false); return; }
    // The receiver stays off: PE1 hangs on the neighbour board's input.
    const bool ok = Ul::init({.route = link_route,
                              .rx_mode = clk2x ? UsartRxMode::clk2x : UsartRxMode::normal,
                              .baud = reg, .rx = false});
    if (!ok) { verdict("init", false); return; }
    Meter::init(clock, ChTx{}, TcbClock::div1, /*low=*/true);
    clear_captures();
    for (uint16_t i = 0; i < 200 && brio::whole<P>(isr_captures) < 8; ++i) {
        (void)Ul::send(0xFF);
    }
    (void)wait_captures<200>(8);   // judged below: the verdict asks for 8 captures
    const uint16_t w = last_width;
    // Nominal bit time in tenths of a CLK_PER tick: S x BAUD / 64.
    const uint32_t exp10 = (static_cast<uint32_t>(reg) * s * 10u) / 64u;
    const uint32_t real = usart_actual_baud(SysClock::hz, reg, s);
    print(serial, "  ", baud, clk2x ? " (CLK2X)" : "", ": BAUD=", reg,
          " actual=", real, " bit=", exp10 / 10u, ".", exp10 % 10u,
          " ticks, measured=", w, crlf);
    // A bit is a whole number of CLK_PER cycles whose mean is S x BAUD /
    // 64: the fractional generator (25.3.2.2.1 on the EA, 27.3.2.2.1 on
    // the DB) dithers one bit a cycle either side, and the meter's capture
    // quantizes one more: +-2 ticks.
    verdict("start bit within 2 ticks of the divisor",
            captures >= 8 && near(static_cast<int32_t>(w) * 10, static_cast<int32_t>(exp10), 20));
    T0::enable_capt_interrupt(false);
    T0::disable();
    // The pulse above is judged against the divisor; THE RUN is judged
    // against the rate asked: a wrong BAUD would pass the first and fail
    // this one.
    const uint16_t frames = run_frames(baud);
    wire_verdict(clk2x ? "this rung, CLK2X" : "this rung", baud, frames,
                 wire_permille<Ul>(baud, 10u, frames, 0xFF));
    Ul::release();
}

/// The register's floor: the slowest rate BAUD's 65535 expresses at 16
/// samples, rounded up (1465 baud at 24 MHz, 1221 at 20).
constexpr uint32_t baud_floor = static_cast<uint32_t>(
    (64ull * SysClock::hz + 16ull * 65535u - 1u) / (16ull * 65535u));

void tf_baud_on_the_wire() {
    print(serial, "f baud generator measured on " LINK_TXD " (start bit -> EvPin -> TCB0 PW meter), "
                  "each rung's run timed against the rate asked", crlf);
    quiesce();
    ChTx::source(EvPin<TxPin>{});
    // The register's floor (BAUD 65529 at 24 MHz), every rate the
    // two-board baud matrix (k) sets, and both ceilings: BAUD = 64 at
    // 16 samples (1.5 Mbaud) and at 8 (3 Mbaud).
    measure_baud(baud_floor, false);
    measure_baud(2400u, false);
    measure_baud(9600u, false);
    measure_baud(115'200u, false);
    measure_baud(230'400u, false);
    measure_baud(460'800u, false);
    measure_baud(921'600u, false);
    measure_baud(1'000'000u, false);
    measure_baud(SysClock::hz / 16u, false);
    measure_baud(460'800u, true);
    measure_baud(2'000'000u, true);
    measure_baud(SysClock::hz / 8u, true);
    quiesce();
}

// ---- g: the clock commit under traffic ---------------------------------------

void tg_rebase() {
    print(serial, at24 ? "g rebase 24 -> 12 -> 24 MHz with " LINK_USART " among the clock's users"
                       : "g rebase 20 -> 10 -> 20 MHz with " LINK_USART " among the clock's users", crlf);
    quiesce();
    ChTx::source(EvPin<TxPin>{});
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    UlTx::init(DynClock{}, 115'200u);
    Ul::loop_back(true);                          // TXD still drives PE0 for the meter
    Meter::init(DynClock{}, ChTx{}, TcbClock::div1, /*low=*/true);

    // 0xFF frames only: the start bit is then the ONLY low pulse on the
    // line, so what the meter reads is exactly one bit time.
    // The echo of one frame at 115200 (87 us) waited for 20 ms on the
    // tick, whatever the CPU clock.
    auto exchange = []() {
        (void)UlTx::write_byte(0xFF);
        uint8_t b = 0;
        if (!brio::wait_ticks<P>([&b] { return UlTx::read_byte(b); }, brio::ticks_from_ms<P>(20))) {
            return false;
        }
        return b == 0xFF;
    };

    clear_captures();
    bool clean24 = true;
    for (uint8_t i = 0; i < 8; ++i) clean24 = clean24 && exchange();
    verdict(at24 ? "loop-back clean at 24 MHz" : "loop-back clean at 20 MHz", clean24);
    // Four start bits measured, or the widths below are no reading.
    const bool met24 = wait_captures<100>(4);
    const uint16_t t24 = last_width;
    const uint32_t us24 = Meter::us(t24);
    // The run through the task at each clock, on a ruler that counts
    // CLK_PER at the rate in force: the divisor re-derived for 12 MHz is
    // judged against 115200, the clock itself being what the DynamicClock
    // says it set (test_avr_clock's subject). 0xFF frames, as the
    // exchanges', and what the loop brings back drained after.
    auto drain = []() {
        delay_us(clock, 200);
        uint8_t b;
        while (UlTx::read_byte(b)) {
        }
    };
    const uint32_t pm24 = task_wire_permille<UlTx>(115'200u, 1024u, 0xFF);
    drain();

    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    clear_captures();
    bool clean12 = true;
    for (uint8_t i = 0; i < 8; ++i) clean12 = clean12 && exchange();
    verdict(at24 ? "loop-back clean at 12 MHz" : "loop-back clean at 10 MHz", clean12);
    const bool met12 = wait_captures<200>(4);
    const uint16_t t12 = last_width;
    const uint32_t us12 = Meter::us(t12);
    const uint32_t pm12 = task_wire_permille<UlTx>(115'200u, 1024u, 0xFF, SysClock::hz / 2u);
    drain();

    print(serial, at24 ? "  24 MHz: " : "  20 MHz: ", t24, " ticks = ", us24,
          at24 ? " us; 12 MHz: " : " us; 10 MHz: ", t12,
          " ticks = ", us12, " us", crlf);
    // Each width is its divisor's mean within one cycle of the fractional
    // generator's dither, and reads one tick short (the capture): twice
    // the 12 MHz width carries twice that, the two divisors' means differ
    // by under half a tick - within 4. In microseconds the jitter is under
    // 0.3 us and each reading truncates: within 1. Back at the first rate
    // the same divisor twice: within two dithers, 2.
    verdict("ticks follow CLK_PER (halved +-2)", met24 && met12 && near(t12 * 2, t24, 4));
    verdict("the bit time stands still (+-1 us)",
            met24 && met12 && near(static_cast<int32_t>(us12), static_cast<int32_t>(us24), 1));
    wire_verdict(at24 ? "at 24 MHz, through the task" : "at 20 MHz, through the task", 115'200u,
                 1024u, pm24);
    wire_verdict(at24 ? "at 12 MHz, through the task" : "at 10 MHz, through the task", 115'200u,
                 1024u, pm12);
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    clear_captures();
    bool back = true;
    for (uint8_t i = 0; i < 8; ++i) back = back && exchange();
    verdict(at24 ? "loop-back clean again at 24 MHz" : "loop-back clean again at 20 MHz", back);
    const bool met_back = wait_captures<100>(4);
    verdict("bit time restored (+-2 ticks)", met24 && met_back && near(last_width, t24, 2));
    const uint32_t pm_back = task_wire_permille<UlTx>(115'200u, 1024u, 0xFF);
    drain();
    wire_verdict(at24 ? "back at 24 MHz, through the task" : "back at 20 MHz, through the task",
                 115'200u, 1024u, pm_back);

    Ul::enable_rxc_interrupt(false);
    quiesce();
}

// ---- H: the transmit room and edge, and in_handler() ------------------------------
// util/test_tx_room.hpp's room leg through the Uart task on the link in
// loop-back at 115200: 24 frames (under the 32-slot ring's capacity)
// written with interrupts masked, the room and the edge read under the
// mask, then the wire waited for on the tick - 24 frames are 2.1 ms, the
// bound 20 ms - and the run read back on the loop. Every figure is exact
// (the header's reasons). Then the platform's in_handler(): asked by the
// link's DRE vector after dre() (armed for this letter alone), in the
// letter's body, and under a critical section.
using HandlerProbe = InHandlerProbe<P>;
volatile bool probe_armed = false;

void tH_room_edge() {
    print(serial, "H tx_room() and tx_drained() through the Uart task on the loop, and in_handler()", crlf);
    quiesce();
    constexpr uint32_t run_len = 24;
    static_assert(run_len < UlTx::tx_capacity(), "the run must fit the ring with room to spare");
    uint8_t run[run_len];
    for (uint32_t i = 0; i < run_len; ++i) {
        run[i] = static_cast<uint8_t>(0x40u + 7u * i);
    }
    UlTx::init(clock, 115'200u);
    Ul::loop_back(true);
    HandlerProbe::reset();
    probe_armed = true;
    const auto wait = [](auto done) { return brio::wait_ticks<P>(done, brio::ticks_from_ms<P>(20)); };
    const TxRoomLeg l = tx_room_leg<UlTx, P::CriticalSection>(std::span<const uint8_t>(run, run_len), wait);
    probe_armed = false;
    const uint8_t said = HandlerProbe::said;
    const bool body_says = P::in_handler();
    bool masked_says = true;
    {
        P::CriticalSection cs;
        masked_says = P::in_handler();
    }
    print(serial, "  room ", l.idle_room, " idle, ", l.held_room, " after ", l.taken, " written masked, ",
          l.after_room, " after the wire; edge ", l.edge_before ? "true" : "false", " before, ",
          l.edge_held ? "true" : "false", " masked, ", l.edge_first ? "true" : "false", " then ",
          l.edge_second ? "true" : "false", "; ", l.back, " of ", run_len, " back",
          l.in_order ? " in order" : " OUT OF ORDER", crlf);
    verdict("tx_room() the capacity idle, less the run masked, the capacity after the wire; "
            "tx_drained() false, false, then true once; the run back whole",
            tx_room_leg_ok(l, UlTx::tx_capacity(), run_len));
    print(serial, "  in_handler(): ", said == 2u ? "true" : said == 1u ? "false" : "unasked",
          " in the DRE vector, ", body_says ? "true" : "false", " in the body, ",
          masked_says ? "true" : "false", " under a critical section", crlf);
    verdict("in_handler() is CPUINT.STATUS's: true in a vector, false in the body and under a mask",
            said == 2u && !body_says && !masked_says);
    quiesce();
}

// ---- R: a clock change after a release with bytes still queued -------------------
// release() hands the instance back and discards what the transmit ring
// still held, so the port's commit() - it stays one of the DynamicClock's
// users - has nothing to wait for and no rate to keep. The letter fills the
// ring at 9600 baud and releases at once, then judges three things.
//  - What was queued: the ring's room plus two or three. The transmitter
//    holds three bytes - TXDATA, the TX buffer behind it and the shift
//    register (27.3.2.3). The first write sets DREIE; dre() hands the first
//    byte to TXDATA, which passes it to the empty buffer at once and sets
//    DREIF again, so the second byte reaches TXDATA too: two leave the ring
//    whatever else happens. The third leaves only if the shift register has
//    taken the first byte from the buffer before the loop's last write -
//    it takes it when it is ready to send a new frame, a moment the chapter
//    does not fix against the CPU's writes, so the count is a race and both
//    ends are correct. None leaves after that until the first frame ends,
//    1.04 ms later, and the loop's writes, a few dozen instructions each,
//    end well before.
//  - The ring discarded at the release: tx_idle() answers true. The two
//    or three frames the transmitter holds at that moment are not judged: what
//    becomes of them is the resource's teardown (CTRLB cleared, the route
//    to NONE), which this letter does not watch on the pad - a capture on
//    the TXD pin across the release would.
//  - The clock switch waits for nothing: the console drained first, every
//    other user's commit() is register writes, so set() returns within the
//    tick it started in, plus one tick of quantization on P::now() (the
//    RTC's 1024 Hz, which the switch does not touch). A port that waited
//    for the ring and the transmitter to drain would read some 35 ticks
//    (34 frames of 1.04 ms); one that waits for
//    ever never prints the verdict, and the run reports the letter hung.
// Then the next init(), at the new clock in loop-back, starts clean: every
// byte that comes back is the new run's (0x5A), none of the 0xA5 queued
// before the release. Last, a polled task (the one-wire task, a user of the
// same dynamic clock) started on the instance and released, then the Uart
// on it and the clock halved: the released task's commit writes nothing,
// so the Uart's run comes back whole at the new clock, at the rate asked
// (timed on the wire).

void tR_release_rebase() {
    print(serial, at24 ? "R a clock change after release() with bytes queued, 24 -> 12 -> 24 MHz"
                       : "R a clock change after release() with bytes queued, 20 -> 10 -> 20 MHz", crlf);
    quiesce();
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    UlTx::init(DynClock{}, 9'600u);
    const uint32_t room = UlTx::tx_room();
    uint32_t queued = 0;
    while (UlTx::write_byte(0xA5)) {
        ++queued;
    }
    UlTx::release();
    const bool discarded = UlTx::tx_idle();
    print(serial, "  ", queued, " bytes queued into a ring of ", room, crlf);
    verdict("queued: the ring's room plus the two or three the transmitter took",
            queued >= room + 2u && queued <= room + 3u);
    verdict("release() discards the transmit ring (tx_idle)", discarded);

    const bool drained = console_drain();
    const uint32_t t0 = P::now();
    const bool down = switched(SysClock::hz / 2u);
    const uint32_t took = P::now() - t0;
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", down);
    print(serial, "  the switch took ", took, " ticks", crlf);
    verdict("the switch waits for nothing the released port holds (<= 1 tick)", drained && took <= 1u);

    UlTx::init(DynClock{}, 115'200u);
    Ul::loop_back(true);
    uint8_t echoed = 0;
    uint8_t stale = 0;
    uint8_t other = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        (void)UlTx::write_byte(0x5A);
    }
    // Eight frames at 115200 are 0.7 ms: 20 ms on the tick, whatever the
    // CPU clock, and everything that arrived within it counted.
    (void)brio::wait_ticks<P>([&] {
        uint8_t b;
        while (UlTx::read_byte(b)) {
            if (b == 0x5A) ++echoed;
            else if (b == 0xA5) ++stale;
            else ++other;
        }
        return false;
    }, brio::ticks_from_ms<P>(20));
    print(serial, "  after the re-init: ", echoed, " echoed, ", stale, " stale, ", other, " other", crlf);
    verdict("the re-init's run comes back whole, nothing queued before the release",
            echoed == 8u && stale == 0u && other == 0u);
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    UlTx::release();

    // A POLLED task's release() forgets its rate. The one-wire task is
    // started on the instance at 9600 and released, the Uart started on
    // it at 115200, and the clock halved: every user commits, the
    // released task listed last - had it kept its 9600, its BAUD would
    // overwrite the Uart's. Judged by content: eight frames round the
    // loop-back at 115200 after the switch, every one back.
    verdict("the polled task starts on the instance", UlPolled::init(DynClock{}, 9'600u));
    const uint32_t polled_rate = UlPolled::requested_baud();
    UlPolled::release();
    const uint32_t polled_after = UlPolled::requested_baud();
    UlTx::init(DynClock{}, 115'200u);
    Ul::loop_back(true);
    verdict(at24 ? "switch to 12 MHz with the polled task released" : "switch to 10 MHz with the polled task released",
            switched(SysClock::hz / 2u));
    uint8_t back = 0;
    uint8_t wrong = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        (void)UlTx::write_byte(0xC3);
    }
    // Eight frames at 115200 are 0.7 ms: 20 ms on the tick, and
    // everything that arrived within it counted.
    (void)brio::wait_ticks<P>([&] {
        uint8_t b;
        while (UlTx::read_byte(b)) {
            if (b == 0xC3) ++back;
            else ++wrong;
        }
        return false;
    }, brio::ticks_from_ms<P>(20));
    // The bytes alone cannot tell: a 9600 BAUD written over the Uart's
    // still carries both ends of the loop at the same wrong rate. So the
    // rate is timed - 1024 frames through the task against their wire
    // time at 115200 on the halved clock (the ruler counts that clock's
    // cycles), letter g's reading and its +-1 %: a stale 9600 reads twelve
    // times the wire.
    const uint32_t pm_half = task_wire_permille<UlTx>(115'200u, 1024u, 0xC3, SysClock::hz / 2u);
    delay_us(clock, 200);
    {
        uint8_t b;
        while (UlTx::read_byte(b)) {
        }
    }
    print(serial, "  the polled task's rate ", polled_rate, " before its release, ", polled_after,
          " after; at the halved clock the Uart's run: ", back, " back, ", wrong, " wrong; 1024 frames in ",
          pm_half, " thousandths of their wire time at 115200", crlf);
    verdict("release() makes the polled task forget its rate, and its commit writes nothing: the "
            "Uart's 115200 holds across the switch, timed on the wire (+-1 %)",
            polled_rate == 9'600u && polled_after == 0u && back == 8u && wrong == 0u && wire_ok(pm_half));
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));

    Ul::enable_rxc_interrupt(false);
    quiesce();
}

// ---- h: auto-baud in loop-back ------------------------------------------------
// GENAUTO with WFB accepts a break of any length, so the transmitter's
// own 0x00 frame can play the break and the following 0x55 the sync
// field. Then the deliberate failure: a sync field measured outside the
// accepted 0x0064..0xFFFF window sets ISFIF, and errata 2.16.3 says the
// receiver stays dead until RXEN is toggled - which is exactly what
// AutoBaud::recover() does.

using Ab = AutoBaud<link_n, link_route>;

/// The instance in an auto-baud mode WITH the loop-back on from the
/// first store: configuring it in two steps would leave the receiver
/// listening to the floating RXD pin for a moment, and a noise edge
/// there eats the armed WFB (observed on this bench).
bool autobaud_init(uint32_t baud, bool lin) {
    const uint16_t r = usart_baud_reg(SysClock::hz, baud);
    if (r == 0) return false;
    if (!Ul::init({.route = link_route,
                   .rx_mode = lin ? UsartRxMode::linauto : UsartRxMode::genauto,
                   .baud = r, .loop_back = true})) {
        return false;
    }
    Ul::flush_rx();
    Ul::clear_break();
    Ul::clear_isf();
    return true;
}

/// A break frame (0x00: nine low bit times) followed by a sync
/// character, sent by this instance's own transmitter into its own
/// receiver. Short of a real LIN break, but enough for GENAUTO once
/// WFB is armed.
void send_break_and_sync(uint8_t sync) {
    (void)Ul::send(0x00);
    (void)Ul::send(sync);
    (void)Ul::wait_line_idle();
    delay_us(clock, 4000);
}

/// A REAL break: the transmitter is switched off (TXD goes back to
/// PORT), the pin is held low by hand for `bits` bit times and then
/// released, which is the only way a single board can produce the 12+
/// low bit times LINAUTO insists on. Then the sync character.
void manual_break_and_sync(uint8_t sync, uint32_t bit_us, uint8_t bits) {
    Ul::enable_tx(false);                        // the pad is PORT's again
    TxPin::set();
    TxPin::output();
    delay_us(clock, bit_us * 2);
    TxPin::clear();
    delay_us(clock, bit_us * bits);
    TxPin::set();
    delay_us(clock, bit_us * 2);
    Ul::enable_tx(true);                         // the USART overrides it again
    (void)Ul::send(sync);
    (void)Ul::wait_line_idle();
    delay_us(clock, 4000);
}

void th_autobaud() {
    print(serial, "h auto-baud (GENAUTO) in loop-back and the ISFIF recovery", crlf);
    quiesce();
    const uint16_t nominal = usart_baud_reg(SysClock::hz, 19'200u);
    verdict("GENAUTO init at 19200", autobaud_init(19'200u, /*lin=*/false));
    Ab::arm_break();                             // WFB is write-only: no readback
    send_break_and_sync(0x55);
    const uint16_t measured = Ab::measured_baud_reg();
    print(serial, "  nominal BAUD=", nominal, " after the sync field BAUD=", measured,
          " (", Ab::measured_baud(SysClock::hz), " baud), BDF=", Ab::break_detected() ? 1 : 0,
          ", ISFIF=", Ab::sync_error() ? 1 : 0, crlf);
    verdict("a break plus sync field was detected", Ab::break_detected());
    verdict("no sync-field error", !Ab::sync_error());
    verdict("the measured BAUD is the sender's within 1 %",
            near(measured, nominal, nominal / 100));
    // Whatever the counter's scale, transmitter and receiver share BAUD,
    // so the link must still round-trip after the update.
    Ul::flush_rx();
    const auto after = roundtrip(0xC3);
    verdict("the link still round-trips at the measured rate",
            after && after->clean() && after->data == 0xC3);
    // The loop round-trips at whatever BAUD the measurement left; the
    // WIRE says whether it is the sender's: a run at the learned BAUD
    // against the 19200 the sync field was sent at.
    wire_verdict("at the learned BAUD", 19'200u, run_frames(19'200u),
                 wire_permille<Ul>(19'200u, 10u, run_frames(19'200u)));

    // LINAUTO insists the sync character be 0x55 (27.3.3.2.5): anything
    // else sets ISFIF, which is the deterministic way to reach errata
    // 2.16.3 from a loop-back.
    print(serial, "  LINAUTO with a sync character that is not 0x55", crlf);
    (void)autobaud_init(19'200u, /*lin=*/true);
    manual_break_and_sync(0x53, 1'000'000u / 19'200u + 1u, 16);
    const bool isf = Ab::sync_error();
    print(serial, "  ISFIF=", isf ? 1 : 0, ", BAUD=", Ab::measured_baud_reg(), crlf);
    verdict("ISFIF on an inconsistent sync field", isf);
    if (isf) {
        // Errata 2.16.3: the receiver is dead and clearing the flag alone
        // does not revive it.
        Ul::clear_isf();
        Ul::rx_mode(UsartRxMode::normal);
        Ul::baud_reg(nominal);
        Ul::flush_rx();
        (void)Ul::send(0x3C);
        (void)Ul::wait_line_idle();
        delay_us(clock, 2000);
        verdict("clearing ISFIF alone leaves the receiver dead", !Ul::rxc_flag());
        Ab::recover();
        Ul::flush_rx();
        (void)Ul::send(0x3C);
        const auto alive = Ul::wait();
        verdict("RXEN toggled: the receiver is back", alive && alive->data == 0x3C);
    }
    quiesce();
}

// ---- i: Host SPI mode ---------------------------------------------------------
// Compile-complete and exercised through the internal loop-back only:
// MOSI (TXD) is fed back to the receiver, so a transfer must return
// what it sent. The electrical side (a real client on XCK/TXD/RXD) is
// test_avr_spi's, which drives this mode against a real SPI client.

using Mspi = MspiHost<link_n, link_route>;

bool mspi_pass(bool lsb_first, bool trailing) {
    if (!Mspi::init(clock, 1'000'000u, {.lsb_first = lsb_first, .sample_trailing = trailing})) {
        return false;
    }
    Ul::loop_back(true);
    const uint8_t patterns[4] = {0x00, 0xFF, 0x5A, 0xA5};
    for (uint8_t p : patterns) {
        const auto got = Mspi::transfer(p);
        if (!got || *got != p) return false;
    }
    return true;
}

void ti_mspi() {
    print(serial, "i Host SPI mode on " LINK_USART " (XCK " LINK_XCK ", MOSI looped back internally)", crlf);
    quiesce();
    verdict("XCK " LINK_XCK " is bonded on this package", Ul::xck(link_route).bonded);
    verdict("MSB first, sample leading", mspi_pass(false, false));
    verdict("XCK " LINK_XCK " driven as an output", XckPin::is_output());
    verdict("LSB first, sample leading", mspi_pass(true, false));
    verdict("MSB first, sample trailing", mspi_pass(false, true));
    verdict("LSB first, sample trailing", mspi_pass(true, true));
    verdict("the SPI rate is CLK_PER / (2 x BAUD[15:6])",
            Ul::actual_baud(SysClock::hz) == 1'000'000u);
    // XCK on the wire: 1024 frames of eight clock periods streamed
    // through the double-buffered transmitter (27.3.3.1.4), against
    // 1 MHz asked.
    (void)Mspi::init(clock, 1'000'000u, {});
    Ul::loop_back(true);
    const uint32_t pm = wire_permille<Ul>(1'000'000u, 8u, 1024u);
    print(serial, "  1024 frames at 1 MHz in ", pm, " thousandths of eight XCK periods each",
          crlf);
    verdict("XCK runs at the rate asked: 1024 frames of eight periods, +-1 %",
            wire_ok(pm));
    quiesce();
}

// ---- I: errors injected into a stream under the Uart task ----------------------
// N byte slots through the transport on the loop, K of them a BREAK
// instead of a byte: the transmitter is turned off once tx_idle() says the
// wire is idle (27.3.2.3.1: PORT takes the pad back as an input), PE0 is
// driven low by PORT for twelve bit times - the loop-back receiver hears
// the pad (measured with the transmitter off, bench_avr's uart.rx) and
// takes the break as one frame with FERR and data 0 - and the transmitter
// is turned on again. Each run is read before its break and the ring
// looked at once after it - the look that skips the break, with nothing
// queued - so the other N - K bytes must arrive intact and in order, the
// frame-error counter must read K and the skips K: the error flags travel
// with their frame in RXDATAH and nothing else is read to clear them, so no
// byte beside the hit one is lost. Then the hardware's own overflow: six
// frames with the receive interrupt off leave three in the buffer (letter
// c), and one entry of rxc() takes all three - the two oldest and the
// newest, which carries BUFOVF - counts one hardware overrun and tells the
// ring, whose next look skips the three: nothing joins the frames lost.

void tI_injected() {
    print(serial, "I errors injected into a stream through the Uart task (breaks, BUFOVF)", crlf);
    quiesce();
    constexpr uint8_t runs = 4;         // K breaks, one after each run
    constexpr uint8_t per_run = 15;     // N = runs * (per_run + 1) = 64 slots
    UlTx::init(clock, 115'200u);
    Ul::loop_back(true);
    verdict("tx_idle() before the first byte (nothing sent since init)", UlTx::tx_idle());
    // The task's transmit path on the wire, the receiver off meanwhile.
    Ul::enable_rx(false);
    wire_verdict("through the task", 115'200u, 1024u, task_wire_permille<UlTx>(115'200u, 1024u));
    Ul::enable_rx(true);
    Ul::flush_rx();
    uint8_t sent[runs * per_run];
    for (uint8_t i = 0; i < sizeof sent; ++i) {
        sent[i] = static_cast<uint8_t>(0x30 + i * 3u);
    }
    const uint32_t bit_us = 1'000'000u / 115'200u + 1u;
    uint8_t got[sizeof sent + 8];
    uint8_t n = 0;
    uint8_t b = 0;
    const uint32_t skips0 = UlTx::rx_skips();
    bool moved = true;
    for (uint8_t r = 0; moved && r < runs; ++r) {
        const uint8_t* run = sent + r * per_run;
        uint8_t queued = 0;
        // The run into the ring and onto the wire, 1.3 ms at 115200, each
        // half bounded on the tick: a transport that stalls fails the
        // letter instead of hanging it.
        moved = brio::wait_ticks<P>(
                    [&] {
                        queued = static_cast<uint8_t>(
                            queued + UlTx::write_bulk({run + queued,
                                                       static_cast<size_t>(per_run - queued)}));
                        return queued >= per_run;
                    },
                    brio::ticks_from_ms<P>(20)) &&
                brio::wait_ticks<P>([] { return UlTx::tx_idle(); }, brio::ticks_from_ms<P>(20));
        if (!moved) break;
        // The run is in the ring (RXCIF rises before the sender's TXCIF):
        // taken now, so the task's 32-byte ring holds one run at a time.
        while (n < sizeof got && UlTx::read_byte(b)) {
            got[n++] = b;
        }
        Ul::enable_tx(false);
        TxPin::clear();
        TxPin::output();
        delay_us(clock, 12u * bit_us);      // the break: twelve bit times low
        TxPin::set();
        delay_us(clock, 2u * bit_us);
        Ul::enable_tx(true);
        (void)UlTx::read_byte(b);           // the look that skips the break
    }
    delay_us(clock, 2'000);
    while (n < sizeof got && UlTx::read_byte(b)) {
        got[n++] = b;
    }
    bool in_order = moved && n == sizeof sent;   // a stalled run is no delivery
    for (uint8_t i = 0; in_order && i < n; ++i) {
        in_order = got[i] == sent[i];
    }
    print(serial, "  ", runs * (per_run + 1), " slots, ", runs, " breaks: delivered ", n,
          ", frame errors ", UlTx::frame_errors(), ", parity ", UlTx::parity_errors(),
          ", ring ", UlTx::rx_overruns(), ", hw ", UlTx::hw_overruns(), crlf);
    const uint32_t skips = (UlTx::rx_skips() - skips0) & 0xFFu;
    verdict("N - K bytes delivered, intact and in order", in_order);
    verdict("the frame-error counter reads K", UlTx::frame_errors() == runs);
    verdict("one skip a break", skips == runs);
    verdict("no other counter moved",
            UlTx::parity_errors() == 0 && UlTx::rx_overruns() == 0 && UlTx::hw_overruns() == 0);

    // BUFOVF: the receive interrupt off, six frames sent polled.
    UlTx::clear_errors();
    Ul::enable_rxc_interrupt(false);
    for (uint8_t i = 0; i < 6; ++i) {
        (void)Ul::send(static_cast<uint16_t>(0xA0 + i));
    }
    delay_us(clock, 1'000);                 // six frames at 115200 are 521 us
    Ul::enable_rxc_interrupt(true);         // one entry takes what the buffer holds
    delay_us(clock, 100);
    const uint32_t queued = UlTx::rx_pending();
    const uint32_t skips1 = UlTx::rx_skips();
    n = 0;
    while (n < sizeof got && UlTx::read_byte(b)) {
        got[n++] = b;
    }
    const uint32_t skips_after = (UlTx::rx_skips() - skips1) & 0xFFu;
    print(serial, "  six frames into a full buffer: ", queued, " queued by one entry, ", n,
          " delivered, skips ", skips_after, ", hw ", UlTx::hw_overruns(), crlf);
    verdict("one entry took the buffer's three: the two oldest and the newest", queued == 3);
    verdict("the look after the overflow skips them: none delivered, one skip",
            n == 0 && skips_after == 1);
    verdict("one hardware overrun counted", UlTx::hw_overruns() == 1);
    verdict("RXCIF clear: the entry took the buffer whole", !Ul::rxc_flag());
    Ul::enable_rxc_interrupt(false);
    quiesce();
}

// ---- T: tx_idle() is the wire's, measured on the pad ---------------------------
// TCB0 free-running at CLK_PER in capture mode, its capture fed by the TXD
// pad's rising edges (channel 4, EvPin PE0): a burst whose last byte is 0x00
// has one rising edge in its last frame, the start of the stop bit, so the
// stop bit ends one bit time (S x BAUD / 64 CLK_PER) after the capture. The
// thread waits on tx_idle() - the shared wait, bounded on the kernel tick,
// its condition reading TCB0 the moment tx_idle() answers true - so the
// reading is late by at most one turn of that wait - a call of tx_idle(),
// one of the tick's ticks() under its mask and the 32-bit compare, some
// sixty-five CLK_PER in the release listing - and the capture's read, and
// by a tick handler's length when the PIT's interrupt lands in the turn:
// never before the stop bit's end, and within one bit time after it
// where a bit outlasts all that - at 115200 (174 CLK_PER a bit at 20 MHz,
// 208 at 24); at 460800 (44 and 52) and 1 Mbaud (20 and 24) the figure
// is printed, judged only for "never before". The receiver is off, so no
// RXC entry lands in the wait, and the console is drained before the
// burst: every line of the letter is printed after its reading.

void tT_tx_idle() {
    print(serial, "T tx_idle() against the last stop bit on the pad (TCB0 capture of " LINK_TXD ")", crlf);
    quiesce();
    static const uint8_t burst[16] = {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
                                      0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x00};
    constexpr uint32_t rates[] = {115'200u, 460'800u, 1'000'000u};
    for (const uint32_t baud : rates) {
        UlTx::init(clock, baud);
        Ul::enable_rx(false);
        const bool idle_before = UlTx::tx_idle();
        T0::init({.mode = TcbMode::capture, .clock = TcbClock::div1, .event_input = true});
        ChTx::source(EvPin<TxPin>{});
        T0::capture_on(ChTx{});
        if (!drained_for_window()) {
            UlTx::release();
            T0::disable();
            ChTx::off();
            break;
        }
        const uint32_t queued = UlTx::write_bulk({burst, sizeof burst});
        const bool busy = !UlTx::tx_idle();
        uint16_t at = 0;
        // Sixteen frames at 115200 are 1.4 ms.
        const bool ended = brio::wait_ticks<P>(
            [&at] {
                if (!UlTx::tx_idle()) return false;
                at = T0::count();
                return true;
            },
            brio::ticks_from_ms<P>(20));
        delay_us(clock, 200);
        const uint16_t cap = T0::capture();
        const int32_t bit = static_cast<int32_t>(
            (static_cast<uint32_t>(Ul::baud_reg()) * Ul::samples() + 32u) / 64u);
        const int32_t after = static_cast<int32_t>(static_cast<int16_t>(at - cap)) - bit;
        print(serial, "  ", baud, ": bit ", bit, " CLK_PER, tx_idle() turned true ", after,
              " CLK_PER after the last stop bit", ended ? "" : " (it never did: no reading)", crlf);
        verdict("tx_idle() true before the first run", idle_before);
        verdict("the run queued whole and tx_idle() false behind it", queued == sizeof burst && busy);
        verdict("tx_idle() never before the last stop bit's end", ended && after >= 0);
        if (baud <= 115'200u) {
            verdict("and within one bit time after it", ended && after <= bit);
        }
        wire_verdict("through the task", baud, 1024u, task_wire_permille<UlTx>(baud, 1024u));
        UlTx::release();
        T0::disable();
        ChTx::off();
    }
    quiesce();
}

#if !defined(USART4)
// ---- F: SFDEN left set in ACTIVE mode (the AVR EA) ---------------------------
// The DB's DS80000915F 2.16.2 (and the DA's 2.15.2): with SFDEN set in
// Active mode a read of RXDATA re-triggers the start-of-frame detector and
// corrupts the frame being received - which is why SFDEN is a verb pair
// here and not a configuration field. DS80001048D lists no such item for
// the AVR EA. The probe: the link's loop-back at 115200, frames sent back
// to back by the resource (DREIF before each store), each one read three
// bit times after its RXCIF - RXCIF rises in the middle of the stop bit,
// so the read lands inside the NEXT frame's reception, its start bit and
// first data bits, where the erratum's re-trigger would cut it - 256
// frames without SFDEN (the control) and 256 with it, each compared with
// what was sent.
void tF_sfden_active() {
    print(serial, "F SFDEN set in ACTIVE mode: 256 back-to-back frames each read inside the "
                  "next one's reception, without SFDEN and with it (DB errata 2.16.2's twin?)",
          crlf);
    quiesce();
    uint16_t bad[2] = {0, 0};
    uint16_t got[2] = {0, 0};
    for (uint8_t leg = 0; leg < 2; ++leg) {
        if (!lbme4({}, 115'200u)) {
            verdict("init", false);
            quiesce();
            return;
        }
        if (leg == 1) Ul::arm_start_of_frame();
        uint16_t sent = 0;
        uint8_t next = 0;
        // 256 frames at 115200 are 22 ms; the leg's turns are bounded at
        // 200 ms on the tick, and the count judged below says whether it
        // ended on the count or on the bound.
        (void)brio::wait_ticks<P>(
            [&] {
                if (sent < 256u && Ul::dre_flag()) {
                    Ul::transmit_as<UsartBits::eight>(static_cast<uint8_t>(0x40u + sent));
                    ++sent;
                }
                if (Ul::rxc_flag()) {
                    delay_us(clock, 3u * 1'000'000u / 115'200u);   // three bit times: inside the next frame
                    const UsartFrame f = Ul::receive();
                    if (!f.clean() || f.data != static_cast<uint8_t>(0x40u + next)) ++bad[leg];
                    ++next;
                    ++got[leg];
                }
                return got[leg] >= 256u;
            },
            brio::ticks_from_ms<P>(200));
        if (leg == 1) Ul::disarm_start_of_frame();
        Ul::release();
    }
    // The control is judged; the leg with SFDEN is printed: whether an
    // erratum the AVR EA's errata do not list shows on a die is that
    // die's silicon revision's business, not a contract (the driver keeps
    // SFDEN a verb pair either way).
    print(serial, "  without SFDEN: ", got[0], " frames, ", bad[0], " wrong; with SFDEN set: ",
          got[1], " frames, ", bad[1], " wrong", got[1] == 256u && bad[1] == 0u
              ? " (no twin of DB 2.16.2 here)" : " (a twin of DB 2.16.2 here)", crlf);
    verdict("the control: 256 frames read back to back, none wrong", got[0] == 256u && bad[0] == 0u);
    quiesce();
}
#endif

// ==============================================================================
//  THE TWO-BOARD HALF (j .. u, w): the far board runs `usart_peer`, driven
//  IN BAND over the very link under test - the protocol is
//  src/apps/usart_link.hpp. Command mode is async 8N1 at 115200 on both
//  boards; every command that changes the link carries a frame count and a
//  millisecond deadline after which the peer restores command mode by
//  itself, so a test that loses the thread recovers by retrying instead of
//  hanging.
// ==============================================================================

using XdirPin = Pin<link_port, static_cast<uint8_t>(link_pin0 + 3u)>;   // the link's XDIR
using Ch2 = EventChannel<5>;               // the second PORTE/PORTF channel

// The tasks the two-board half puts on the wire.
using Irda = IrdaLink<link_n, link_route>;
using Bus = Rs485<link_n, link_route>;
using SyncH = SyncHost<link_n, link_route>;
using SyncC = SyncClient<link_n, link_route>;
using Line = OneWire<link_n, link_route>;

link::Decoder dec;
const uint8_t no_payload[1] = {0};

/// Which wiring this desk has (usart_link.hpp Topology). Found once by
/// ensure_link() and then reused: the crossed full-duplex pair, or a
/// single wire between the two TXD pads.
link::Topology topo = link::Topology::full_duplex;
bool topo_known = false;
bool link_quiet = false;      ///< suppress the failure dump while probing
bool shared_line() { return topo == link::Topology::shared; }

void put4(uint8_t b) { (void)Ul::send(b, 200'000u); }

/// Half-duplex turnaround guard. RXCIF is raised at the MIDDLE of the
/// stop bit - half a bit BEFORE the sender's TXCIF - so an end that
/// answers at once starts its start bit while the other end is still
/// transmitting with its receiver off, and the answer's first bits are
/// swallowed (measured: two bits lost at 2400 baud, the receiver then
/// locking onto a later low). Wait four bit times, derived from the
/// BAUD register in force, before taking the line.
void turnaround_guard() {
    const uint32_t bit_cycles =
        (static_cast<uint32_t>(Ul::baud_reg()) * Ul::samples()) / 64u;
    delay_cycles(4u * (bit_cycles ? bit_cycles : 1u));
}

/// Take the shared wire: receiver off (LBME would otherwise decode our
/// own echo), pin driven, transmitter on. On the full-duplex wiring only
/// the guard and the flag clear are left.
void line_talk() {
    turnaround_guard();
    if (shared_line()) {
        Ul::enable_rx(false);
        TxPin::set();
        TxPin::output();
        Ul::enable_tx(true);
    }
    Ul::clear_txc();            // so line_listen waits for THIS burst
}

/// Give it back to the pull-up and listen again. It OWNS the wait for
/// the line to go idle: TXCIF is write-one-to-clear, so a caller that
/// waits first and then calls this would spin out its whole budget with
/// the receiver still off - and miss the answer.
void line_listen(bool wait = true) {
    if (wait) (void)Ul::wait_line_idle(200'000u);
    if (!shared_line()) return;
    Ul::enable_tx(false);
    TxPin::input();
    pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
    Ul::flush_rx();
    Ul::enable_rx(true);
}

void xck_invert(bool on) {
    volatile uint8_t& c = pinctrl_of(link_port, link_pin0 + 2u);
    if (on) c |= PORT_INVEN_bm;
    else c &= static_cast<uint8_t>(~PORT_INVEN_bm);
}

/// RXD's INVEN (PE1): the one inversion this end can supply to a peer
/// whose IrDA coder pulses the other way (letter s).
void rxd_invert(bool on) {
    volatile uint8_t& c = pinctrl_of(link_port, link_pin0 + 1u);
    if (on) c |= PORT_INVEN_bm;
    else c &= static_cast<uint8_t>(~PORT_INVEN_bm);
}

/// Command mode, the state everything returns to.
bool link_command_mode() {
    xck_invert(false);
    rxd_invert(false);
    const bool ok = Ul::init({.route = link_route,
                              .baud = usart_baud_reg(SysClock::hz, link::command_baud),
                              .tx = !shared_line(),
                              .loop_back = shared_line()});
    if (shared_line()) {
        TxPin::input();
        pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
    } else {
        pinctrl_of(link_port, link_pin0 + 1u) |= PORT_PULLUPEN_bm;
    }
    Ul::flush_rx();
    Ul::clear_txc();
    dec.reset();
    return ok;
}

uint8_t raw_seen[12];
uint8_t raw_n = 0;
uint16_t pin_edges = 0;
bool recv_frame(link::Frame& out, uint16_t ms) {
    const uint32_t t0 = Ticker::millis();
    dec.reset();
    raw_n = 0;
    pin_edges = 0;
    // Which pad the answer arrives on: the DUT's own TXD pad on a shared
    // line, its RXD on the crossed pair. Counting edges there separates
    // "the peer never answered" from "we were not listening".
    bool prev = shared_line() ? TxPin::read() : RxPin::read();
    while (Ticker::millis() - t0 < ms) {
        const bool now = shared_line() ? TxPin::read() : RxPin::read();
        if (now != prev) { ++pin_edges; prev = now; }
        if (!Ul::rxc_flag()) continue;
        const UsartFrame f = Ul::receive();
        if (raw_n < 12) {
            raw_seen[raw_n++] = f.clean() ? static_cast<uint8_t>(f.data) : 0xEE;
        }
        if (!f.clean()) { dec.reset(); continue; }
        if (dec.feed(static_cast<uint8_t>(f.data)) == link::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

bool command_once(link::Op op, const uint8_t* p, uint8_t len, uint16_t ms) {
    Ul::flush_rx();
    line_talk();
    link::write_frame(put4, op, p, len);
    line_listen();
    link::Frame f;
    if (!recv_frame(f, ms)) return false;
    return f.op == link::Op::ack && f.len == 2 && f.data[0] == link::byte_of(op);
}

/// The recovery guarantee in action: three attempts, each separated by a
/// quiet interval longer than the peer's own resynchronization timeout.
bool command(link::Op op, const uint8_t* p = no_payload, uint8_t len = 0,
             uint16_t ms = 80) {
    uint8_t first_n = 0;
    uint16_t first_edges = 0;
    uint8_t first_seen[12];
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len, ms)) return true;
        if (k == 0) {
            first_n = raw_n;
            first_edges = pin_edges;
            for (uint8_t i = 0; i < raw_n; ++i) first_seen[i] = raw_seen[i];
        }
        (void)link_command_mode();
        delay_us(clock, 70'000);
    }
    if (link_quiet) return false;
    // What a lost command looks like matters more than the fact of it:
    // edges on the line with no decoded byte means the receiver was not
    // listening; no edges at all means the peer never answered.
    print(serial, "    LINK FAILURE op ", hex(link::byte_of(op)), ": line edges=",
          first_edges, ", decoded ", first_n, " byte(s):");
    for (uint8_t i = 0; i < first_n; ++i) print(serial, " ", hex(first_seen[i]));
    print(serial, " (CTRLA=", hex(Ul::regs().CTRLA), " CTRLB=", hex(Ul::regs().CTRLB),
          " BAUD=", Ul::baud_reg(), ")", crlf);
    if (first_edges == 0) {
        print(serial, "      no edges at all: the peer board is not transmitting. It re-enters "
                      "discovery by itself after ", link::rediscover_ms,
              " ms of quiet; '0' on its console forces it.", crlf);
    }
    (void)link_command_mode();
    delay_us(clock, 70'000);
    return false;
}

bool query(link::Op op, link::Frame& data, uint16_t ms = 80) {
    if (!command(op, no_payload, 0, ms)) return false;
    return recv_frame(data, ms);
}

/// Find the peer, and with it the desk's wiring: ping in the topology
/// last used, then in the other one. The peer alternates its own
/// command-mode configuration meanwhile, so one of the two dwells lands.
bool ensure_link() {
    // The whole of discovery is quiet: a probe that misses because the
    // peer happened to be looking at the other wiring is not a failure,
    // and printing it as one would bury the real ones.
    link_quiet = true;
    if (topo_known) {
        (void)link_command_mode();
        if (command(link::Op::ping)) {
            link_quiet = false;
            return true;
        }
    }
    // The SHARED topology is probed FIRST, and on purpose: in it the DUT
    // only drives the line while it is transmitting, so a desk that turns
    // out to be one shared wire is never subjected to two push-pull
    // transmitters holding it at once. The full-duplex configuration idles
    // its TXD high forever, which on a shared desk would short every
    // answer the peer tries to send.
    const link::Topology order[2] = {link::Topology::shared,
                                     link::Topology::full_duplex};
    // Each dwell must outlast several of the peer's rendezvous periods,
    // because BOTH ends are searching at once: the peer alternates every
    // link::rendezvous_ms and the DUT must sit still long enough for one
    // of those visits to land. Three command() calls is about 1.4 s per
    // topology, three peer flips.
    for (link::Topology t : order) {
        topo = t;
        (void)link_command_mode();
        for (uint8_t k = 0; k < 3; ++k) {
            if (command(link::Op::ping)) {
                topo_known = true;
                link_quiet = false;
                return true;
            }
        }
    }
    link_quiet = false;
    topo_known = false;
    print(serial, "  the peer did not answer in either wiring. If the peer board has been "
                  "running across a re-jumpering it should re-converge by itself within "
                  "a few seconds; pressing '0' on its console forces it.", crlf);
    return false;
}

bool peer_ident(link::Ident& d) {
    link::Frame f;
    if (!query(link::Op::ident, f) || f.op != link::Op::ident_data ||
        f.len != link::ident_size) {
        return false;
    }
    d = link::get_ident(f.data);
    return true;
}

/// Which implementation the peer is (usart_link.hpp: Ident::version's
/// high byte), asked afresh by every letter that gates on it - a desk can
/// change peers between letters; 0 when it did not answer. A gate on it
/// is for a fact that is the AVR's own (or a capability the peer's
/// silicon has not got), and prints its reason.
uint8_t ask_peer_kind() {
    link::Ident d{};
    return peer_ident(d) ? link::peer_kind(d.version) : 0;
}

/// Ask for the report of the last action, after giving the peer's bound
/// time to expire.
bool peer_report(link::Report& r, uint16_t wait_ms) {
    (void)link_command_mode();
    if (wait_ms) delay_us(clock, static_cast<uint32_t>(wait_ms) * 1000u);
    for (uint8_t k = 0; k < 4; ++k) {
        link::Frame f;
        const bool answered = query(link::Op::report, f) && f.op == link::Op::report_data;
        if (answered && f.len != link::report_size) {
            // A peer of another generation of usart_link.hpp: say so
            // instead of retrying into a silent failure.
            print(serial, "  the peer's REPORT is ", f.len, " bytes, this DUT reads ",
                  link::report_size, " - flash both boards from one tree (ident: fw ",
                  "printed by letter j)", crlf);
            return false;
        }
        if (answered) {
            r = link::get_report(f.data);
            if ((r.flags & link::report_cfg_failed) != 0 && !leg_refused) {
                leg_refused = true;
                print(serial, "  the peer REFUSED op ", hex(r.op),
                      " (report_cfg_failed) - a configuration its silicon cannot serve, "
                      "so nothing of this leg was measured: its verdicts are skips", crlf);
            }
            return true;
        }
        delay_us(clock, 40'000);
    }
    return false;
}

/// Command an action and wait out the rendezvous: the peer reconfigures
/// as soon as its acknowledgement has left the line and starts its own
/// traffic link::settle_ms + 2 ms after that, so the DUT has this window
/// to take up the other end of the new configuration.
bool peer_act(link::Op op, const link::Params& a,
              const uint8_t* extra = nullptr, uint8_t n = 0) {
    leg_refused = false;
    uint8_t p[link::max_payload] = {};
    link::put_params(p, a);
    for (uint8_t i = 0; i < n; ++i) p[link::params_size + i] = extra[i];
    if (!command(op, p, static_cast<uint8_t>(link::params_size + n))) return false;
    delay_us(clock, static_cast<uint32_t>(link::settle_ms) * 1000u);
    return true;
}

/// peer_act() for a leg that is judged: a command the link lost fails the
/// leg by name - `what`, then "the peer acknowledged the command" - and
/// leaves the link in command mode, where a leg left out without a word
/// would take its verdicts out of the tally.
bool act(link::Op op, const link::Params& a, const char* what,
         const uint8_t* extra = nullptr, uint8_t n = 0) {
    if (peer_act(op, a, extra, n)) return true;
    verdict(what, ": the peer acknowledged the command", false);
    (void)link_command_mode();
    return false;
}

/// What the peer said of the leg just measured (peer_report()): whether
/// its report came and whether the action really ran (report_ran). A
/// refusal in it raises leg_refused, as peer_report() does, so a leg is
/// read with this AFTER its own measurement and BEFORE its verdicts. A
/// verdict that expects silence - nothing received, nothing learned -
/// asks `ran`: silence from a peer that never sent is no evidence.
struct PeerSaid {
    bool have;
    bool ran;
};
PeerSaid peer_said(uint16_t wait_ms = 10) {
    link::Report r{};
    const bool have = peer_report(r, wait_ms);
    return {have, have && (r.flags & link::report_ran) != 0};
}

// ---- the DUT's own end of the link --------------------------------------------

UsartBits dut_bits(uint8_t n) {
    switch (n) {
        case 5: return UsartBits::five;
        case 6: return UsartBits::six;
        case 7: return UsartBits::seven;
        case link::bits9_low: return UsartBits::nine_low_first;
        case link::bits9_high: return UsartBits::nine_high_first;
        default: return UsartBits::eight;
    }
}
UsartParity dut_parity(uint8_t n) {
    return n == 1 ? UsartParity::even : (n == 2 ? UsartParity::odd : UsartParity::none);
}
uint16_t mask_of(uint8_t bits) {
    const uint8_t n = bits >= link::bits9_low ? 9 : bits;
    return static_cast<uint16_t>((1u << n) - 1u);
}

/// Configure USART4 as the DUT's end. `c.mode` names the DUT's OWN role,
/// so a test hands the peer one Cfg and itself the mirrored one.
bool dut_link(const link::Cfg& c, bool rx = true, bool tx = true) {
    UsartConfig u{};
    u.route = link_route;
    // On a shared line the receiver listens to the TXD pad and the
    // transmitter is taken up only for the turnaround.
    const bool one_line = shared_line();
    switch (c.mode) {
        case link::Mode::sync_client:
        case link::Mode::sync_host: u.mode = UsartMode::sync; break;
        case link::Mode::ircom: u.mode = UsartMode::ircom; break;
        default: u.mode = UsartMode::async; break;
    }
    u.bits = dut_bits(c.bits);
    u.parity = dut_parity(c.parity);
    u.two_stop = c.stop >= 2;
    u.rx_mode = (c.flags & link::flag_clk2x) ? UsartRxMode::clk2x : UsartRxMode::normal;
    u.sync_client = c.mode == link::Mode::sync_client;
    u.multiprocessor = (c.flags & link::flag_mpcm) != 0;
    u.tx_pulse = c.txpl;
    u.rx_pulse = c.rxpl;
    u.rx = rx;
    u.tx = one_line && rx ? false : tx;
    u.loop_back = one_line && rx;
    const uint8_t s = usart_samples(u.mode, u.rx_mode);
    u.baud = usart_baud_reg(SysClock::hz, c.rate, s);
    if (u.baud == 0) {
        if (u.sync_client) u.baud = 64;
        else return false;
    }
    if (!Ul::init(u)) return false;
    xck_invert((c.flags & link::flag_invert_xck) != 0);
    if (one_line && rx) {
        TxPin::input();
        pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
    } else {
        // On the crossed pair the peer's TXD is undriven between answers
        // while its discovery is still guessing: hold RXD up so a
        // floating pin never invents a start bit.
        pinctrl_of(link_port, link_pin0 + 1u) |= PORT_PULLUPEN_bm;
    }
    Ul::flush_rx();
    return true;
}

/// Milliseconds a frame count needs at a rate, generously (four times
/// the frame time plus a fixed floor) - never a magic constant.
uint16_t bound_ms(uint32_t rate, uint16_t frames) {
    const uint32_t bits = 12u * static_cast<uint32_t>(frames);
    const uint32_t ms = (bits * 1000u * 4u) / (rate ? rate : 1u);
    const uint32_t v = ms + 80u;
    return v > 4000u ? 4000u : static_cast<uint16_t>(v);
}

/// Lock-step round trip against the peer's ECHO: one frame out, its
/// echo back, compared.
/// The peer opens its window link::settle_ms + 2 ms after acknowledging
/// and flushes whatever the DUT's reconfiguration left on the line; this
/// is how long the DUT waits before transmitting, so its first frame is
/// never the thing that gets flushed.
void wait_for_peer_window() { delay_us(clock, 6000); }

/// How long one echo is waited for, in kernel ticks: four frame times at
/// the rate in force (from the BAUD register, as turnaround_guard()) plus
/// two ticks for the peer's turnaround and the tick's own granularity.
/// Six echoes missed in a row then end well inside the peer's ECHO
/// window (bound_ms(rate, 24): 96 frame times plus 80 ms), so a receiver
/// that rejects every echo still leaves the peer echoing all six - the
/// evidence a verdict on silence asks for. A tick is under a millisecond
/// here, so the budget in ticks is at least the time in milliseconds.
uint32_t echo_wait_ticks() {
    static_assert(P::ticks_per_second >= 1000u, "a tick of a millisecond or less");
    const uint32_t bit = (static_cast<uint32_t>(Ul::baud_reg()) * Ul::samples()) / 64u;
    const uint32_t four_frames_us = (48u * bit) / (SysClock::hz / 1'000'000u);
    return 2u + (four_frames_us + 999u) / 1000u;
}

uint16_t echo_first_sent = 0, echo_first_got = 0, echo_first_flags = 0;
uint16_t echo_mismatches(uint8_t bits, uint16_t n) {
    const uint16_t mask = mask_of(bits);
    uint16_t bad = 0;
    wait_for_peer_window();
    echo_first_sent = echo_first_got = echo_first_flags = 0;
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t v = static_cast<uint16_t>(0x5A + i * 37u) & mask;
        line_talk();
        if (!Ul::send(v, 400'000u)) { line_listen(); ++bad; continue; }
        line_listen();
        const std::optional<UsartFrame> got =
            brio::wait_ticks<P>([] { return Ul::rxc_flag(); }, echo_wait_ticks())
                ? std::optional<UsartFrame>(Ul::receive())
                : std::nullopt;
        if (!got || !got->clean() || got->data != v) {
            if (bad == 0) {
                echo_first_sent = v;
                echo_first_got = got ? got->data : 0xFFFF;
                echo_first_flags = got ? static_cast<uint16_t>(
                    (got->frame_error ? 1u : 0u) | (got->parity_error ? 2u : 0u) |
                    (got->overflow ? 4u : 0u)) : 0x8000u;
            }
            ++bad;
        }
    }
    return bad;
}

/// Decimal for a verdict label (one call per expression).
char num_buf[12];
const char* num(uint32_t v) {
    uint8_t i = 11;
    num_buf[i] = 0;
    if (v == 0) num_buf[--i] = '0';
    while (v != 0 && i != 0) {
        num_buf[--i] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    return &num_buf[i];
}

/// Drain the receiver and report what came in.
struct Drain {
    uint16_t frames = 0;
    uint16_t ferr = 0;
    uint16_t perr = 0;
    uint16_t ovf = 0;
    uint16_t last = 0;
    uint16_t sum = 0;
};
/// Read frames for a whole window instead of draining at the end: the
/// receive FIFO holds three, so anything longer must be collected live.
Drain collect(uint16_t ms) {
    Drain d{};
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < ms) {
        if (!Ul::rxc_flag()) continue;
        const UsartFrame f = Ul::receive();
        ++d.frames;
        if (f.frame_error) ++d.ferr;
        if (f.parity_error) ++d.perr;
        if (f.overflow) ++d.ovf;
        d.last = f.data;
        d.sum = static_cast<uint16_t>(d.sum + f.data);
    }
    return d;
}

Drain drain(uint16_t max = 64) {
    Drain d{};
    while (Ul::rxc_flag() && d.frames < max) {
        const UsartFrame f = Ul::receive();
        ++d.frames;
        if (f.frame_error) ++d.ferr;
        if (f.parity_error) ++d.perr;
        if (f.overflow) ++d.ovf;
        d.last = f.data;
        d.sum = static_cast<uint16_t>(d.sum + f.data);
    }
    return d;
}

/// Wait for the line to fall quiet again, bounded.
void quiet(uint16_t ms) { delay_us(clock, static_cast<uint32_t>(ms) * 1000u); }

/// Auto-baud on the DUT, configured in ONE store: on a shared line the
/// loop-back must be there from the first write, because a receiver that
/// listens to a floating pin even for a moment loses the armed WFB (the
/// single-board half measured exactly that).
bool dut_autobaud(uint32_t fallback, bool lin, UsartAbWindow w = UsartAbWindow::wdw0) {
    const uint16_t r = usart_baud_reg(SysClock::hz, fallback);
    if (r == 0) return false;
    const bool ok = Ul::init({.route = link_route,
                              .rx_mode = lin ? UsartRxMode::linauto : UsartRxMode::genauto,
                              .baud = r,
                              .tx = !shared_line(),
                              .loop_back = shared_line(),
                              .ab_window = w});
    if (shared_line()) {
        TxPin::input();
        pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
    }
    Ul::flush_rx();
    Ul::clear_break();
    Ul::clear_isf();
    return ok;
}

/// IRCOM on the DUT: the IrdaLink task on the crossed pair, the resource
/// on a shared line (the task has no loop-back knob, and here the
/// receiver must listen to the pad).
/// `invert_rx` sets PE1's INVEN first, for a peer whose coder pulses the
/// other way (letter s) - BEFORE the receiver is up, because toggling
/// INVEN is an edge on the pin (DS40002247B 18.3.2.3), and flushed after.
bool dut_ircom(uint8_t txpl, uint8_t rxpl, uint32_t rate = 115'200, bool invert_rx = false) {
    rxd_invert(invert_rx);
    if (!shared_line()) {
        const bool ok = Irda::init(clock, rate, txpl, rxpl);
        Ul::flush_rx();
        return ok;
    }
    const uint16_t r = usart_baud_reg(SysClock::hz, rate);
    if (r == 0) return false;
    const bool ok = Ul::init({.route = link_route, .mode = UsartMode::ircom,
                              .baud = r, .tx = false, .loop_back = true,
                              .tx_pulse = txpl, .rx_pulse = rxpl});
    TxPin::input();
    pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
    Ul::flush_rx();
    return ok;
}

/// Point the pulse-width meter at whichever pad the peer's traffic
/// arrives on: the DUT's RXD on the crossed pair, its own TXD pad on a
/// shared line.
void watch_incoming() {
    if (shared_line()) ChTx::source(EvPin<TxPin>{});
    else ChTx::source(EvPin<RxPin>{});
    Meter::init(clock, ChTx{}, TcbClock::div1, /*low=*/true);
}

// ---- x: the clock comparison ---------------------------------------------------
// Not part of `y`: it is metrology, not a pass/fail of the USART. The
// peer transmits 0x00 frames - START plus eight zero bits = nine bit
// times of continuous low, timed by ITS baud generator, i.e. by ITS
// crystal with no software in the path - and the DUT's pulse-width
// meter reads each pulse in ITS own crystal time. The rate is one at
// which the PEER's generator is what this board's is, so that the
// expected width is exactly 9 x reg / 4 ticks (S = 16, reg this board's
// BAUD) and the ratio measured/expected is the ratio of the two clocks,
// nothing else: 3600 baud against an avrxt peer (both ends compute BAUD
// 26667, the same quantization at both ends), 3750 against a samc21 one
// (BAUD 25600 here, exact; 400.0 on that peer's FRACTIONAL generator,
// exact too - its arithmetic one would be 0.1 % off at either rate). The
// pulse is about 60000 ticks (17 ppm per tick); sixteen pulses averaged
// resolve a few ppm. Each capture reads one tick short at div1
// (test_avr_timer's finding: capture = interval - 1 CLK_PER), which at
// 60000 ticks would masquerade as 17 ppm - corrected below.

void tx_clocks() {
    print(serial, "x clock comparison: the peer board's 9-bit low pulses in this board's crystal time", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const uint8_t kind = ask_peer_kind();
    // At 20 MHz neither rate is exact here; 4000 baud is (BAUD 20000), and
    // on either peer's generator too (a samc21 peer's 375.0, a DA/DB's
    // 24000), so the AVR EA asks it of any peer.
    const uint32_t rate = !at24 ? 4000u : (kind == link::peer_samc21 ? 3750u : 3600u);
    const uint16_t reg = usart_baud_reg(SysClock::hz, rate);
    print(serial, "  peer kind ", hex(kind), ": ", rate, " baud (BAUD ", reg,
          " here, the peer's generator exact or identical there)", crlf);
    link::Params a{};
    a.cfg.rate = rate;
    a.count = 40;
    a.ms = bound_ms(rate, 40);
    a.value = 0x00;
    a.pattern = link::pattern_fixed;
    if (!peer_act(link::Op::send, a)) {
        verdict("the peer accepts SEND", false);
        (void)link_command_mode();
        return;
    }
    verdict("the peer accepts SEND", true);
    watch_incoming();
    clear_captures();
    uint32_t sum = 0;
    uint16_t seen = 0, wmin = 0xFFFF, wmax = 0, discard = 2;
    uint16_t last_n = captures;
    // Forty frames at 4000 baud are 100 ms (110 ms at 3600): the pulses
    // are taken for at most 400 ms on the tick, and the count judged below
    // says whether the window ended on sixteen or on the bound.
    (void)brio::wait_ticks<P>(
        [&] {
            copy_meter();
            const uint16_t n = captures;
            if (n == last_n) return false;
            last_n = n;
            const uint16_t w = static_cast<uint16_t>(last_width + 1);   // the div1 short-read
            if (discard) {                                              // mode-switch edges
                --discard;
                return false;
            }
            sum += w;
            if (w < wmin) wmin = w;
            if (w > wmax) wmax = w;
            ++seen;
            return seen >= 16;
        },
        brio::ticks_from_ms<P>(400));
    T0::enable_capt_interrupt(false);
    T0::disable();
    // The rest of the forty frames out first; a refusal in the report
    // makes the verdicts below skips.
    (void)peer_said(150);
    verdict("16 pulses captured", seen == 16);
    if (seen == 16) {
        const int64_t expected4 = 16LL * 9 * reg;                   // 4 x expected sum
        const int64_t ppm = ((4LL * static_cast<int64_t>(sum) - expected4) * 1'000'000LL)
                            / expected4;                            // + = B slow
        const int64_t b_fast = -ppm;
        print(serial, "  pulse mean ", sum / 16u, ".", (sum % 16u) * 10u / 16u,
              " ticks (nominal ", static_cast<uint32_t>(expected4 / 64u), ".",
              static_cast<uint32_t>((expected4 % 64u) * 10u / 64u),
              "), spread ", wmin, "..", wmax, crlf);
        print(serial, "  the peer board runs ", b_fast >= 0 ? "+" : "-",
              static_cast<uint32_t>(b_fast >= 0 ? b_fast : -b_fast),
              at24 ? " ppm against this board's crystal (single tick = 17 ppm)"
                   : " ppm against this board's crystal (single tick = 22 ppm)", crlf);
        // Printed, not judged: neither board's crystal has a part number
        // on record, so no tolerance bounds their difference.
    }
    quiesce();
    (void)link_command_mode();
}

// ---- v: the wiring probe -------------------------------------------------------
// Not part of `y`: it needs the peer's own console command '2' started
// at the same time, and it is the answer to "is the desk wired the way
// this suite expects?" - a question no in-band protocol can ask when
// the wires are the thing that is broken. Each board drives its four link
// pins with four square waves - PE0..PE3 at 2, 4, 8 and 16 Hz here, and on
// the peer the pin each of the DUT's would meet in the crossed-pair
// convention at the rate of the DUT pin it stands for - and counts the
// edges on them while the other drives: the rate a pin hears names the
// far pin it is tied to.

constexpr uint16_t probe_ms = 6000;
constexpr uint16_t probe_half_ms[4] = {250, 125, 62, 31};

#if defined(USART4)
void probe_drive() {
    PORTE.DIRSET = 0x0Fu;
    for (uint16_t t = 0; t < probe_ms; ++t) {
        uint8_t out = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if ((t / probe_half_ms[i]) & 1u) out = static_cast<uint8_t>(out | (1u << i));
        }
        PORTE.OUT = static_cast<uint8_t>((PORTE.OUT & 0xF0u) | out);
        delay_us(clock, 1000);
    }
    PORTE.DIRCLR = 0x0Fu;
}

void probe_listen(uint16_t* edges) {
    PORTE.DIRCLR = 0x0Fu;
    for (uint8_t i = 0; i < 4; ++i) pinctrl_of('E', i) |= PORT_PULLUPEN_bm;
    uint8_t prev = static_cast<uint8_t>(PORTE.IN & 0x0Fu);
    for (uint16_t t = 0; t < probe_ms; ++t) {
        delay_us(clock, 1000);
        const uint8_t now = static_cast<uint8_t>(PORTE.IN & 0x0Fu);
        const uint8_t ch = static_cast<uint8_t>(now ^ prev);
        for (uint8_t i = 0; i < 4; ++i) {
            if (ch & (1u << i)) ++edges[i];
        }
        prev = now;
    }
    for (uint8_t i = 0; i < 4; ++i) pinctrl_of('E', i) &= static_cast<uint8_t>(~PORT_PULLUPEN_bm);
}

#else
/// The link's four pads as one nibble of its port (PE0..PE3, or on the
/// AVR EA PC4..PC7 - the PE pads, their jumpered partners, stay inputs).
constexpr uint8_t probe_mask = static_cast<uint8_t>(0x0Fu << link_pin0);

void probe_drive() {
    volatile PORT_t& port = port_by_letter(link_port);
    port.DIRSET = probe_mask;
    for (uint16_t t = 0; t < probe_ms; ++t) {
        uint8_t out = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if ((t / probe_half_ms[i]) & 1u) out = static_cast<uint8_t>(out | (1u << i));
        }
        port.OUT = static_cast<uint8_t>((port.OUT & static_cast<uint8_t>(~probe_mask)) |
                                        static_cast<uint8_t>(out << link_pin0));
        delay_us(clock, 1000);
    }
    port.DIRCLR = probe_mask;
}

void probe_listen(uint16_t* edges) {
    volatile PORT_t& port = port_by_letter(link_port);
    port.DIRCLR = probe_mask;
    for (uint8_t i = 0; i < 4; ++i) pinctrl_of(link_port, link_pin0 + i) |= PORT_PULLUPEN_bm;
    uint8_t prev = static_cast<uint8_t>((port.IN & probe_mask) >> link_pin0);
    for (uint16_t t = 0; t < probe_ms; ++t) {
        delay_us(clock, 1000);
        const uint8_t now = static_cast<uint8_t>((port.IN & probe_mask) >> link_pin0);
        const uint8_t ch = static_cast<uint8_t>(now ^ prev);
        for (uint8_t i = 0; i < 4; ++i) {
            if (ch & (1u << i)) ++edges[i];
        }
        prev = now;
    }
    for (uint8_t i = 0; i < 4; ++i) {
        pinctrl_of(link_port, link_pin0 + i) &= static_cast<uint8_t>(~PORT_PULLUPEN_bm);
    }
}

#endif

int8_t probe_source(uint16_t edges) {
    if (edges < 8) return -1;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t want = probe_ms / probe_half_ms[i];
        if (edges * 4u >= want * 3u && edges * 3u <= want * 4u) return static_cast<int8_t>(i);
    }
    return -2;
}

void tv_wiring() {
    print(serial, "v wiring probe - start the peer board's console command '2' now: this end "
                  "listens 6 s, then drives 6 s", crlf);
    quiesce();
    uint16_t edges[4] = {0, 0, 0, 0};
    probe_listen(edges);
    probe_drive();
    bool crossed = true;
    for (uint8_t i = 0; i < 4; ++i) {
        const int8_t src = probe_source(edges[i]);
#if defined(USART4)
        print(serial, "  here PE", i, ": ", edges[i], " edges -> ");
#else
        print(serial, "  here PC", static_cast<uint8_t>(i + link_pin0), ": ", edges[i],
              " edges -> ");
#endif
        if (src >= 0) print(serial, "the peer's PE", static_cast<uint8_t>(src), crlf);
        else if (src == -1) print(serial, "nothing", crlf);
        else print(serial, "several drivers or noise", crlf);
        // PE3 is open on a desk of three wires and meets the peer's
        // PE3-role pin on one of four (an avrxt peer's PE3, a samc21 peer's
        // PA17): both are the crossed pair.
        const int8_t want = i == 0 ? 1 : (i == 1 ? 0 : (i == 2 ? 2 : -1));
        if (src != want && !(i == 3 && src == 3)) crossed = false;
    }
    verdict("the desk carries the crossed pair (PE0-PE1, PE1-PE0, PE2-PE2, PE3 open or PE3-PE3)",
            crossed);
    quiesce();
    (void)link_command_mode();
}

// ---- j: the rendezvous ---------------------------------------------------------

void tj_link() {
    print(serial, "j rendezvous: ping, IDENT, a bad checksum, a desync, the peer's clock",
          crlf);
    quiesce();
    const bool found = ensure_link();
    print(serial, "  topology: ", shared_line() ? "SHARED LINE (one wire between the two "
                                                  "TXD pads, half duplex)"
                                                : "full duplex (the crossed pair)", crlf);
    verdict("command mode on " LINK_USART " (8N1, 115200)", found);
    verdict("the peer answers a ping", found && command(link::Op::ping));

    link::Ident d{};
    const bool got = peer_ident(d);
    verdict("IDENT answered", got);
    if (got) {
        // The label is NUL PADDED, not terminated: eight characters fill it.
        char label[9] = {};
        for (uint8_t i = 0; i < 8; ++i) label[i] = d.label[i];
        print(serial, "  peer label='", static_cast<const char*>(label), "' clock=",
              d.xtal ? "XTAL" : "RC",
              " sanity=", hex(d.sanity), " fw=", hex(d.version), crlf);
        // A SECOND CHIP, not a name: the label is the peer's id, and the
        // half needs only that it is NOT this board - which board sits
        // where is the manifest's, never the firmware's.
        const std::string_view mine = board_id();
        uint8_t n = 0;
        while (n < 8 && d.label[n] != 0) ++n;
        bool same = n == mine.size();
        for (uint8_t i = 0; same && i < n; ++i) same = d.label[i] == mine[i];
        verdict("the peer names a board, and not this one", n != 0 && !same);
        verdict("the peer runs usart_peer", d.sanity == link::ident_sanity);
        if (!d.xtal) {
            print(serial, "  NOTE: the peer board's time base is not its crystal - its rates come "
                          "from an RC oscillator", crlf);
        }
    } else {
        verdict("the peer names a board, and not this one", false);
        verdict("the peer runs usart_peer", false);
    }

    // A frame whose checksum does not check out must be refused, not obeyed.
    Ul::flush_rx();
    line_talk();
    put4(link::magic);
    put4(link::byte_of(link::Op::ping));
    put4(0);
    put4(0x00);                                   // not the checksum
    line_listen();
    link::Frame bad;
    verdict("a bad checksum comes back as a NAK",
            recv_frame(bad, 120) && bad.op == link::Op::nak);

    // Raw garbage, the quiet interval, then the link must be there again.
    line_talk();
    for (uint8_t i = 0; i < 12; ++i) put4(static_cast<uint8_t>(0x11u * i));
    line_listen();
    quiet(120);
    (void)link_command_mode();
    verdict("the link recovers after a desync", command(link::Op::ping));

    // The peer's clock, measured in the DUT's crystal time: a stream of
    // 0xFF frames at 9600 whose only low pulse is the start bit.
    link::Params a{};
    a.cfg.rate = 9600;
    a.count = 24;
    a.ms = bound_ms(9600, 24);
    a.value = 0xFF;
    a.pattern = link::pattern_fixed;
    const bool sending = peer_act(link::Op::send, a);
    verdict("the peer accepts SEND", sending);
    watch_incoming();                   // only now: command mode runs at 115200
    clear_captures();
    (void)wait_captures<400>(8);        // judged below: the verdict asks for 8 captures
    const uint16_t w = last_width;
    T0::enable_capt_interrupt(false);
    T0::disable();
    // The peer's report before the verdicts: a refusal skips the leg.
    link::Report r{};
    const bool reported = peer_report(r, 20);
    const int32_t nominal = static_cast<int32_t>(SysClock::hz / 9600u);
    const int32_t err_ppm = nominal ? ((static_cast<int32_t>(w) - nominal) * 10000L) / nominal : 0;
    print(serial, "  peer start bit at 9600: ", w, " DUT ticks (nominal ", nominal,
          "), so the peer board's clock runs ", err_ppm <= 0 ? "+" : "-",
          static_cast<uint32_t>(err_ppm >= 0 ? err_ppm : -err_ppm) / 100u, ".",
          static_cast<uint32_t>(err_ppm >= 0 ? err_ppm : -err_ppm) % 100u,
          " % against the DUT's crystal", crlf);
    verdict("the peer's bit time is within 3 % of the DUT's",
            captures >= 8 && near(w, nominal, nominal / 33));
    verdict("the peer reports the 24 frames it sent", reported && r.count == 24);
    quiesce();
    (void)link_command_mode();
}

// ---- k: the baud matrix, both directions --------------------------------------

struct RateCase { uint32_t rate; bool clk2x; };

void tk_baud() {
    print(serial, "k baud matrix across the wire (8N1, echoed by the peer)", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    // 300 baud is NOT in the list: at CLK_PER = 24 MHz it would need
    // BAUD = 320000, five times what the register holds - the slowest
    // rate this clock can express is 1465 baud.
    const RateCase cases[] = {
        {2400, false}, {9600, false}, {115'200, false}, {230'400, false},
        {460'800, false}, {921'600, false}, {1'000'000, false}, {2'000'000, true},
    };
    for (const RateCase& rc : cases) {
        link::Cfg c{};
        c.rate = rc.rate;
        c.flags = rc.clk2x ? link::flag_clk2x : 0;
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.ms = bound_ms(rc.rate, 16);
        if (!act(link::Op::echo, a, num(rc.rate))) continue;
        const bool up = dut_link(c);
        const uint16_t bad = up ? echo_mismatches(8, 8) : 8;
        link::Report r{};
        const bool have = peer_report(r, 10);
        print(serial, "  ", rc.rate, rc.clk2x ? " (CLK2X)" : "", ": BAUD=",
              usart_baud_reg(SysClock::hz, rc.rate, rc.clk2x ? 8 : 16),
              " echoes wrong=", bad, " peer count=", have ? r.count : 0,
              " ferr=", have ? r.ferr : 0, " perr=", have ? r.perr : 0,
              " ovf=", have ? r.ovf : 0, crlf);
        if (bad != 0) {
            print(serial, "    first mismatch: sent ", hex(echo_first_sent), " got ",
                  hex(echo_first_got), " flags ", hex(echo_first_flags), crlf);
        }
        verdict(num(rc.rate), " baud: every echo matches", up && bad == 0);
        verdict(num(rc.rate), " baud: the peer counted 8 clean frames",
                have && r.count == 8 && r.ferr == 0 && r.perr == 0 && r.ovf == 0);
    }
    quiesce();
    (void)link_command_mode();
}

// ---- l: the frame matrix across the wire --------------------------------------

struct FmtCase { uint8_t bits; uint8_t parity; uint8_t stop; const char* name; };

void tl_frames_cross() {
    print(serial, "l frame formats across the wire at 115200 (echoed by the peer)", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const FmtCase cases[] = {
        {5, 0, 1, "5N1"}, {6, 2, 2, "6O2"}, {7, 1, 1, "7E1"},
        {8, 2, 2, "8O2"}, {8, 1, 2, "8E2"},
        {link::bits9_low, 0, 1, "9LN1"}, {link::bits9_high, 0, 1, "9HN1"},
        {link::bits9_low, 1, 1, "9LE1"},
    };
    for (const FmtCase& fc : cases) {
        link::Cfg c{};
        c.rate = 115'200;
        c.bits = fc.bits;
        c.parity = fc.parity;
        c.stop = fc.stop;
        link::Params a{};
        a.cfg = c;
        a.count = 6;
        a.ms = bound_ms(115'200, 20);
        if (!act(link::Op::echo, a, fc.name)) continue;
        const bool up = dut_link(c);
        const uint16_t bad = up ? echo_mismatches(fc.bits, 6) : 6;
        link::Report r{};
        const bool have = peer_report(r, 10);
        verdict(fc.name, " across the wire", up && bad == 0 && have && r.count == 6 &&
                                             r.ferr == 0 && r.perr == 0);
        if (!(up && bad == 0)) {
            print(serial, "    ", fc.name, ": wrong=", bad, " peer count=",
                  have ? r.count : 0, " ferr=", have ? r.ferr : 0,
                  " perr=", have ? r.perr : 0, crlf);
        }
    }

    // SBMODE is a TRANSMITTER setting: the receiver never looks past the
    // first stop bit, so the two asymmetric pairings must both be clean.
    for (uint8_t k = 0; k < 2; ++k) {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.stop = k == 0 ? 2 : 1;
        link::Cfg dc = pc;
        dc.stop = k == 0 ? 1 : 2;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 20);
        const bool sent = peer_act(link::Op::echo, a);
        const bool up = sent && dut_link(dc);
        const uint16_t bad = up ? echo_mismatches(8, 6) : 6;
        link::Report r{};
        const bool have = peer_report(r, 10);
        verdict(k == 0 ? "DUT 1 stop bit receives the peer's 2"
                       : "DUT 2 stop bits received by the peer's 1",
                up && bad == 0 && have && r.count == 6 && r.ferr == 0);
    }
    quiesce();
    (void)link_command_mode();
}

// ---- m: errors injected from the other board ----------------------------------

void tm_errors() {
    print(serial, "m injected errors: parity, baud mismatch, overflow, a break", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }

    // 1. The peer transmits with odd parity into a receiver set to even.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.parity = 2;                                  // odd
        link::Cfg dc = pc;
        dc.parity = 1;                                  // even
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        a.pattern = link::pattern_counting;
        const bool sent = peer_act(link::Op::send, a);
        const bool up = sent && dut_link(dc);
        const Drain d = collect(bound_ms(115'200, 12));
        (void)peer_said();              // a refusal makes the verdicts below skips
        print(serial, "  odd into even: frames=", d.frames, " perr=", d.perr,
              " ferr=", d.ferr, " last=", hex(d.last), crlf);
        verdict("every frame of a wrong parity flags PERR",
                up && d.frames == 6 && d.perr == 6);
        verdict("the data of a PERR frame is still readable",
                d.frames == 6 && d.last == 0x5F);
        (void)link_command_mode();
    }

    // 2. The same frames through the Uart TASK: counted and dropped.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.parity = 2;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        a.aux16 = 40;              // Uart::init holds TX idle for 10 ms first
        const bool sent = peer_act(link::Op::send, a);
        UlTx::init(clock, 115'200u);
        if (shared_line()) {
            Ul::enable_tx(false);
            Ul::loop_back(true);
            TxPin::input();
            pinctrl_of(link_port, link_pin0 + 0u) |= PORT_PULLUPEN_bm;
        }
        Ul::frame({.bits = UsartBits::eight, .parity = UsartParity::even});
        Ul::enable_rxc_interrupt(true);
        // The reconfiguration itself moved the pad, and a moved pad is a
        // start bit to a loop-back receiver: let that settle, throw it
        // away, and only then start counting.
        quiet(4);
        uint8_t b, delivered = 0;
        while (UlTx::read_byte(b)) {
        }
        UlTx::clear_errors();
        Ul::flush_rx();
        delivered = 0;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < bound_ms(115'200, 12)) {
            if (UlTx::read_byte(b)) ++delivered;
        }
        const uint8_t pe = UlTx::parity_errors();
        const bool any = delivered != 0;
        Ul::enable_rxc_interrupt(false);
        (void)peer_said();              // a refusal makes the verdicts below skips
        print(serial, "  Uart task: parity_errors=", pe, " bytes delivered=", delivered,
              crlf);
        verdict("the Uart task counts the parity errors", sent && pe == 6);
        verdict("and delivers none of those bytes", !any);
        (void)link_command_mode();
    }

    // 3. Where FERR really begins: the peer sends 0x00 (the frame whose
    //    stop bit has the least margin) at a rate deliberately off.
    {
        const int8_t errs[] = {0, 2, 4, 5, 6, 8, -2, -4, -5, -6, -8};
        int16_t first_pos = 0, first_neg = 0;
        bool refused = false, clean_at_2 = true, ferr_at_8 = true;
        for (int8_t e : errs) {
            const uint32_t rate =
                static_cast<uint32_t>(115'200L + (115'200L * e) / 100L);
            link::Cfg pc{};
            pc.rate = rate;
            link::Cfg dc{};
            dc.rate = 115'200;
            link::Params a{};
            a.cfg = pc;
            a.count = 8;
            a.ms = bound_ms(rate, 16);
            a.value = 0x00;
            a.pattern = link::pattern_fixed;
            if (!act(link::Op::send, a, "a rate off the nominal")) continue;
            (void)dut_link(dc);
            const Drain d = collect(bound_ms(rate, 16));
            (void)peer_said();
            refused = refused || leg_refused;
            print(serial, "  ", e >= 0 ? "+" : "-", e >= 0 ? e : -e, " %: frames=",
                  d.frames, " ferr=", d.ferr, leg_refused ? " (refused)" : "", crlf);
            if (!leg_refused && d.ferr != 0) {
                if (e > 0 && first_pos == 0) first_pos = e;
                if (e < 0 && first_neg == 0) first_neg = e;
            }
            if ((e == 2 || e == -2) && d.ferr != 0) clean_at_2 = false;
            if ((e == 8 || e == -8) && d.ferr == 0) ferr_at_8 = false;
            if (e == 0) verdict("no error at the nominal rate", d.frames == 8 && d.ferr == 0);
            (void)link_command_mode();
        }
        print(serial, "  FERR onset: +", first_pos, " %, ", first_neg, " % (table 27-4 "
              "gives -4.19/+4.14 % for D = 9)", crlf);
        leg_refused = refused;          // a refused rate takes the sweep's verdicts with it
        // Where the onset lands between the table's limits and the sweep's
        // ends is printed. Judged: +-2 % is inside table 27-4's -4.19/+4.14 %
        // by over 2 %, against both generators' rounding (0.16 % each at
        // most) and two crystals' difference; at +-8 % the receiver's
        // stop-bit sample (the middle of the tenth bit) lands in the next
        // frame's start bit (+8 %) or the frame's last data bit (-8 %),
        // both low for 0x00 frames back to back: FERR cannot be missed.
        verdict("a rate error of +-2 %, well inside the operational range, is clean",
                clean_at_2);
        verdict("a rate error of +-8 %, well outside it, flags FERR", ferr_at_8);
    }

    // 4. A flood into a receiver that reads late: BUFOVF on the right frame.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 8;
        a.ms = bound_ms(115'200, 16);
        a.value = 0xB0;
        a.pattern = link::pattern_counting;
        const bool sent = peer_act(link::Op::blast, a);
        (void)dut_link(pc);
        quiet(bound_ms(115'200, 16));       // read LATE on purpose: the FIFO must overflow
        const Drain d = drain();
        (void)peer_said();                  // a refusal makes the verdicts below skips
        print(serial, "  blast of 8: drained=", d.frames, " ovf=", d.ovf,
              " last=", hex(d.last), crlf);
        verdict("only three frames survive a flood", sent && d.frames == 3);
        verdict("the last of them is the newest and carries BUFOVF",
                d.frames == 3 && d.ovf == 1 && d.last == 0xB7);
        (void)link_command_mode();
    }

    // 5. A break on the wire: a normal receiver sees FERR with data zero.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 20;                                   // bit times held low
        a.ms = 200;
        const bool sent = peer_act(link::Op::brk, a);
        (void)dut_link(pc);
        const Drain d = collect(120);
        (void)peer_said();                  // a refusal makes the verdict below a skip
        print(serial, "  break of 20 bit times: frames=", d.frames, " ferr=", d.ferr,
              " last=", hex(d.last), crlf);
        verdict("a break arrives as FERR with data 0x00",
                sent && d.frames >= 1 && d.ferr >= 1 && d.last == 0x00);
        (void)link_command_mode();
    }
    quiesce();
    (void)link_command_mode();
}

// ---- n: waveforms only a bit-banger can make ----------------------------------

/// One bit-bang action and what the DUT made of it, the peer's report
/// read after it: a refusal leaves leg_refused raised for the caller. A
/// command the link lost fails by name (act()) and returns nothing.
Drain bitbang_run(uint32_t rate, uint8_t value, uint16_t frames, int8_t cell, int8_t pct,
                  uint16_t break_bits, const link::Cfg& dut_cfg, uint16_t extra_ms = 0) {
    link::Params a{};
    a.cfg.rate = rate;
    a.count = frames;
    a.ms = bound_ms(rate, static_cast<uint16_t>(frames * 6 + break_bits));
    a.value = value;
    a.cell = cell;
    a.pct = pct;
    a.aux16 = break_bits;
    if (!act(link::Op::bitbang, a, "a bit-banged run")) return Drain{};
    (void)dut_link(dut_cfg);
    const Drain d = collect(static_cast<uint16_t>(a.ms + extra_ms));
    (void)peer_said();
    return d;
}

void tn_waveforms() {
    print(serial, "n bit-banged waveforms: glitches, a rate error, a distorted cell, ABW",
          crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    link::Cfg base{};
    base.rate = 9600;

    // 1. Sub-bit low pulses on an idle line: where does a start bit start
    //    being believed? The DUT measures each pulse it sees through the
    //    event system, so the width is a fact and not a claim.
    {
        const uint16_t widths[] = {6, 30, 150, 625, 1250, 1562, 1875, 2500};
        uint16_t first_accepted = 0;
        bool refused = false, all_ran = true;
        for (uint16_t w : widths) {
            link::Params a{};
            a.cfg.rate = 9600;
            a.count = 4;
            a.ms = 300;
            a.aux16 = w;
            a.aux8 = 200;                                // gap between pulses, us
            if (!act(link::Op::glitch, a, "a glitch run")) {
                all_ran = false;
                continue;
            }
            (void)dut_link(base);
            const Drain d = collect(80);
            // Nothing received proves nothing unless the peer pulsed: the
            // verdicts that expect silence ask its report.
            const PeerSaid said = peer_said();
            refused = refused || leg_refused;
            all_ran = all_ran && (said.ran || leg_refused);
            print(serial, "  low pulse of ", w, " CPU cycles: frames=", d.frames,
                  " ferr=", d.ferr, said.ran ? "" : " (the peer did not report it ran)", crlf);
            if (said.ran && d.frames != 0 && first_accepted == 0) first_accepted = w;
            if (w == 6) verdict("a 6-cycle glitch is not a start bit", said.ran && d.frames == 0);
            if (w == 625) verdict("a quarter-bit glitch is not a start bit", said.ran && d.frames == 0);
            if (w == 2500) verdict("a full-bit low IS taken as a start bit", d.frames != 0);
            (void)link_command_mode();
        }
        print(serial, "  narrowest accepted low pulse: ", first_accepted,
              " CPU cycles of a 2500-cycle bit", crlf);
        leg_refused = refused;          // a refused width takes the sweep's verdict with it
        // The start bit is believed when two of samples 8, 9, 10 read low,
        // sample 1 being the first low one (25.3.3.2.1 on the EA, 27.3.3.2.1
        // on the DB), up to a sixteenth of a bit after the edge: the middle
        // sample sits 8/16..9/16 of a bit after it. A pulse of 8/16 (1250
        // cycles) is believed only on a zero phase, one of 10/16 (1562)
        // always: of the widths swept, 1250 or 1562.
        verdict("the start-bit threshold sits between 8/16 and 10/16 of a bit",
                all_ran && first_accepted >= 1250 && first_accepted <= 1562);
    }

    // 2. A UNIFORM rate error, generated by counting cycles instead of by
    //    a baud register: this is the operational range of 27.3.3.2.3
    //    measured directly, free of the divisor's quantization.
    {
        const int8_t errs[] = {0, 2, 3, 4, 5, 6, -2, -3, -4, -5, -6};
        int16_t pos = 0, neg = 0;
        bool refused = false;
        for (int8_t e : errs) {
            const uint32_t rate = static_cast<uint32_t>(9600L + (9600L * e) / 100L);
            const Drain d = bitbang_run(rate, 0x00, 6, -1, 0, 0, base);
            refused = refused || leg_refused;
            print(serial, "  ", e >= 0 ? "+" : "-", e >= 0 ? e : -e, " %: frames=",
                  d.frames, " ferr=", d.ferr, crlf);
            if (!leg_refused && d.ferr != 0) {
                if (e > 0 && pos == 0) pos = e;
                if (e < 0 && neg == 0) neg = e;
            }
            if (e == 0) verdict("a bit-banged frame at the nominal rate is clean",
                                d.frames == 6 && d.ferr == 0);
            (void)link_command_mode();
        }
        print(serial, "  bit-banged FERR onset: +", pos, " %, ", neg, " %", crlf);
        leg_refused = refused;          // a refused rate takes the sweep's verdict with it
        // Table 27-4's range is -4.19/+4.14 % for nine bits (the EA's 25-3
        // alike); the bit-banged rate is the peer's cycle count, exact to a
        // cycle in 2500 (0.04 %), on its crystal: +-3 % sits over 1 % inside,
        // so clean through 3; where the onset lands past 4 is printed.
        verdict("the measured operational range brackets the data sheet's +-4 %",
                (pos == 0 || pos >= 4) && (neg == 0 || neg <= -4));
    }

    // 3. ONE cell stretched: not a rate error at all - a single boundary
    //    displaced, which the stop bit's sample survives until the shift
    //    reaches half a cell.
    {
        const int8_t pcts[] = {10, 20, 30, 40, 50, 60, 70};
        int16_t onset = 0;
        bool refused = false;
        for (int8_t p : pcts) {
            const Drain d = bitbang_run(9600, 0x00, 4, 5, p, 0, base);
            refused = refused || leg_refused;
            if (!leg_refused && d.ferr != 0 && onset == 0) onset = p;
            print(serial, "  cell 5 +", p, " %: frames=", d.frames, " ferr=", d.ferr, crlf);
            (void)link_command_mode();
        }
        print(serial, "  one stretched cell breaks the frame at +", onset, " %", crlf);
        leg_refused = refused;          // a refused cell takes the sweep's verdict with it
        // The stop bit's middle sample sits 8/16..9/16 of a cell into it
        // (the start edge's sixteenth of phase), and two of the three
        // centre samples decide: the stretched data cell reaches the middle
        // one from +50 % on a zero phase and always from +56.25 %. Of the
        // steps swept, the onset is +50 % (a stretch ending on the sample)
        // or +60 %.
        verdict("a single stretched cell survives to half a cell and breaks by +60 %",
                onset == 50 || onset == 60);
    }

    // 4. The LIN auto-baud window: the sync field's bit pair is what ABW
    //    measures, so distorting one of its cells is the only honest probe.
    //    Where each window's edge falls is printed (WDW0's was measured
    //    marginal, refused at one step and taken at the next:
    //    docs/avrxt/usart.md); what is judged is that each window takes
    //    the mildest distortion, +12 % of a cell - 6 % of the pair, inside
    //    the narrowest window's 15 % - from a peer whose report says it
    //    sent it.
    {
        const UsartAbWindow windows[4] = {UsartAbWindow::wdw1, UsartAbWindow::wdw0,
                                          UsartAbWindow::wdw2, UsartAbWindow::wdw3};
        const char* names[4] = {"WDW1 (32+-5)", "WDW0 (32+-6)", "WDW2 (32+-7)",
                                "WDW3 (32+-8)"};
        const int8_t pcts[] = {12, 16, 20, 24, 28, 32, 36, 40, 44};
        for (uint8_t wi = 0; wi < 4; ++wi) {
            int16_t last_ok = 0, first_bad = 0;
            bool refused = false, mildest = false;
            for (int8_t p : pcts) {
                link::Params a{};
                a.cfg.rate = 9600;
                a.count = 1;
                a.ms = 300;
                a.value = 0x55;
                a.cell = 2;
                a.pct = p;
                a.aux16 = 20;                            // a real LIN break
                if (!act(link::Op::bitbang, a, names[wi])) continue;
                (void)dut_autobaud(9600u, true, windows[wi]);
                quiet(120);
                const bool bdf = Ab::break_detected();
                const bool isf = Ab::sync_error();
                Ab::recover();
                (void)link_command_mode();
                const PeerSaid said = peer_said();
                refused = refused || leg_refused;
                if (!said.ran) continue;                 // nothing sent, nothing learned
                if (bdf && !isf) last_ok = p;
                else if (first_bad == 0) first_bad = p;
                if (p == pcts[0]) mildest = bdf && !isf;
            }
            print(serial, "  ", names[wi], ": accepted up to +", last_ok,
                  " %, refused from +", first_bad, " %", crlf);
            leg_refused = refused;      // a refused step takes the window's verdict with it
            verdict(names[wi], " takes a sync field with one cell 12 % long", mildest);
        }
        leg_refused = false;
    }
    quiesce();
    (void)link_command_mode();
}

// ---- o: auto-baud against a foreign sender ------------------------------------

void to_autobaud_foreign() {
    print(serial, "o auto-baud against the peer board, a genuinely foreign clock", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const uint32_t rates[] = {9600, 57'600, 230'400, 123'456};
    for (uint32_t rate : rates) {
        for (uint8_t kind = 0; kind < 2; ++kind) {
            link::Params a{};
            a.cfg.rate = rate;
            a.count = 0;
            a.ms = bound_ms(rate, 32);
            a.value = 0x55;                              // the sync character
            a.aux16 = 20;                                // break, in bit times
            a.aux8 = 4;                                  // payload frames
            if (!act(link::Op::autobaud_tx, a, num(rate))) continue;
            // LINAUTO is CONSTRAINED: ABW compares the sync field against the
            // BAUD already in force, so its fallback has to start near the
            // incoming rate (10 % away here, inside WDW0). GENAUTO has no
            // such tie and starts from a wholly unrelated 19200.
            const uint32_t fallback = kind ? rate * 9u / 10u : 19'200u;
            const bool up = dut_autobaud(fallback, kind != 0);
            if (!kind) Ab::arm_break();
            // BDF is cleared by the next DATA frame, and the payload follows
            // the sync field immediately: latch it as it happens.
            bool bdf = false, isf = false;
            uint16_t measured = 0;
            Drain d{};
            const uint32_t t0 = Ticker::millis();
            while (Ticker::millis() - t0 < static_cast<uint32_t>(a.ms) + 60u) {
                if (!bdf && Ab::break_detected()) {
                    bdf = true;
                    measured = Ab::measured_baud_reg();
                }
                if (Ab::sync_error()) isf = true;
                if (!Ul::rxc_flag()) continue;
                const UsartFrame f = Ul::receive();
                ++d.frames;
                if (f.frame_error) ++d.ferr;
                d.last = f.data;
            }
            if (measured == 0) measured = Ab::measured_baud_reg();
            Ab::recover();
            (void)peer_said();          // a refusal makes the two verdicts below skips
            const uint16_t own = usart_baud_reg(SysClock::hz, rate);
            const int32_t delta = own ? ((static_cast<int32_t>(measured) -
                                          static_cast<int32_t>(own)) * 10000L) / own
                                      : 0;
            print(serial, "  ", rate, kind ? " LINAUTO" : " GENAUTO", ": BAUD measured=",
                  measured, " own=", own, " delta=", delta >= 0 ? "+" : "-",
                  static_cast<uint32_t>(delta >= 0 ? delta : -delta) / 100u, ".",
                  static_cast<uint32_t>(delta >= 0 ? delta : -delta) % 100u,
                  " % BDF=", bdf ? 1 : 0, " ISFIF=", isf ? 1 : 0, " payload=", d.frames,
                  " ferr=", d.ferr, crlf);
            verdict(num(rate), kind ? " LINAUTO learns the foreign rate"
                                    : " GENAUTO learns the foreign rate",
                    up && bdf && !isf && own != 0 && near(measured, own, own / 20));
            verdict(num(rate), kind ? " LINAUTO then reads the payload"
                                    : " GENAUTO then reads the payload",
                    d.frames >= 3 && d.ferr == 0);
            (void)link_command_mode();
        }
    }

    // The constraint itself: a sync field 100 % away from the BAUD in force
    // is refused by LINAUTO and accepted by GENAUTO. Same wire, same sender.
    {
        link::Params a{};
        a.cfg.rate = 9600;
        a.ms = bound_ms(9600, 32);
        a.value = 0x55;
        a.aux16 = 20;
        a.aux8 = 2;
        const bool sent = peer_act(link::Op::autobaud_tx, a);
        (void)dut_autobaud(19'200u, /*lin=*/true);
        bool bdf = false;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < static_cast<uint32_t>(a.ms) + 60u) {
            if (Ab::break_detected()) bdf = true;
        }
        const uint16_t reg = Ab::measured_baud_reg();
        const bool isf = Ab::sync_error();
        Ab::recover();
        // No BDF proves nothing unless the peer sent the field.
        const PeerSaid said = peer_said();
        print(serial, "  LINAUTO at BAUD 19200 against a 9600 sync field: BDF=",
              bdf ? 1 : 0, " BAUD=", reg, " ISFIF=", isf ? 1 : 0, crlf);
        verdict("LINAUTO refuses a sync field outside the window of the BAUD in force",
                sent && said.ran && !bdf);
        (void)link_command_mode();
    }

    // A sync character that is not 0x55 in LINAUTO: ISFIF, the erratum's
    // recovery, and then a retry that works.
    {
        link::Params a{};
        a.cfg.rate = 9600;
        a.ms = bound_ms(9600, 32);
        a.value = 0x53;
        a.aux16 = 20;
        a.aux8 = 2;
        const bool sent = peer_act(link::Op::autobaud_tx, a);
        (void)dut_autobaud(9600u, true);           // the sender's own rate
        bool bdf1 = false;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < static_cast<uint32_t>(a.ms) + 60u) {
            if (Ab::break_detected()) bdf1 = true;
        }
        const bool isf = Ab::sync_error();
        const uint16_t reg = Ab::measured_baud_reg();
        Ab::recover();
        (void)peer_said();                         // a refusal makes the verdict below a skip
        print(serial, "  LINAUTO with sync character 0x53: ISFIF=", isf ? 1 : 0, " BDF=",
              bdf1 ? 1 : 0, " BAUD=", reg, crlf);
        verdict("a sync character that is not 0x55 is refused", sent && isf && !bdf1);
        (void)link_command_mode();

        a.value = 0x55;
        const bool again = peer_act(link::Op::autobaud_tx, a);
        (void)dut_autobaud(9600u, true);
        bool bdf2 = false, isf2 = false;
        const uint32_t t1 = Ticker::millis();
        while (Ticker::millis() - t1 < static_cast<uint32_t>(a.ms) + 60u) {
            if (Ab::break_detected()) bdf2 = true;
            if (Ab::sync_error()) isf2 = true;
        }
        Ab::recover();
        (void)peer_said();                         // a refusal makes the verdict below a skip
        verdict("after recover() the next sync field is learned", again && bdf2 && !isf2);
        (void)link_command_mode();
    }

    // The register's documented floor (0x0064) and ceiling, probed from
    // outside: a sync field too fast, and one too slow to fit BAUD.
    {
        link::Params a{};
        a.cfg.rate = 1'200'000;                          // BAUD would be 80, below 0x64
        a.ms = 200;
        a.value = 0x55;
        a.aux16 = 20;
        a.aux8 = 2;
        const bool sent = peer_act(link::Op::autobaud_tx, a);
        (void)dut_autobaud(19'200u, false);
        Ab::arm_break();
        bool bdf3 = false;
        uint16_t reg3 = 0;
        const uint32_t t2 = Ticker::millis();
        while (Ticker::millis() - t2 < 200u) {
            if (!bdf3 && Ab::break_detected()) { bdf3 = true; reg3 = Ab::measured_baud_reg(); }
        }
        if (reg3 == 0) reg3 = Ab::measured_baud_reg();
        const bool isf3 = Ab::sync_error();
        Ab::recover();
        const PeerSaid said = peer_said();
        // What the receiver makes of it is behaviour 27.3.3.2.5 rules out
        // and brio does not rest on: printed, the one verdict the premise -
        // the peer sent the field.
        print(serial, "  sync at 1.2 Mbaud (BAUD 80, below the documented 0x0064 floor): "
              "BAUD=", reg3, " BDF=", bdf3 ? 1 : 0, " ISFIF=", isf3 ? 1 : 0,
              bdf3 && !isf3 ? " - ACCEPTED below the floor" : " - refused", crlf);
        verdict("the peer sent a sync field below the documented BAUD floor", sent && said.ran);
        (void)link_command_mode();
    }
    quiesce();
    (void)link_command_mode();
}

// ---- p: the multiprocessor filter across the wire ------------------------------

void tp_mpcm_cross() {
    print(serial, "p MPCM: the peer addresses two clients, the DUT filters on one", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const uint8_t groups[4] = {0x41, 3, 0x42, 3};

    // Nine data bits: the ninth marks the address frame.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.bits = link::bits9_low;
        link::Cfg dc = pc;
        dc.flags = link::flag_mpcm;
        link::Params a{};
        a.cfg = pc;
        a.ms = bound_ms(115'200, 24);
        a.value = 0x10;                                  // the data run starts here
        a.groups = 2;
        const bool sent = peer_act(link::Op::send_mpcm, a, groups, 4);
        const bool up = sent && dut_link(dc);
        quiet(bound_ms(115'200, 24));
        // Filtering: only the two address frames may have got through.
        const Drain first = drain();
        (void)peer_said();              // a refusal makes the verdict below a skip
        print(serial, "  filtered: frames=", first.frames, " last=", hex(first.last), crlf);
        verdict("with MPCM on, only the address frames arrive",
                up && first.frames == 2 && first.last == 0x142);
        (void)link_command_mode();
    }

    // The same traffic with the filter opened after the first address.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.bits = link::bits9_low;
        link::Cfg dc = pc;
        dc.flags = link::flag_mpcm;
        link::Params a{};
        a.cfg = pc;
        a.ms = bound_ms(115'200, 24);
        a.value = 0x10;
        a.groups = 2;
        const bool sent = peer_act(link::Op::send_mpcm, a, groups, 4);
        const bool up = sent && dut_link(dc);
        uint16_t addr = 0, data = 0, second = 0;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < 60) {
            if (!Ul::rxc_flag()) continue;
            const UsartFrame f = Ul::receive();
            if (f.data == 0x141 && addr == 0) {
                addr = f.data;
                Ul::multiprocessor(false);               // this client is addressed
            } else if (addr != 0 && second == 0 && (f.data & 0x100u) == 0) {
                ++data;
                if (data == 3) {
                    Ul::multiprocessor(true);            // done: listen for addresses
                }
            } else if ((f.data & 0x100u) != 0 && addr != 0) {
                second = f.data;
            }
        }
        (void)peer_said();              // a refusal makes the verdicts below skips
        print(serial, "  addressed: addr=", hex(addr), " data frames=", data,
              " next address=", hex(second), crlf);
        verdict("the addressed client sees its own data frames",
                up && addr == 0x141 && data == 3);
        verdict("and catches the next group's address after re-arming",
                second == 0x142);
        (void)link_command_mode();
    }

    // The 5..8-bit flavour: the sender must use nine bits, because a
    // transmitter with five to eight data bits can only ever send ones in
    // the stop positions - the receiver reads the sender's ninth bit AS
    // its own first stop bit.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.bits = link::bits9_low;
        link::Cfg dc{};
        dc.rate = 115'200;
        dc.bits = 8;
        dc.stop = 2;
        dc.flags = link::flag_mpcm;
        link::Params a{};
        a.cfg = pc;
        a.ms = bound_ms(115'200, 24);
        a.value = 0x10;
        a.groups = 2;
        const bool sent = peer_act(link::Op::send_mpcm, a, groups, 4);
        const bool up = sent && dut_link(dc);
        quiet(bound_ms(115'200, 24));
        const Drain d = drain();
        (void)peer_said();              // a refusal makes the verdict below a skip
        print(serial, "  8-bit + 2 stop, MPCM: frames=", d.frames, " last=", hex(d.last),
              " ferr=", d.ferr, crlf);
        verdict("the first stop bit filters exactly like the ninth data bit",
                up && d.frames == 2 && d.last == 0x42);
        (void)link_command_mode();
    }
    quiesce();
    (void)link_command_mode();
}

// ---- q: the synchronous roles on a real XCK ------------------------------------

void tq_sync() {
    print(serial, "q synchronous USART on " LINK_XCK ": host, client, and the client's ceiling",
          crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    if (shared_line()) {
        bench.skip("a synchronous link needs XCK wired across (PE2 to PE2) and data on the "
                   "crossed pair; this desk has one shared wire");
        return;
    }
    const uint32_t xcks[] = {100'000, 1'000'000};

    // The DUT drives XCK, the peer follows and sinks.
    for (uint32_t xck : xcks) {
        for (uint8_t inv = 0; inv < 2; ++inv) {
            link::Cfg pc{};
            pc.mode = link::Mode::sync_client;
            pc.rate = xck;
            pc.flags = inv ? link::flag_invert_xck : 0;
            link::Params a{};
            a.cfg = pc;
            a.count = 8;
            a.ms = bound_ms(xck, 40);
            if (!act(link::Op::sink, a, num(xck))) continue;
            const bool up = SyncH::init(clock, xck);
            SyncH::invert_xck(inv != 0);
            wait_for_peer_window();
            uint16_t sum = 0;
            for (uint8_t i = 0; i < 8; ++i) {
                const uint16_t v = static_cast<uint16_t>(0x30 + i);
                (void)Ul::send(v, 400'000u);
                sum = static_cast<uint16_t>(sum + v);
            }
            (void)Ul::wait_line_idle();
            SyncH::invert_xck(false);
            link::Report r{};
            const bool have = peer_report(r, 10);
            print(serial, "  host ", xck, " Hz", inv ? " INVEN" : "", ": peer count=",
                  have ? r.count : 0, " sum=", hex(have ? r.sum : 0), " want=", hex(sum),
                  " ferr=", have ? r.ferr : 0, crlf);
            verdict(num(xck), inv ? " Hz host, inverted XCK" : " Hz host, XCK as it comes",
                    up && have && r.count == 8 && r.sum == sum && r.ferr == 0);
            (void)link_command_mode();
        }
    }

    // Roles reversed: the peer drives XCK, the DUT is the client.
    //
    // The client has to be listening - and QUIET - before the host's first
    // edge. Its command travels on this very USART, so it cannot be armed
    // before the command; it is armed the moment the rendezvous window
    // opens, and the peer is asked for client_lead_ms of extra lead-in
    // (`send` reads aux16 as such: usart_link.hpp) - so the peer's own
    // switch to a host, made after its ack, and this end's switch
    // to a client are both over by the time the receiver is flushed,
    // client_lead_ms / 2 in, and the first edge is the host's first
    // frame's. Whatever the two switches clocked in is thrown away there,
    // never counted.
    constexpr uint16_t client_lead_ms = 20;
    for (uint32_t xck : xcks) {
        link::Cfg pc{};
        pc.mode = link::Mode::sync_host;
        pc.rate = xck;
        link::Params a{};
        a.cfg = pc;
        a.count = 8;
        a.ms = bound_ms(xck, 60);
        a.value = 0x60;
        a.aux16 = client_lead_ms;
        if (!act(link::Op::send, a, num(xck))) continue;
        // And it has to READ AS IT GOES: eight frames do not fit in a
        // three-deep FIFO, so draining after the fact loses five of them
        // whatever the wire did.
        const bool up = SyncC::init();
        quiet(client_lead_ms / 2u);
        Ul::flush_rx();
        const Drain d = collect(static_cast<uint16_t>(a.ms + client_lead_ms + 40u));
        (void)peer_said();              // a refusal makes the verdict below a skip
        uint16_t want = 0;
        for (uint8_t i = 0; i < 8; ++i) want = static_cast<uint16_t>(want + 0x60 + i);
        print(serial, "  client at ", xck, " Hz: frames=", d.frames, " sum=", hex(d.sum),
              " want=", hex(want), " ferr=", d.ferr, crlf);
        verdict(num(xck), " Hz client takes the peer's clock",
                up && d.frames == 8 && d.sum == want && d.ferr == 0);
        (void)link_command_mode();
    }

    // Above the client's CLK_PER/4: the ceiling is supposed to be real.
    {
        const uint32_t xck = SysClock::hz / 2u;          // CLK_PER / 2, twice the ceiling
        link::Cfg pc{};
        pc.mode = link::Mode::sync_host;
        pc.rate = xck;
        link::Params a{};
        a.cfg = pc;
        a.count = 8;
        a.ms = 200;
        a.value = 0x60;
        a.aux16 = client_lead_ms;
        const bool sent = peer_act(link::Op::send, a);
        (void)SyncC::init();
        quiet(client_lead_ms / 2u);
        Ul::flush_rx();
        const Drain d = collect(240u + client_lead_ms);
        // A frame that did not come through proves the ceiling only if the
        // host clocked all eight: the peer's report says so.
        link::Report r{};
        const bool have = peer_report(r, 10);
        const bool clocked = have && (r.flags & link::report_ran) != 0 && r.count == 8;
        uint16_t want = 0;
        for (uint8_t i = 0; i < 8; ++i) want = static_cast<uint16_t>(want + 0x60 + i);
        const bool clean = d.frames == 8 && d.sum == want && d.ferr == 0;
        print(serial, at24 ? "  client at 12 MHz (ceiling is CLK_PER/4 = 6 MHz): frames="
                           : "  client at 10 MHz (ceiling is CLK_PER/4 = 5 MHz): frames=",
              d.frames, " sum=", hex(d.sum), " want=", hex(want), " ferr=", d.ferr,
              "; the peer clocked ", have ? r.count : 0,
              clean ? "  <-- CLEAN: the data sheet's ceiling did not bite" : "", crlf);
        verdict("XCK at twice the client's ceiling does not come through cleanly",
                sent && clocked && !clean);
        (void)link_command_mode();
    }
    quiesce();
    (void)link_command_mode();
}

// ---- r: RS-485 and the XDIR guard time -----------------------------------------

void tr_rs485() {
    print(serial, "r RS-485: the peer receives while a TCB measures XDIR on " LINK_XDIR, crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const uint32_t rates[] = {9600, 115'200};
    for (uint32_t rate : rates) {
        link::Cfg pc{};
        pc.rate = rate;
        link::Params a{};
        a.cfg = pc;
        a.count = 4;
        a.ms = bound_ms(rate, 24);
        if (!act(link::Op::sink, a, num(rate))) continue;
        const bool up = Bus::init(clock, rate);
        wait_for_peer_window();
        Ch2::source(EvPin<XdirPin>{});
        Meter::init(clock, Ch2{}, TcbClock::div1, /*high pulse=*/false);
        clear_captures();
        uint16_t sum = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            const uint16_t v = static_cast<uint16_t>(0x70 + i);
            (void)Bus::send(v, 400'000u);
            sum = static_cast<uint16_t>(sum + v);
            (void)Bus::wait_line_idle(400'000u);
            delay_us(clock, 400);
        }
        copy_meter();
        const uint16_t w = last_width;
        const uint16_t caught = captures;
        T0::enable_capt_interrupt(false);
        T0::disable();
        Ch2::off();
        link::Report r{};
        const bool have = peer_report(r, 10);
        // XDIR leads the start bit by one baud clock and falls after the
        // stop bit: guard + 10 bits of an 8N1 frame.
        const uint32_t bit_ticks = SysClock::hz / rate;
        const uint32_t want = bit_ticks * (Bus::guard_bits + 10u);
        print(serial, "  ", rate, " baud: XDIR high ", w, " ticks (expected ", want,
              " = ", Bus::guard_bits, " guard + 10 frame bits), pulses=", caught,
              ", peer count=", have ? r.count : 0, " sum=", hex(have ? r.sum : 0),
              " want=", hex(sum), " ferr=", have ? r.ferr : 0, crlf);
        verdict(num(rate), " baud: the peer receives every RS-485 frame",
                up && have && r.count == 4 && r.sum == sum && r.ferr == 0);
        // What a wrong guard would change is a whole bit; half a bit tells
        // it, plus the integer bit_ticks' truncation over the eleven bits
        // (under a tick each) and the meter's tick: bit / 2 + 12.
        verdict(num(rate), " baud: XDIR is guard + frame long",
                caught >= 1 && near(w, static_cast<int32_t>(want),
                                    static_cast<int32_t>(bit_ticks / 2 + 12)));
        (void)link_command_mode();
    }
    quiesce();
    (void)link_command_mode();
}

// ---- s: IRCOM on the wire -------------------------------------------------------

/// THE PULSE SENSE OF A SAMC21 PEER'S CODER. This board's IRCOM pins carry
/// "the inverted values of the infrared pulse" (DS40002247B 27.3.3.2.7): a
/// 0 bit leaves as a LOW pulse on an idle-high line, and a LOW pulse is
/// what the receiver takes as a 0. The SAM C21 transmits a 0 bit as a HIGH
/// pulse and takes an accepted LOW pulse as a 0 (DS60001479M 31.6.3.3, the
/// note under figure 31-10). So this board's frames reach that peer as
/// they are, and the peer's reach this receiver only inverted - which only
/// this end can supply, PE1's INVEN (the SAM C21's PORT has no inversion).
/// The reading is the letter's first verdict pair: inverted the peer's
/// frames read clean, uninverted they do not.
constexpr bool samc21_irda_inverted = true;

void ts_irda() {
    print(serial, "s IRCOM across the wire at 115200 (the mode's IrDA ceiling)", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    const uint8_t kind = ask_peer_kind();
    const bool sam = kind == link::peer_samc21;
    const bool inv = sam && samc21_irda_inverted;

    struct IrCase { uint8_t txpl; uint8_t rxpl; const char* name; bool expect; bool inverted; };
    const IrCase cases[] = {
        {0x00, 0x00, "3/16 pulses both ways", true, inv},
        {0x00, 0x00, "3/16 pulses with the peer's sense not matched", false, !inv},
        {0x3C, 0x00, "a fixed 60-cycle pulse", true, inv},
    };
    for (const IrCase& ic : cases) {
        // The mismatched sense is a question for a samc21 peer alone: an
        // avrxt peer's pins pulse the way this board's do.
        if (ic.inverted != inv && !sam) continue;
        if (ic.txpl != 0u && sam) {
            bench.skip(ic.name, ": the samc21 peer's IrDA coder transmits 3/16 of a bit only "
                                "(DS60001479M 31.6.3.3); a fixed TXPLCTRL pulse is a capability "
                                "its silicon has not got");
            continue;
        }
        link::Cfg pc{};
        pc.mode = link::Mode::ircom;
        pc.rate = 115'200;
        pc.txpl = ic.txpl;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 24);
        if (!act(link::Op::echo, a, ic.name)) continue;
        const bool up = dut_ircom(ic.txpl, ic.rxpl, 115'200, ic.inverted);
        const uint16_t bad = up ? echo_mismatches(8, 6) : 6;
        link::Report r{};
        const bool have = peer_report(r, 10);
        print(serial, "  ", ic.name, ic.inverted ? " (" LINK_RXD " inverted)" : "", ": wrong=", bad,
              " peer count=", have ? r.count : 0, " ferr=", have ? r.ferr : 0, crlf);
        if (bad != 0 && bad != 6) {
            print(serial, "    first mismatch: sent ", hex(echo_first_sent), " got ",
                  hex(echo_first_got), " flags ", hex(echo_first_flags), crlf);
        }
        // Nothing read back blocks reception only where the peer echoed
        // all six: it hears this end's pulses either way
        // (samc21_irda_inverted above).
        verdict(ic.name, ic.expect ? " works" : " blocks reception",
                up && (ic.expect ? bad == 0 : have && r.count == 6 && bad == 6));
        (void)link_command_mode();
    }

    // The RXPL filter, swept rather than guessed: at 115200 on a 24 MHz
    // CLK_PER a bit is 208 peripheral clocks and the 3/16 pulse is 39 of
    // them, so where reception stops says what unit RXPL counts in.
    {
        const uint8_t rxpls[] = {0, 6, 20, 40, 60, 100, 127};
        uint16_t first_block = 0;
        bool refused = false;
        for (uint8_t rx : rxpls) {
            link::Cfg pc{};
            pc.mode = link::Mode::ircom;
            pc.rate = 115'200;
            link::Params a{};
            a.cfg = pc;
            a.count = 6;
            a.ms = bound_ms(115'200, 24);
            if (!act(link::Op::echo, a, "the RXPL sweep")) continue;
            const bool up = dut_ircom(0x00, rx, 115'200, inv);
            const uint16_t bad = up ? echo_mismatches(8, 6) : 6;
            // Six echoes not read are the filter's only where the peer
            // echoed six.
            link::Report r{};
            const bool echoed = peer_report(r, 10) && r.count == 6;
            refused = refused || leg_refused;
            print(serial, "  RXPL ", rx, " (", rx + 1, " samples needed): wrong=", bad,
                  echoed ? "" : " (the peer did not echo six)", crlf);
            if (up && echoed && bad == 6 && first_block == 0) first_block = rx;
            (void)link_command_mode();
        }
        leg_refused = refused;          // a refused step takes the sweep's verdict with it
        print(serial, at24 ? "  the 3/16 pulse (39 CLK_PER of a 208-clock bit) is rejected from "
                             "RXPL "
                           : "  the 3/16 pulse (33 CLK_PER of a 174-clock bit) is rejected from "
                             "RXPL ", first_block, crlf);
        verdict("the RXPL filter does reject the 3/16 pulse somewhere in 0..127",
                first_block != 0);
        leg_refused = false;
    }

    // TXPL = 0xFF turns the coder off. Is the line then plain async? Ask a
    // NORMAL asynchronous receiver on the other board.
    {
        link::Cfg pc{};
        pc.rate = 115'200;                               // the peer stays ASYNC
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 24);
        const bool sent = peer_act(link::Op::echo, a);
        const bool up = sent && dut_ircom(0xFF, 0x00);
        const uint16_t bad = up ? echo_mismatches(8, 6) : 6;
        link::Report r{};
        const bool have = peer_report(r, 10);
        print(serial, "  TXPL=0xFF against a plain async peer: DUT->peer count=",
              have ? r.count : 0, " ferr=", have ? r.ferr : 0, ", peer->DUT wrong=", bad,
              crlf);
        // TXPL is a TRANSMITTER knob: with the coder off the DUT's frames
        // are plain asynchronous and a normal receiver reads them. The
        // RECEIVER is a different matter and the next verdict measures it.
        verdict("with the coder off the IRCOM TRANSMITTER is plain asynchronous",
                up && have && r.count == 6 && r.ferr == 0);
        // The peer echoed what it read, so an echo not read back is this
        // receiver's only where the peer read all six.
        verdict("but its RECEIVER still expects pulses, so plain async is not readable",
                up && have && r.count == 6 && bad != 0);
        (void)link_command_mode();
    }

    // And the same interop the other way round: a coded transmitter into a
    // plain receiver must NOT be readable, or the coding means nothing.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 24);
        const bool sent = peer_act(link::Op::sink, a);
        const bool up = sent && dut_ircom(0x00, 0x00);
        uint16_t sum = 0;
        bool sent_all = up;
        wait_for_peer_window();
        line_talk();
        for (uint8_t i = 0; i < 6; ++i) {
            const uint16_t v = static_cast<uint16_t>(0x41 + i);
            sent_all = Ul::send(v, 400'000u) && sent_all;
            sum = static_cast<uint16_t>(sum + v);
        }
        line_listen();
        link::Report r{};
        const bool have = peer_report(r, 10);
        print(serial, "  3/16 pulses into a plain async receiver: peer count=",
              have ? r.count : 0, " sum=", hex(have ? r.sum : 0), " want=", hex(sum),
              " ferr=", have ? r.ferr : 0, crlf);
        // Not read is a fact of the coding only where this end sent all
        // six and the peer's sink ran through them.
        verdict("a pulse-coded transmitter is not readable as plain async",
                sent_all && have && (r.flags & link::report_ran) != 0 &&
                    !(r.count == 6 && r.sum == sum && r.ferr == 0));
        (void)link_command_mode();
    }

    // EVCTRL.IREI: the IRCOM receiver fed from an EVENT CHANNEL, "which will
    // disable the RxD input from the USART pin" (27.3.3.2.7). The peer's
    // 3/16 pulses still arrive on PE1, and PE1's own pin event (channel 5,
    // a PORTE channel - through PE1's INVEN where the peer's coder pulses the
    // other way: the input buffer inverts before the event) carries them to
    // the receiver: the echo reads clean. Then the CONTROL, the same echo
    // with the channel fed from PE3 instead - an input held high by its
    // pull-up, the IRCOM line's idle level - and IREI still on: the frames
    // are on PE1, the peer echoes all six, and the receiver hears none of
    // them - the pin is disconnected.
    {
        bool via_event = false, pin_cut = false, refused = false;
        for (uint8_t leg = 0; leg < 2; ++leg) {
            link::Cfg pc{};
            pc.mode = link::Mode::ircom;
            pc.rate = 115'200;
            link::Params a{};
            a.cfg = pc;
            a.count = 6;
            // The control's six round trips each wait out the echo they
            // never hear (Ul::wait's 400 000 spins: the peer, given 1.5 s,
            // was still echoing at the fifth and not at the sixth), so the
            // peer is given 3 s to be echoing at the sixth.
            a.ms = leg == 0 ? bound_ms(115'200, 24) : 3000;
            if (!act(link::Op::echo, a, leg == 0 ? "IREI" : "IREI's control")) continue;
            bool up = dut_ircom(0x00, 0x00, 115'200, inv);
            if (leg == 0) {
                Ch2::source(EvPin<RxPin>{});
            } else {
                XdirPin::input(PinPull::up);
                Ch2::source(EvPin<XdirPin>{});
            }
            Irda::receive_on(Ch2{});
            Ul::flush_rx();
            up = up && !shared_line();
            const uint16_t bad = up ? echo_mismatches(8, 6) : 6;
            link::Report r{};
            const bool have = peer_report(r, 10);
            refused = refused || leg_refused;
            print(serial, "  IREI, the receiver on channel 5 ", leg == 0 ? "(PE1's pin event)"
                                                                      : "(PE3, idle high)",
                  ": wrong=", bad, " peer count=", have ? r.count : 0, crlf);
            if (leg == 0) via_event = up && bad == 0 && have && r.count == 6;
            else pin_cut = up && bad == 6 && have && r.count == 6;
            Ch2::off();
            XdirPin::input(PinPull::none);
            (void)link_command_mode();
        }
        leg_refused = refused;          // a refused leg takes both verdicts with it
        verdict("the IRCOM receiver reads the peer's pulses through an EVENT CHANNEL (IREI, "
                "PE1's pin event)",
                via_event);
        verdict("and with IREI on the RxD pin is disconnected: the channel fed from an idle "
                "pin, the same echo on PE1 is not read",
                pin_cut);
    }
    quiesce();
    (void)link_command_mode();
}

// ---- t: a clock commit under real traffic ---------------------------------------

void tt_rebase_traffic() {
    print(serial, at24 ? "t 24 -> 12 -> 24 MHz mid-stream, the peer counting every byte"
                       : "t 20 -> 10 -> 20 MHz mid-stream, the peer counting every byte", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    link::Cfg pc{};
    pc.rate = 115'200;
    link::Params a{};
    a.cfg = pc;
    a.count = 96;
    a.ms = 2000;
    const bool sent = peer_act(link::Op::sink, a);
    verdict("the peer accepts a 96-frame SINK", sent);
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    UlTx::init(DynClock{}, 115'200u);

    uint16_t sum = 0;
    // Each byte into the ring within 20 ms on the tick, whatever the CPU
    // clock; one the ring never took is missing from the peer's count,
    // which the verdicts judge against the sum of all 96.
    auto stream = [&sum](uint8_t from, uint8_t to) {
        for (uint16_t v = from; v < to; ++v) {
            (void)brio::wait_ticks<P>([v] { return UlTx::write_byte(static_cast<uint8_t>(v)); },
                                      brio::ticks_from_ms<P>(20));
            sum = static_cast<uint16_t>(sum + v);
        }
    };
    stream(0, 32);
    verdict(at24 ? "switch to 12 MHz under traffic" : "switch to 10 MHz under traffic",
            switched(SysClock::hz / 2u));
    stream(32, 64);
    verdict(at24 ? "back to 24 MHz under traffic" : "back to 20 MHz under traffic",
            switched(SysClock::hz));
    stream(64, 96);
    // The ring's last bytes onto the wire (32 at 115200: 3 ms); a stall
    // shows in the peer's count, judged below.
    (void)brio::wait_ticks<P>([] { return UlTx::tx_idle(); }, brio::ticks_from_ms<P>(50));
    delay_us(clock, 20'000);
    Ul::enable_rxc_interrupt(false);

    link::Report r{};
    const bool have = peer_report(r, 40);
    print(serial, "  peer saw count=", have ? r.count : 0, " sum=", hex(have ? r.sum : 0),
          " want=", hex(sum), " ferr=", have ? r.ferr : 0, " perr=", have ? r.perr : 0,
          " ovf=", have ? r.ovf : 0, crlf);
    // The FOREIGN receiver's ruler (usart_link.hpp's Report::span): the
    // stream as the peer timed it, first character to last, beside the
    // 95 back-to-back frame times the wire would take. No verdict: the
    // stream is paced by this end's writes across two clock switches.
    print(serial, "  the peer's span over the stream: ", have ? r.span : 0,
          " ticks of 24 MHz (95 gapless 8N1 frames at 115200 are ",
          (95UL * 10UL * SysClock::hz) / 115'200UL, ")", crlf);
    verdict("every byte survived the two clock switches",
            have && r.count == 96 && r.sum == sum);
    verdict("and not one of them was corrupted",
            have && r.ferr == 0 && r.perr == 0 && r.ovf == 0);
    quiesce();
    (void)link_command_mode();
}

// ---- u: does a loop-back receiver hear the PAD? ---------------------------------
// The open question of the single-board half: LBME connects the receiver
// to the TXD PAD, not to the shifter (a pinless route receives nothing).
// If it really is the pad, then a driver on the other board pulling that
// pad should be heard - which is what makes one-wire collision detection
// electrically real. The DUT joins with ODME so its own pad is held by
// the pull-up only: no contention, no short.

void tu_lbme_pad() {
    print(serial, "u LBME: can a loop-back receiver hear an EXTERNAL driver on TXD?", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    link::Params a{};
    a.cfg.rate = 9600;
    a.count = 4;
    a.ms = 400;
    a.value = 0x5A;
    a.cell = -1;
    const bool sent = peer_act(link::Op::drive_rxd, a);
    verdict("the peer accepts DRIVE_RXD (bit-bang on its own RXD pad)", sent);
    // Open drain: PE0 stays an input held high by its pull-up (errata
    // 2.16.1), so the peer's push-pull driver meets only the pull-up.
    const bool up = Ul::init({.route = link_route,
                              .baud = usart_baud_reg(SysClock::hz, 9600u),
                              .loop_back = true, .open_drain = true});
    verdict("DUT in loop-back with the open-drain pin discipline", up);
    verdict("errata 2.16.1: TXD is left an INPUT, not driven high", !TxPin::is_output());
    quiet(500);
    const Drain d = drain();
    // The peer's report: a refusal skips the verdict below, and nothing
    // heard is an answer only where the peer drove its frames.
    const PeerSaid said = peer_said(0);
    print(serial, "  external driver on the TXD pad: frames=", d.frames, " last=",
          hex(d.last), " ferr=", d.ferr, said.ran ? "" : " (the peer did not report it drove)",
          crlf);
    const bool heard = d.frames >= 3 && d.last == 0x5A && d.ferr == 0;
    print(serial, heard ? "  FINDING: the loop-back receiver DOES hear the pad - one-wire "
                          "collision detection is electrically real"
                        : "  FINDING: the loop-back receiver does NOT hear an external "
                          "driver on the pad",
          crlf);
    verdict("the probe produced a definite answer: the peer drove its frames, heard whole or "
            "not at all",
            said.ran && (d.frames == 0 || heard));
    (void)link_command_mode();
    leg_refused = false;                // what follows is this board's alone

    // The complementary half: the DUT's own transmission always comes
    // back through the same path (this one is purely internal - on the
    // crossed wiring the peer cannot hear PE0 at all).
    verdict("DUT one-wire init", Ul::init({.route = link_route,
                                           .baud = usart_baud_reg(SysClock::hz, 9600u),
                                           .loop_back = true, .open_drain = true}));
    bool echoed = true;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t v = static_cast<uint8_t>(0xC0 + i);
        (void)Ul::send(v, 400'000u);
        const auto back = Ul::wait(400'000u);
        echoed = echoed && back && back->clean() && back->data == v;
    }
    verdict("an open-drain transmitter reads its own frames back", echoed);
    quiesce();
    (void)link_command_mode();
}

// ---- w: the one-wire bus (a shared wire on this board's TXD pad) ---------------
//
// The wire is THIS board's TXD pad, PE0, with both transmitters on it:
// against an avrxt peer that is a single PE0-PE0 jumper (the shared
// topology); against a samc21 peer it is the crossed pair itself - that
// peer's RXD pin meets PE0, and on onewire and collide it puts its single
// wire there by itself (TxD and RxD on one pad, and its other data pad
// released). The version's high byte says which (usart_link.hpp).

void tw_onewire() {
    print(serial, "w one-wire on a SHARED line: this board's TXD pad (PE0) and one pad of "
                  "the peer's", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    if (!shared_line()) {
        const uint8_t kind = ask_peer_kind();
        if (kind != link::peer_samc21) {
            print(serial, "  the peer is kind ", hex(kind), crlf);
            bench.skip("this desk carries the crossed full-duplex pair and the peer cannot put "
                       "its transmitter on this board's TXD wire - an avrxt peer needs the "
                       "PE0-PE0 jumper");
            return;
        }
        print(serial, "  (the crossed pair and a samc21 peer: it joins PE0's wire through its "
                      "RXD pin, the test runs)", crlf);
    } else {
        print(serial, "  (this desk carries the shared wire: the test runs)", crlf);
    }
    link::Params a{};
    a.cfg.rate = 19'200;
    a.count = 4;
    a.ms = 600;
    verdict("the peer joins the one-wire line", peer_act(link::Op::onewire, a));
    verdict("DUT one-wire init", Line::init(clock, 19'200u));
    bool echoed = true, answered = true;
    uint16_t first_back = 0xFFFF, first_flags = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t v = static_cast<uint8_t>(0xA5 + i);
        Line::talk();
        (void)Line::send(v, 400'000u);
        echoed = echoed && Line::echo_matches(v, 400'000u);
        (void)Line::listen(400'000u);
        const auto back = Ul::wait(400'000u);
        const bool ok = back && back->clean() &&
                        static_cast<uint8_t>(back->data) == static_cast<uint8_t>(v ^ 0xFFu);
        if (!ok && answered) {
            first_back = back ? back->data : 0xFFFF;
            first_flags = back ? static_cast<uint16_t>((back->frame_error ? 1u : 0u) |
                                                       (back->parity_error ? 2u : 0u) |
                                                       (back->overflow ? 4u : 0u))
                               : 0x8000u;
        }
        answered = answered && ok;
    }
    if (!answered) {
        print(serial, "    first wrong answer: ", hex(first_back), " flags ", hex(first_flags),
              " (0xffff/0x8000: none came)", crlf);
    }
    verdict("every frame comes back through the DUT's own echo path", echoed);
    (void)peer_said(0);                 // a refusal makes the verdict below a skip
    verdict("the peer answers half duplex on the same wire", answered);

    // The collision: the peer transmits into the DUT's frame, and the
    // open-drain AND of the two makes the echo differ from what was sent.
    (void)link_command_mode();
    link::Params c{};
    c.cfg.rate = 19'200;
    c.ms = 600;
    c.value = 0x00;
    // The peer only knows a frame started once it has received all of
    // it, so it cannot collide with the frame that triggered it: it
    // collides with the NEXT one. 150 us into a 520 us frame at 19200.
    c.aux16 = 150;
    const bool armed = peer_act(link::Op::collide, c);
    (void)Line::init(clock, 19'200u);
    wait_for_peer_window();                              // or the trigger arrives too early
    Line::talk();
    (void)Line::send(0xA5, 400'000u);                    // the trigger
    const bool trigger_clean = Line::echo_matches(0xA5, 400'000u);
    (void)Line::send(0xFF, 400'000u);                    // collided with
    const bool mismatch = !Line::echo_matches(0xFF, 400'000u);
    (void)Line::listen(400'000u);
    (void)peer_said(0);                 // a refusal makes the verdicts below skips
    verdict("the trigger frame itself is echoed clean", armed && trigger_clean);
    verdict("a simultaneous transmitter shows up as an echo mismatch", armed && mismatch);
    quiesce();
    (void)link_command_mode();
}

// ---- B: the peer's repeated blast through the Uart task ---------------------------
// usart_link.hpp's REPEATED blast: `count` gapless frames, repeated aux16
// times with the counting pattern RUNNING ON across the repeats, so a lost
// frame anywhere is a jump in the sequence. The receiver is the Uart task
// (UlTx, its 32-entry ring, the RXC vector bound plain), the consumer a
// loop over read_span()/consume() comparing every byte with the next of
// the stream.
//
// THE TASK CARRIES ITS OWN COMMAND. Uart::init() ends in a 10 ms hold of
// TXD idle with the receiver already live, and the peer starts its action
// settle_ms + 2 ms after its ack - so a task initialized after the command
// opens on a ring that overflowed during its own init (measured: the
// first look skips, the stream already a hundred frames on). So the task
// is brought up FIRST, at the command rate, the frame written through it
// and the ack read from its ring; then set_baud() moves it to the blast's
// rate - no wait but the transmitter's idle - before the peer starts.
// The crossed pair only (the shared line turns the transmitter around).
//
// 1. A SECOND OF IT, at 115200, 500000, 1000000 and 1500000 baud (the
//    last the 16-sample ceiling at 24 MHz, BAUD 64): blocks of a hundredth
//    of a second, a hundred of them, and every byte must arrive in
//    sequence with no skip, no ring or hardware overrun and no frame
//    error - the peer's count (modulo 2^16) the same.
// 2. THE SKIP, at 115200: the consumer stalls once, 10 ms after 2000
//    bytes, while the stream runs on. The ring fills (32), the rest of
//    the stall's frames are refused, and the consumer's next look discards
//    what the ring held: EXACTLY ONE skip (rx_skips) and ONE jump in the
//    sequence, every byte after it in sequence again. THE JUMP, derived:
//    what was not handed out is everything that arrived from the last
//    consume to the look - the stall's 10 ms of frames, timed on the
//    ruler (wall time, whatever the receive entries take of it), 10 ms /
//    86.8 us = 115.2 frames at 115200 8N1 (the peer's rate from its
//    crystal and this board's ruler on its own: parts per million, nothing
//    at this scale) - plus or minus one frame for where the stall falls in
//    a frame, and the ruler's poll and the look's few microseconds, a
//    fraction of one: a jump in [114, 117].

/// One command written through the TASK and its ack read from the task's
/// ring: the command channel's frame, at the rate the task runs.
bool task_command(link::Op op, const link::Params& a) {
    uint8_t p[link::max_payload] = {};
    link::put_params(p, a);
    uint8_t frame[link::max_payload + 4];
    uint8_t n = 0;
    link::write_frame([&](uint8_t b) { frame[n++] = b; }, op, p, link::params_size);
    for (std::span<const uint8_t> old = UlTx::read_span(); !old.empty();
         old = UlTx::read_span()) {
        UlTx::consume(old.size());
    }
    uint8_t queued = 0;
    // The frame into the ring (it fits the 32 bytes whole), bounded on the
    // tick: a ring that never took it is a command not sent.
    if (!brio::wait_ticks<P>(
            [&] {
                queued = static_cast<uint8_t>(
                    queued + UlTx::write_bulk({frame + queued, static_cast<size_t>(n - queued)}));
                return queued >= n;
            },
            brio::ticks_from_ms<P>(20))) {
        return false;
    }
    link::Decoder d;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 80u) {
        const std::span<const uint8_t> run = UlTx::read_span();
        for (const uint8_t b : run) {
            if (d.feed(b) == link::Decoder::Result::frame) {
                UlTx::consume(run.size());
                const link::Frame& f = d.frame();
                return f.op == link::Op::ack && f.len == 2 && f.data[0] == link::byte_of(op);
            }
        }
        UlTx::consume(run.size());
    }
    return false;
}

/// The task up at the command rate, the blast commanded through it, the
/// task moved to the blast's rate. False: no blast to receive.
bool blast_on_task(uint32_t rate, uint16_t block, uint16_t repeats, uint8_t value) {
    if (shared_line() || !UlTx::can_baud(SysClock::hz, rate)) return false;
    UlTx::init(clock, link::command_baud);
    link::Cfg pc{};
    pc.rate = rate;
    link::Params a{};
    a.cfg = pc;
    a.count = block;
    a.aux16 = repeats;
    a.aux8 = 0;
    a.ms = 3000;
    a.value = value;
    a.pattern = link::pattern_counting;
    for (uint8_t k = 0; k < 3; ++k) {
        if (task_command(link::Op::blast, a)) {
            // What the link queued goes out at the command rate first:
            // set_baud() answers busy, and writes nothing, until it has.
            (void)brio::wait_ticks<P>([] { return UlTx::tx_idle(); }, brio::ticks_from_ms<P>(50));
            return UlTx::set_baud(SysClock::hz, rate) == brio::BaudChange::done;
        }
        delay_us(clock, 70'000);
    }
    return false;
}

/// C: a baud change never waits. The task on USART4 in internal loop-back
/// at 9600, a 24-byte run queued (the 32-entry rings hold it whole), then
/// util/test_rate.hpp's letter: busy and nothing written under the run,
/// the tail timed from the dry ring, the run back whole at 9600, done, a
/// run at 115200. The ruler is the cascaded pair at the board clock.
void tC_baud_change() {
    print(serial, "C set_baud() under a queued run, then on an idle wire (9600 -> 115200, " LINK_USART
                  " in loop-back)", crlf);
    quiesce();
    UlTx::init(clock, 9600u);
    Ul::loop_back(true);
    ruler_up();
    brio::baud_change_letter<Cycles, UlTx, 24>(bench, SysClock::hz, 9600u, 115'200u);
    UlTx::release();
    quiesce();
}

/// D: a dynamic clock's switch refused while the console - one of its
/// users - has a line on its way out, made once it has not, and back
/// (util/test_rate.hpp's letter), the board clock to half of it.
void tD_busy_switch() {
    print(serial, at24 ? "D DynamicClock::set() under the console's line, then on an idle console (24 -> 12 MHz)"
                       : "D DynamicClock::set() under the console's line, then on an idle console (20 -> 10 MHz)",
          crlf);
    quiesce();
    UlTx::release();   // a listed user not running answers ready
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    ruler_up();
    brio::busy_switch_letter<Cycles, DynClockRounds, Serial>(bench, 0u, 1u);   // the prescaler at 1, then 2
    quiesce();
}

/// E: the forced commit after a clock failure. The clock failure detector
/// watches the main clock and its test bit forces the failure (12.3.7.1:
/// CLKSEL to OSCHF at its reset frequency; the prescaler stays 1); the
/// letter runs DynClock::failure_isr() itself, polled with the
/// detector's interrupt off (a vector bound in every image this suite
/// splits into would move them all), and the body records the state and
/// the rate; follow_failure() then tells every user - on the DB the
/// console (460800, no BAUD at 4 MHz) answering it cannot, on the EA (the
/// fuse's 16 or 20 MHz) following - and every switch is refused
/// until init() brings the crystal back. Judged: the body ran and
/// the clock said `failed` at the fallback's rate before the forced commit,
/// the main clock on OSCHF after it, the users' divisors were rewritten for that rate (the link's BAUD is the
/// arithmetic's for 4 MHz), CLK_PER really is the fallback's rate on
/// the kernel tick (the cascaded ruler counts CLK_PER over 12 tick
/// periods; the bound's arithmetic is beside it: 37107 to 54942 cycles at
/// the DB's 4 MHz, the same arithmetic at the EA's fuse rate), the state
/// back to `boot` after; then the crystal
/// again and the users told it. The console at 460800 cannot run at 4 MHz
/// (BAUD would be under 64), so nothing is printed between the fall and
/// the recovery: the readings are kept and printed after.
#if defined(CLKCTRL_CFDEN_bm)
void tE_polled_cannot();
void tE_forced_commit() {
    print(serial, "E the forced commit after a clock failure (CFDTST over the crystal)", crlf);
    if constexpr (SysClock::source != ClockSource::crystal && SysClock::source != ClockSource::external) {
        bench.skip("the board clock is internal: there is no external source to fail");
        return;
    } else {
        // The fallback is the part's: OSCHF's reset 4 MHz on the DB, the
        // fuse's rate on the EA, over the prescaler DynClock::init() left
        // (1). Whether the console's 460800 baud has a BAUD there decides
        // what the forced commit must answer.
        constexpr uint32_t fallback_hz = SysClock::cfd_source_hz;
        constexpr bool console_follows = Serial::can_baud(fallback_hz, 460'800u);
        quiesce();
        UlTx::init(clock, 9600u);
        Ul::loop_back(true);
        verdict("DynamicClock init (boot = the crystal)", DynClock::init());
        (void)console_drain();
        ruler_up();
        ClockFailure::clear();
        // The state the fall interrupts: `running` once a round has run
        // (letter D's leaves it so), `boot` otherwise. The forced commit
        // gives it back.
        const ClockState before = DynClock::state();
        ClockFailure::interrupt(false);   // the body run from here, polled: no vector bound
        ClockFailure::watch(CfdSource::main);
        ClockFailure::test(true);   // the failure, forced
        uint16_t bodies = 0;
        const bool fell = brio::wait_ticks<P>([&bodies] {
            if (DynClock::failure_isr()) {
                bodies = static_cast<uint16_t>(bodies + 1u);
            }
            return DynClock::state() == ClockState::failed;
        }, brio::ticks_from_ms<P>(20));
        const uint32_t hz_failed = DynClock::hz();
        // The 20 ms budget above: the detector answers its test bit within
        // ten OSC32K cycles, 305 us (avrxt/clock.hpp's opening comment),
        // some sixty times less.
        const RateChange followed = DynClock::follow_failure();
        const ClockState after = DynClock::state();
        const bool fallen = DynClock::fallen();
        const MainSource fell_to = MainClock::source();
        const RateChange refused = DynClockRounds::set(SysClock::hz / 2u);   // the crystal's set is not the silicon's
        const uint16_t link_baud = Ul::baud_reg();
        // CLK_PER on the kernel tick: the cascaded ruler counts CLK_PER.
        // wait_ticks(n) ends on the (n + 1)th tick edge after its start, so
        // the first wait ends just past an edge and the second, started
        // there, spans `window` tick periods to within one loop turn at
        // each end.
        constexpr uint32_t window = brio::ticks_from_ms<P>(10) + 1u;   // 12 at 1024 ticks a second
        (void)brio::wait_ticks<P>([] { return false; }, 1u);           // to a tick's edge
        const uint32_t c0 = Ruler::read();
        (void)brio::wait_ticks<P>([] { return false; }, window - 1u);
        const uint32_t cycles = Ruler::read() - c0;
        // Recovery: the detector off, the crystal again, the users told.
        ClockFailure::test(false);
        ClockFailure::interrupt(false);
        ClockFailure::stop();
        ClockFailure::clear();
        const bool booted = DynClock::init();
        const RateChange told = DynClockRounds::set(SysClock::hz);
        print(serial, "  the body ran ", bodies, " times; the clock said ",
              fell ? "failed" : "NOT failed", " at ", hz_failed, " Hz; the link's BAUD ", link_baud,
              " (", usart_baud_reg(fallback_hz, 9600u, 16), " for the fallback); ", cycles,
              " CLK_PER cycles over ", window, " ticks", crlf);
        verdict("the failure's body answered the detector's flag (DynClock::failure_isr(), polled)", bodies >= 1u);
        verdict("the clock said failed, at the fallback's rate: OSCHF's reset rate over the prescaler in force",
                fell && hz_failed == fallback_hz);
        verdict("the forced commit answered done where the console's 460800 baud has a BAUD at the "
                "fallback, failed where it has none (the DB's 4 MHz: its fail_over() false, the port "
                "left as it was) - and the state is the one the fall interrupted again",
                followed == (console_follows ? RateChange::done : RateChange::failed) &&
                    after == before && after != ClockState::failed);
        verdict("the main clock is OSCHF after the fall (CLKSEL read back)", fell_to == MainSource::oschf);
        verdict("fallen until init(): a switch to a rate of the crystal's set is refused",
                fallen && refused == RateChange::refused);
        verdict("the users were told the fallback's rate: the link's BAUD is the arithmetic's for it",
                link_baud == usart_baud_reg(fallback_hz, 9600u, 16));
        // The bound: `window` tick periods of CLK_PER, each tick 32 cycles
        // of CLK_RTC. CLK_PER is OSCHF within 5 % (avrxt/clock.hpp's opening
        // comment, the DB at >= 4 MHz; the EA's 35.10.1 says under 3 %);
        // CLK_RTC is OSC32K within 10 % (both data sheets' 35.10.1), or a
        // crystal inside that. Low end: one period less than the window
        // (a full period's slack for the two loop turns), the slowest
        // OSCHF over the fastest OSC32K - 3906 * 11 * 95 / 110 = 37107 at
        // 4 MHz. High end: the fastest OSCHF over the slowest OSC32K across
        // the window, rounded up, plus a sixteenth of a period (244 cycles
        // at 4 MHz, several turns of a loop of one P::now() and a compare)
        // - 3907 * 12 * 105 / 90 + 244 = 54942. A prescaler a step off
        // (half or double) is outside, and on the DB the crystal still
        // running (six times); on the EA the crystal and the fuse's rate
        // are both 20 MHz, so the source is judged by its own verdict
        // above, the main clock's selection read back.
        constexpr uint32_t per_tick_lo = fallback_hz / P::ticks_per_second;
        constexpr uint32_t per_tick_hi = (fallback_hz + P::ticks_per_second - 1u) / P::ticks_per_second;
        bench.within("CLK_PER after the fall, over the window of kernel ticks", cycles,
                     per_tick_lo * (window - 1u) * 95u / 110u,
                     (per_tick_hi * window * 105u + 89u) / 90u + per_tick_hi / 16u, "cycles");
        verdict("back on the crystal and every user told it", booted && told == RateChange::done &&
                                                                 MainClock::source() == MainSource::extclk);
        UlTx::release();
        tE_polled_cannot();
        quiesce();
    }
}

/// E's second leg: the same forced fall with the one-wire task - a listed
/// user, polled - at 1 Mbaud in the Uart's place. BAUD = 4 x CLK_PER /
/// 1 Mbaud is 96 at 24 MHz and 16 at the DB's 4 MHz fallback, under the
/// register's floor of 64, so the task cannot follow the fall: its
/// fail_over() answers false and its commit() writes nothing at that rate
/// (avrxt/usart.hpp's UsartTaskBase). Judged: the forced commit leaves the
/// link's BAUD at 96 and the task's rate at 1 Mbaud (its answer, failed,
/// is the console's too, and is printed, not judged), and the task's own
/// fail_over() and commit() at the fallback's rate, called again after it,
/// answer false and leave BAUD alone; then the crystal
/// again, the task's 96 rewritten by the round that tells the users (the
/// same register, so judged as the read back), and the task released. On
/// the EA the fallback is the fuse's rate, where 1 Mbaud has a BAUD: the
/// leg skips there, by the arithmetic.
void tE_polled_cannot() {
    constexpr uint32_t fallback_hz = SysClock::cfd_source_hz;
    constexpr uint32_t baud = 1'000'000u;
    constexpr uint16_t reg_full = usart_baud_reg(SysClock::hz, baud);   // 96 at 24 MHz
    if constexpr (usart_baud_reg(fallback_hz, baud) != 0u) {
        bench.skip("the fallback's rate makes 1 Mbaud: the one-wire task follows the fall there");
        return;
    } else {
        verdict("DynamicClock init (boot = the crystal)", DynClock::init());
        verdict("the one-wire task at 1 Mbaud", UlPolled::init(DynClock{}, baud));
        (void)console_drain();
        ClockFailure::clear();
        ClockFailure::interrupt(false);
        ClockFailure::watch(CfdSource::main);
        ClockFailure::test(true);
        const bool fell = brio::wait_ticks<P>([] {
            (void)DynClock::failure_isr();
            return DynClock::state() == ClockState::failed;
        }, brio::ticks_from_ms<P>(20));   // the detector answers within 305 us (above)
        const RateChange followed = DynClock::follow_failure();
        const uint16_t reg_fallen = Ul::baud_reg();
        const bool own_fail_over = UlPolled::fail_over(fallback_hz);
        UlPolled::commit(fallback_hz);
        const uint16_t reg_after_own = Ul::baud_reg();
        const uint32_t kept_baud = UlPolled::requested_baud();
        ClockFailure::test(false);
        ClockFailure::interrupt(false);
        ClockFailure::stop();
        ClockFailure::clear();
        const bool booted = DynClock::init();
        const RateChange told = DynClockRounds::set(SysClock::hz);
        const uint16_t reg_back = Ul::baud_reg();
        UlPolled::release();
        print(serial, "  the one-wire task at 1 Mbaud through the fall: BAUD ", reg_fallen,
              " after the forced commit, ", reg_after_own, " after its own fail_over() and commit(), ",
              reg_back, " back on the crystal; the forced commit answered ", static_cast<uint8_t>(followed),
              " (3 = failed)", crlf);
        verdict("the stage: the clock said failed", fell);
        // The forced commit's own answer is not the task's: the console's
        // 460800 has no BAUD at 4 MHz either, so it answers failed whatever
        // the task says (the first leg). The task is judged by what it left
        // and by its own fail_over() below.
        print(serial, "  (the forced commit answered ", static_cast<uint8_t>(followed),
              ", the console's answer among the users')", crlf);
        verdict("THE FORCED COMMIT LEFT THE TASK AS IT WAS: the link's BAUD still 4 x 24 MHz / 1 Mbaud = "
                "96 (16 at 4 MHz is under 64), the task's rate kept",
                reg_fallen == reg_full && kept_baud == baud);
        verdict("the task's own fail_over() at the fallback answers false, and its commit() writes nothing",
                !own_fail_over && reg_after_own == reg_full);
        verdict("back on the crystal and every user told it, BAUD 96 again",
                booted && told == RateChange::done && reg_back == reg_full &&
                    MainClock::source() == MainSource::extclk);
    }
}
#endif

/// N's XCK legs: a synchronous host task (MspiHost, SyncHost) started at
/// XCK = CLK_PER / 2, its ceiling (27.3.3.1, S = 2) and an exact rate there
/// - BAUD[15:6] = 1, 12 MHz at 24 MHz (10 at 20); a round to half the rate
/// puts the ceiling at 6 MHz (5), under it, so the task answers cannot and
/// the round is refused, BAUD read back unchanged and the main prescaler
/// still /1. Then the task released, answering ready for that rate. No
/// frame moves: the refusal is prepare()'s arithmetic and the round's
/// answer, judged on the registers.
template <typename H>
void tN_xck_ceiling(const char* name) {
    constexpr uint32_t xck = SysClock::hz / 2u;
    constexpr uint32_t half = SysClock::hz / 2u;
    static_assert(Ul::max_host_xck_hz(SysClock::hz) == xck && Ul::max_host_xck_hz(half) < xck,
                  "letter N's XCK legs need a rate only the board rate makes");
    print(serial, "  ", name, " at XCK = CLK_PER / 2, then a round to half the rate", crlf);
    verdict(name, " starts at CLK_PER / 2 (its ceiling)", H::init(DynClock{}, xck));
    const uint16_t reg = Ul::baud_reg();
    const ClockReady asked = H::prepare(half);
    (void)console_drain();
    const brio::RateChange r = DynClockRounds::set(half);
    const uint16_t reg_after = Ul::baud_reg();
    print(serial, "  BAUD ", reg, " before the round, ", reg_after, " after; the round answered ",
          static_cast<uint8_t>(r), " (2 = refused)", crlf);
    verdict(name, " answers cannot for half the rate (its ceiling there is CLK_PER / 4)",
            asked == ClockReady::cannot);
    verdict(name, ": the round to half the rate is refused, BAUD unchanged",
            r == brio::RateChange::refused && reg_after == reg);
    // on_rate() judges the rate and, red, puts the board back at it itself.
    (void)on_rate(SysClock::hz);
    H::release();
    verdict(name, " released answers ready for half the rate", H::prepare(half) == ClockReady::ready);
}

/// N: a round a USART task's baud refuses. The one-wire task - a user of
/// the dynamic clock, listed - on the link at 1 Mbaud: BAUD = 4 x CLK_PER /
/// 1 Mbaud is 96 at 24 MHz (80 at 20) and 48 (40) at half the rate, under
/// the register's floor of 64, so the task answers cannot for half the
/// rate and the round is refused. Judged on the generator, not the pad (the
/// task's transmitter is open-drain, its high edges the pull-up's): a run
/// through the resource timed on the cascaded ruler against its wire time
/// at 1 Mbaud at the board rate, letter f's reading and its +-1 % - before
/// the round and after it - and BAUD read back unchanged; and the rate
/// itself on the silicon, the main prescaler read back (on_rate()), since
/// a run counted in CLK_PER cycles reads the same at either rate. Then the
/// task released: it answers ready for the rate it could not make, and the
/// round is done, and back - each landing read back too, the letter ending
/// with the board back at its rate when one is not where it should be.
/// Then the two synchronous hosts' XCK legs (tN_xck_ceiling()).
void tN_refused_baud() {
    constexpr uint32_t baud = 1'000'000u;
    constexpr uint32_t half = SysClock::hz / 2u;
    constexpr uint16_t reg_full = usart_baud_reg(SysClock::hz, baud);   // 4 x 24e6 / 1e6 = 96 (80 at 20 MHz)
    static_assert(reg_full != 0 && usart_baud_reg(half, baud) == 0,
                  "letter N needs a baud only the board rate makes");
    print(serial, "N a round the one-wire task's 1 Mbaud refuses (" LINK_USART ", the board rate to half)",
          crlf);
    quiesce();
    UlTx::release();   // a listed user not running answers ready
    // An early exit hands back what the letter started: the task released,
    // so no later round of this boot is refused by its 1 Mbaud.
    auto bail = [] {
        UlPolled::release();
        quiesce();
    };
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    verdict("the one-wire task at 1 Mbaud", UlPolled::init(DynClock{}, baud));
    const uint16_t reg = Ul::baud_reg();
    const uint16_t frames = run_frames(baud);
    const uint32_t pm_before = wire_permille<Ul>(baud, 10u, frames);
    const ClockReady asked = UlPolled::prepare(half);
    (void)console_drain();
    const brio::RateChange r = DynClockRounds::set(half);
    const uint32_t pm_after = wire_permille<Ul>(baud, 10u, frames);
    print(serial, "  BAUD ", reg, " before the round, ", Ul::baud_reg(), " after; the round answered ",
          static_cast<uint8_t>(r), " (2 = refused)", crlf);
    verdict("the task answers cannot for half the rate (BAUD 4 x CLK_PER / 1 Mbaud would be 48, "
            "40 at 20 MHz: under 64)", asked == ClockReady::cannot);
    wire_verdict("before the round", baud, frames, pm_before);
    verdict("the round to half the rate is refused", r == brio::RateChange::refused);
    if (!on_rate(SysClock::hz)) { bail(); return; }
    verdict("BAUD reads back 4 x CLK_PER / 1 Mbaud = 96 (80 at 20 MHz), and the task keeps its 1 Mbaud",
            reg == reg_full && Ul::baud_reg() == reg && UlPolled::requested_baud() == baud);
    wire_verdict("after the refused round", baud, frames, pm_after);
    UlPolled::release();
    verdict("released, the task answers ready for half the rate", UlPolled::prepare(half) == ClockReady::ready);
    verdict("the round to half the rate is done", switched(half));
    if (!on_rate(half)) { bail(); return; }
    verdict("and back to the board rate", switched(SysClock::hz));
    if (!on_rate(SysClock::hz)) { quiesce(); return; }
    tN_xck_ceiling<Mspi>("MspiHost");
    tN_xck_ceiling<SyncH>("SyncHost");
    quiesce();
}

void tB_blast() {
    print(serial, "B the peer's repeated blast through the Uart task: a second of it per "
                  "rate, then one stalled consumer", crlf);
    quiesce();
    if (!ensure_link()) { verdict("no peer answered on ", peer_wire, false); return; }
    static constexpr uint32_t rates[] = {115'200u, 500'000u, 1'000'000u, SysClock::hz / 16u};
    for (const uint32_t rate : rates) {
        const uint16_t block = static_cast<uint16_t>(rate / 1000u);   // 10 ms of frames
        const uint16_t repeats = 100;
        const uint32_t total = static_cast<uint32_t>(block) * repeats;
        const bool up = blast_on_task(rate, block, repeats, 0x30);
        UlTx::clear_errors();
        const uint32_t skips0 = UlTx::rx_skips();
        uint32_t got = 0;
        uint8_t expect = 0x30;
        bool broken = false;
        uint8_t wrong = 0;
        const uint32_t t0 = Ticker::millis();
        while (up && got < total && !broken && Ticker::millis() - t0 < 2500u) {
            const std::span<const uint8_t> run = UlTx::read_span();
            uint32_t n = 0;
            for (const uint8_t b : run) {
                if (b != expect) {
                    wrong = b;
                    broken = true;
                    break;
                }
                ++expect;
                ++n;
            }
            got += n;
            UlTx::consume(n);
        }
        const uint32_t skips = (UlTx::rx_skips() - skips0) & 0xFFu;
        const uint8_t fe = UlTx::frame_errors(), ring = UlTx::rx_overruns(),
                      hw = UlTx::hw_overruns();
        UlTx::release();
        link::Report r{};
        // A stream that broke early is still running at the peer: its
        // report waits the rest of the second out.
        const bool have = peer_report(r, got == total ? 20 : 1500);
        print(serial, "  ", rate, ": ", got, " of ", total, " bytes in sequence");
        if (broken) print(serial, " - BROKEN, ", hex(wrong), " where ", hex(expect), " was due");
        print(serial, ", skips ", skips, ", ring ", ring, ", hw ", hw, ", ferr ", fe,
              "; the peer sent ", have ? r.count : 0, " (mod 65536)", crlf);
        verdict(num(rate), " baud: a second of the peer's repeated blast through the Uart task, "
                "every byte in sequence",
                up && have && got == total && !broken && skips == 0u && fe == 0u && ring == 0u &&
                    hw == 0u && r.count == static_cast<uint16_t>(total));
    }

    // 2. The stalled consumer.
    {
        const uint16_t block = 1152;
        const uint16_t repeats = 10;
        const uint32_t total = static_cast<uint32_t>(block) * repeats;
        const bool up = blast_on_task(115'200u, block, repeats, 0x00);
        UlTx::clear_errors();
        const uint32_t skips0 = UlTx::rx_skips();
        uint32_t got = 0;
        uint8_t expect = 0x00;
        uint8_t jumps = 0;
        uint8_t jump = 0;
        bool stalled = false;
        const uint32_t t0 = Ticker::millis();
        while (up && Ticker::millis() - t0 < 1500u) {
            if (!stalled && got >= 2000u) {
                // 10 ms of WALL time on the ruler: a cycle-counted delay
                // would stretch by every receive entry it is interrupted
                // by (measured: a jump of 120 for a delay_us of 10 ms).
                stalled = true;
                ruler_up();
                brio::spin_us<Cycles>(10'000u);
                ruler_down();
            }
            const std::span<const uint8_t> run = UlTx::read_span();
            for (const uint8_t b : run) {
                if (b != expect) {
                    ++jumps;
                    jump = static_cast<uint8_t>(b - expect);
                }
                expect = static_cast<uint8_t>(b + 1u);
            }
            got += run.size();
            UlTx::consume(run.size());
        }
        const uint32_t skips = (UlTx::rx_skips() - skips0) & 0xFFu;
        const uint8_t ring = UlTx::rx_overruns(), hw = UlTx::hw_overruns();
        UlTx::release();
        link::Report r{};
        const bool have = peer_report(r, 20);
        print(serial, "  115200, the consumer stalled 10 ms after 2000 bytes: ", got, " of ", total,
              " delivered, ", jumps, " jump(s) of ", jump, ", skips ", skips, ", ring ", ring,
              ", hw ", hw, "; the peer sent ", have ? r.count : 0, crlf);
        verdict("a stalled consumer costs ONE skip and ONE jump in the sequence, every byte "
                "after it in sequence",
                up && have && r.count == static_cast<uint16_t>(total) && skips == 1u &&
                    jumps == 1u);
        verdict("and the jump is the stall's frames: 10 ms of 115200 8N1, in [114, 117]",
                jumps == 1u && jump >= 114u && jump <= 117u && got + jump == total);
    }
    quiesce();
    (void)link_command_mode();
}

// ---- the menu ------------------------------------------------------------------

void help() {
    print(serial, "test_avr_serial: one board (z), two boards (y; needs usart_peer on the "
                  "peer board), and v, w, x by name: v with the peer board's '2', w with a "
                  "PE0-PE0 jumper or a samc21 peer", crlf);
    bench.menu();
}

/// The single-board half runs on the DUT's own loop-back. On a SHARED
/// line that is a wire the peer sits on too: it can recognize a run of
/// test bytes as a command frame and answer, driving the line in the
/// middle of a measurement. So it is asked to stay mute - but ONLY
/// there. On the crossed pair the peer's transmitter reaches nothing but
/// the DUT's RXD and cannot disturb a loop-back measurement at all, so
/// nothing is armed and an interrupted run leaves nothing behind.
///
/// The window is short and RE-ARMED before every test rather than
/// covering the whole set: a run that dies half way then costs at most
/// one window of muteness, not a minute of it.
inline constexpr uint16_t stand_off_ms = 12'000;

uint8_t stand_off_buf[link::max_payload];
const uint8_t* stand_off_payload(uint16_t ms) {
    link::Params a{};
    a.cfg.apply = 0;
    a.ms = ms;
    link::put_params(stand_off_buf, a);
    return stand_off_buf;
}

bool ask_peer_to_stand_off(uint16_t ms) {
    if (!ensure_link()) return false;
    if (!shared_line()) return false;          // nothing to protect against
    return command(link::Op::standby, stand_off_payload(ms), link::params_size);
}

/// End it early: the single-board half is over, the peer may answer again.
void end_peer_stand_off() {
    (void)link_command_mode();
    (void)command(link::Op::standby, stand_off_payload(0), link::params_size);
}

/// While the guarded z runs: the stand-off is re-armed before each letter.
bool stand_off_renew = false;

/// What every letter does first: a refused leg of the previous letter is
/// forgotten, and the stand-off re-armed while z is guarded. One body,
/// called by each letter's prelude<> below.
[[gnu::noinline]] void before_letter() {
    leg_refused = false;
    if (stand_off_renew) {
        (void)command(link::Op::standby, stand_off_payload(stand_off_ms), link::params_size);
    }
}

template <void (*F)()>
void prelude() {
    before_letter();
    F();
}

void register_tests() {
    if constexpr (brio::test_letters_carry_any("jklmnopqrstuB")) {
        bench.peer_proof(ensure_link, peer_wire);
    }
    bench.letter(key<'a'>(), "instances", prelude<ta_instances>);
    bench.letter(key<'b'>(), "frames", prelude<tb_frames>);
    bench.letter(key<'c'>(), "overflow", prelude<tc_overflow>);
    bench.letter(key<'d'>(), "mpcm", prelude<td_mpcm>);
    bench.letter(key<'e'>(), "txc/dre", prelude<te_txc_dre>);
    bench.letter(key<'f'>(), "baud on the wire", prelude<tf_baud_on_the_wire>);
    bench.letter(key<'g'>(), "rebase", prelude<tg_rebase>);
    bench.letter(key<'h'>(), "auto-baud", prelude<th_autobaud>);
    bench.letter(key<'i'>(), "host spi", prelude<ti_mspi>);
    bench.letter(key<'I'>(), "injected errors", prelude<tI_injected>);
    bench.letter(key<'T'>(), "tx_idle on the pad", prelude<tT_tx_idle>);
    bench.letter(key<'R'>(), "a clock change after release() with bytes queued", prelude<tR_release_rebase>);
    bench.letter(key<'H'>(), "tx_room, tx_drained and in_handler", prelude<tH_room_edge>);
    bench.letter(key<'N'>(), "a round a task's baud refuses", prelude<tN_refused_baud>);
#if !defined(USART4)
    bench.letter(key<'F'>(), "SFDEN in Active mode (the AVR EA)", prelude<tF_sfden_active>);
#endif
    bench.second_letter(key<'j'>(), "link", prelude<tj_link>);
    bench.second_letter(key<'k'>(), "baud matrix", prelude<tk_baud>);
    bench.second_letter(key<'l'>(), "frame matrix", prelude<tl_frames_cross>);
    bench.second_letter(key<'m'>(), "errors", prelude<tm_errors>);
    bench.second_letter(key<'n'>(), "waveforms", prelude<tn_waveforms>);
    bench.second_letter(key<'o'>(), "auto-baud foreign", prelude<to_autobaud_foreign>);
    bench.second_letter(key<'p'>(), "mpcm", prelude<tp_mpcm_cross>);
    bench.second_letter(key<'q'>(), "sync roles", prelude<tq_sync>);
    bench.second_letter(key<'r'>(), "rs-485", prelude<tr_rs485>);
    bench.second_letter(key<'s'>(), "ircom", prelude<ts_irda>);
    bench.second_letter(key<'t'>(), "rebase", prelude<tt_rebase_traffic>);
    bench.second_letter(key<'u'>(), "lbme pad", prelude<tu_lbme_pad>);
    bench.letter(key<'v'>(), "wiring probe (with the peer board's '2')", prelude<tv_wiring>, false);
    bench.letter(key<'w'>(), "one-wire (a PE0-PE0 jumper, or a samc21 peer)", prelude<tw_onewire>, false);
    bench.letter(key<'x'>(), "clock comparison (ppm)", prelude<tx_clocks>, false);
    bench.second_letter(key<'B'>(), "the repeated blast through the Uart task", prelude<tB_blast>);
    bench.letter(key<'C'>(), "a baud change never waits", prelude<tC_baud_change>);
    bench.letter(key<'D'>(), "a dynamic clock's switch never waits", prelude<tD_busy_switch>);
#if defined(CLKCTRL_CFDEN_bm)
    bench.letter(key<'E'>(), "the forced commit after a clock failure", prelude<tE_forced_commit>);
#endif
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
#if defined(USART4)
ISR(USART4_RXC_vect) { (void)UlTx::rxc(); }
ISR(USART4_DRE_vect) {
    UlTx::dre();
    if (probe_armed) HandlerProbe::ask();   // letter H
}
#else
ISR(USART1_RXC_vect) { (void)UlTx::rxc(); }
ISR(USART1_DRE_vect) {
    UlTx::dre();
    if (probe_armed) HandlerProbe::ask();   // letter H
}
#endif
ISR(TCB0_INT_vect) {
    isr_last_width = Meter::width_ticks();
    isr_captures = isr_captures + 1;
}
ISR(RTC_PIT_vect) { Ticker::pit(); }

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    print(serial, crlf, "test_avr_serial - USART test suite (board ", board,
          ", clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
          at24 ? " 24 MHz, silicon rev " : " 20 MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
    register_tests();
    help();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else if (c == 'z' || c == 'Z') {
            // The single-board set, guarded where the line is shared.
            const bool guarded = ask_peer_to_stand_off(stand_off_ms);
            if (guarded) {
                print(serial, "  (shared line: the peer board asked to stay quiet, ",
                      stand_off_ms, " ms re-armed per test)", crlf);
            }
            stand_off_renew = guarded;
            (void)bench.handle('z');
            stand_off_renew = false;
            if (guarded) end_peer_stand_off();
        }
        // 'w' is a SET of its own (the shared-wire block, outside y/z):
        // close it with the "ALL:" line so bench.py run can judge it.
        else if (c == 'w' || c == 'W') {
            if (const auto t = bench.handle('w')) {   // not held: the bench answers
                print(serial, "ALL: ", t->pass, " pass, ", t->fail, " fail");
                if (bench.skipped() != 0u) print(serial, ", ", bench.skipped(), " skipped");
                print(serial, crlf);
            }
        }
        else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
