// usart_peer - the INSTRUMENT half of a two-board USART test: the
// scriptable peer that test_avr_serial (the DUT) drives IN BAND over
// the very link under test.
//
// It is deliberately not a kernel app: one blocking loop that polls the
// link, decodes a command frame (src/apps/usart_link.hpp), acknowledges
// it and then becomes for a bounded moment whatever the DUT needs on
// the other end of the wire - an echo, a silent sink, a generator, a
// flood, a break, a foreign auto-baud sender, a cycle-counted bit-banger
// that a clean UART could never be. Every mode-changing command carries
// a frame count and a millisecond deadline, after which the peer
// restores command mode BY ITSELF: that is the recovery guarantee the
// DUT's tests lean on.
//
// Link: USART4 at its default position - TXD PE0, RXD PE1, XCK PE2. Two
// wirings are supported and the peer FINDS OUT which one the desk has
// (usart_link.hpp Topology): the crossed full-duplex pair (each board's
// PE0 to the other's PE1, PE1 to the other's PE0, PE2 to PE2) or a
// single wire between the two TXD pads,
// which is the one-wire bus of 27.3.3.2.6. Console command '2' is the
// wiring probe that names every connection outright.
//
// Console: USART2 ALT1 (PF4/PF5) at 460800, observability only.
//   ? help | i status and counters | 0 back to command mode
//   | 1 arm one-wire standby | 2 wiring probe | 3 trace the commands
//
// The stand-off (opcode `standby`) is the other half of sharing a wire:
// while the DUT runs its SINGLE-board half this peer sits on its
// loop-back, so it is told to stay mute for the duration - it keeps
// decoding, it just answers nothing but the command that ends it.
//
// THE DARK DISCIPLINE (usart_link.hpp): while it is searching for the
// wiring this peer releases its transmitter and holds no pull on PE0 or
// PE1 - the far board's single-board letters walk those wires with their
// own pulls - and it naks a bad checksum only while ENGAGED, within
// link::engage_ms of the last frame that checked out. A pull-up on its
// receive pad (or on the shared wire) and an idling transmitter come only
// once a frame has proven the wiring.
//
// TIME (usart_link.hpp, TIME IN THE PAYLOAD): the protocol's 24 MHz ticks
// are this peer's CPU cycles on a 24 MHz board, the core running the
// crystal undivided; the Report's span is read on TCB0 + TCB1 cascaded at
// CLK_PER (avrxt/tcb.hpp's CascadedCounter), so its counts are the same
// ticks with no conversion. On the AVR EA board the core runs its 20 MHz
// quartz, and cycles_of_ticks()/ticks_of_cycles() convert both ways (a
// glitch width in, the span and a bit-banged cell out).
//
// THE AVR EA: no USART reaches PORTE, so the link is USART1 on ALT1 - TXD
// PC4, RXD PC5, XCK PC6 - which the AVR64EA48 board jumpers onto PE0..PE2
// (board.hpp's board::pc_pe_jumpers): the same nets; the PE pads stay
// inputs.
//
// A DUT OF ANOTHER FAMILY is met where its silicon differs (the SAM C21's
// SERCOM on this desk): an IRCOM receive finds the far coder's pulse sense
// on its idle line and inverts its receive pin for a coder that pulses
// high (match_ircom_sense()); onewire answers after the command channel's
// turnaround, since a push-pull DUT's stop bit is still on the wire when
// RXCIF rises; the echo/sink loop keeps a gapless 3 Mbaud burst
// (run_echo_as()); and hold_pad presents a LEVEL on a link pad, the
// SERCOM's CTS input being this end's XCK wire (run_hold_pad()).
//
// The banner reports the USERROW board label and whether THIS board's
// 24 MHz crystal started: the peer's clock is the reference the DUT's
// auto-baud and error-tolerance tests are measured against, so its
// quality is itself a bench fact.

// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>
#include <util/delay_basic.h>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "util/print.hpp"

#include "usart_link.hpp"

#include "board.hpp"

// The board's HF clock (board.hpp): the DB board's crystal on its
// XOSCHF, or on the AVR128DA48 board a quartz oscillator feeding EXTCLK, so the time base is crystal-referenced on either part
// and `ident` reports it so (xtal = 1) whenever the source started.
using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;
using link::Op;

using Console = Uart<2, Route::alt1>;
constexpr Console console;

/// THE LINK: the USART whose pads are the board-to-board wires PE0..PE3 -
/// USART4 at its default route on the AVR DA/DB; on the AVR EA, which has
/// no USART on PORTE, USART1 on ALT1 (TXD PC4, RXD PC5, XCK PC6), which
/// its board jumpers onto PE0..PE3 (board.hpp's board::pc_pe_jumpers):
/// the same nets, each with one driver - the PE pads stay inputs.
constexpr bool link_on_porte = usart_count >= 5;
static_assert(link_on_porte || board::pc_pe_jumpers,
              "the link reaches the board-to-board wires through the PC4..PC7 jumpers");
constexpr uint8_t link_n = link_on_porte ? 4 : 1;
constexpr UsartRoute link_route = link_on_porte ? UsartRoute::def : UsartRoute::alt1;
constexpr char link_port = link_on_porte ? 'E' : 'C';
constexpr uint8_t link_pin0 = link_on_porte ? 0 : 4;
#if defined(USART4)
#define LINK_PORT PORTE
#else
#define LINK_PORT PORTC
#endif
using Link = Usart<link_n>;
using LinePin = Pin<link_port, link_pin0>;                               // TXD pad: the bit-bang and break line
using RxdPin = Pin<link_port, static_cast<uint8_t>(link_pin0 + 1u)>;    // RXD pad: DRIVE_RXD drives the DUT's TXD
using XckPin = Pin<link_port, static_cast<uint8_t>(link_pin0 + 2u)>;

constexpr uint16_t firmware_version = 0x0106;   ///< see usart_link.hpp's Ident

/// THE SPAN'S RULER: TCB0 counts CLK_PER, TCB1 counts TCB0's overflow,
/// both capture on one software event - a coherent 32-bit count of 24 MHz
/// ticks. TCB0 and TCB1 exist on every DA/DB package, and any channel
/// carries a TCB's OVF and a software event. Each received character
/// costs one event strobe (a store); the captures are read once, after
/// the run: an Input Capture event overwrites CCMP (DS40002247B
/// 24.3.3.1.3), so what they hold then is the LAST character's stamp.
using SpanLo = Tcb<0>;
using SpanHi = Tcb<1>;
using Span = CascadedCounter<SpanLo, SpanHi>;
using SpanCarry = EventChannel<0>;
using SpanSnap = EventChannel<1>;

bool crystal_ok = false;
/// Which wiring the desk turns out to have (usart_link.hpp Topology).
/// The peer alternates until a command frame arrives, believes that
/// answer while the channel keeps working, and goes back to alternating
/// once it has been silent for link::rediscover_ms. Nothing here is ever
/// latched for good: a desk that gets re-jumpered under two running
/// firmwares has to converge by itself, and a topology that is believed
/// for ever cannot.
link::Topology topo = link::Topology::full_duplex;
bool proven = false;
link::Decoder decoder;
link::Report last_report;
uint32_t commands = 0, naks = 0, actions = 0;
bool one_wire_standby = false;

/// When the acknowledgement of the command being executed left the
/// line. The DUT reconfigures link::settle_ms after that same instant,
/// so every action of this peer waits a little longer before touching
/// the wire: whoever transmits first must be sure the other end is
/// already listening in the new configuration.
uint32_t ack_ms = 0;
uint32_t last_byte_ms = 0;
uint32_t last_frame_ms = 0;   ///< when a whole command frame last decoded
uint32_t last_flip_ms = 0;    ///< when the discovery last changed topology
uint32_t standby_until = 0;   ///< mute until this millisecond (0 = answering)
uint32_t engaged_until = 0;   ///< nak a bad checksum only before this millisecond

/// Within link::engage_ms of the last frame that checked out, or of the
/// end of the action it commanded (usart_link.hpp, THE DARK DISCIPLINE).
bool engaged() { return engaged_until != 0 && Ticker::millis() < engaged_until; }

void settle() {
    while (Ticker::millis() - ack_ms < static_cast<uint32_t>(link::settle_ms) + 2u) {
    }
}

// ---- small conversions --------------------------------------------------------

UsartBits bits_of(uint8_t n) {
    switch (n) {
        case 5: return UsartBits::five;
        case 6: return UsartBits::six;
        case 7: return UsartBits::seven;
        case link::bits9_low: return UsartBits::nine_low_first;
        case link::bits9_high: return UsartBits::nine_high_first;
        default: return UsartBits::eight;
    }
}

UsartParity parity_of(uint8_t n) {
    switch (n) {
        case 1: return UsartParity::even;
        case 2: return UsartParity::odd;
        default: return UsartParity::none;
    }
}

uint16_t data_mask(uint8_t bits) {
    const uint8_t n = bits >= link::bits9_low ? 9 : bits;
    return static_cast<uint16_t>((1u << n) - 1u);
}

/// CPU cycles of one bit at a rate - the unit every bit-banged shape
/// here is built from, never a magic number. On this peer a CPU cycle IS
/// the protocol's 24 MHz tick (usart_link.hpp, TIME IN THE PAYLOAD): the
/// core runs the crystal's 24 MHz undivided.
static_assert(SysClock::hz == 24'000'000UL || SysClock::hz == 20'000'000UL,
              "usart_link.hpp counts time in 24 MHz ticks: this peer converts from 24 or 20 MHz");

/// The protocol's 24 MHz ticks against this core's cycles (usart_link.hpp,
/// TIME IN THE PAYLOAD): one each on a 24 MHz board, five cycles for six
/// ticks on the AVR EA board's 20 MHz.
constexpr uint32_t cycles_of_ticks(uint32_t ticks) {
    return SysClock::hz == 24'000'000UL
               ? ticks
               : static_cast<uint32_t>(static_cast<uint64_t>(ticks) * SysClock::hz / 24'000'000ULL);
}
constexpr uint32_t ticks_of_cycles(uint32_t cycles) {
    return SysClock::hz == 24'000'000UL
               ? cycles
               : static_cast<uint32_t>(static_cast<uint64_t>(cycles) * 24'000'000ULL / SysClock::hz);
}
/// IRCOM's pulse lengths count CLK_PER cycles (TXPLCTRL, RXPLCTRL), so the
/// payload's are 24 MHz ticks: converted here, but for the codes that are
/// not lengths - 0 (3/16 of a bit, and no filter) and TXPL's 0xFF (the
/// coder off).
uint8_t pulse_of_ticks(uint8_t ticks, bool tx) {
    if constexpr (SysClock::hz == 24'000'000UL) {
        (void)tx;
        return ticks;
    } else {
        if (ticks == 0u || (tx && ticks == 0xFFu)) return ticks;
        return static_cast<uint8_t>(cycles_of_ticks(ticks));
    }
}

uint32_t cycles_per_bit(uint32_t rate) {
    if (rate == 0) return 2500;
    return SysClock::hz / rate;
}

void set_inven(char port, uint8_t pin, bool on) {
    volatile uint8_t& c = pinctrl_of(port, pin);
    if (on) c |= PORT_INVEN_bm;
    else c &= static_cast<uint8_t>(~PORT_INVEN_bm);
}

// ---- the link ------------------------------------------------------------------

/// True while the link is a single wire between the two TXD pads.
bool shared() { return topo == link::Topology::shared; }

/// May the transmitter sit enabled BETWEEN frames? Only on the crossed
/// pair, where this board's TXD wire reaches nothing but the other
/// board's RXD - and only once the topology has been PROVEN by a
/// decoded frame. While discovery is still guessing, the peer drives
/// nothing at all: a probe that idled its TXD high would, on a shared
/// desk, fight the other board's transmitter for as long as it guessed
/// wrong.
bool tx_idle_on() { return !shared() && proven; }

/// Half-duplex turnaround guard. RXCIF is raised at the MIDDLE of the
/// stop bit - half a bit BEFORE the sender's TXCIF - so an end that
/// answers at once starts its start bit while the other end is still
/// transmitting with its receiver off, and the answer's first bits are
/// swallowed (measured: two bits lost at 2400 baud, the receiver then
/// locking onto a later low). Wait four bit times, derived from the
/// BAUD register in force, before taking the line.
void turnaround_guard() {
    const uint32_t bit_cycles =
        (static_cast<uint32_t>(Link::baud_reg()) * Link::samples()) / 64u;
    delay_cycles(4u * (bit_cycles ? bit_cycles : 1u));
}

/// Take the line to answer. On a shared wire that also means muting the
/// receiver, which LBME would otherwise feed with our own echo. The pin
/// and the transmitter are claimed UNCONDITIONALLY: they are already
/// ours whenever tx_idle_on(), and the one case that needs the claim is
/// answering out of a non-driving discovery configuration - where
/// command_mode() deliberately left the transmitter off.
void line_talk() {
    turnaround_guard();
    if (shared()) Link::enable_rx(false);
    LINK_PORT.OUTSET = LinePin::mask;
    LINK_PORT.DIRSET = LinePin::mask;
    Link::enable_tx(true);
    Link::clear_txc();          // so line_listen waits for THIS burst
}

/// The pull-ups on the two data pads, set or cleared together with the
/// state that allows them: none while searching (the dark discipline), the
/// receive pad's once the crossed pair is proven, the shared wire's (PE0)
/// once a shared line is.
void hold_pads() {
    volatile uint8_t& pe0 = pinctrl_of(link_port, link_pin0 + 0u);
    volatile uint8_t& pe1 = pinctrl_of(link_port, link_pin0 + 1u);
    const bool shared_up = proven && shared();
    const bool rx_up = proven && !shared();
    if (shared_up) pe0 |= PORT_PULLUPEN_bm;
    else pe0 &= static_cast<uint8_t>(~PORT_PULLUPEN_bm);
    if (rx_up) pe1 |= PORT_PULLUPEN_bm;
    else pe1 &= static_cast<uint8_t>(~PORT_PULLUPEN_bm);
}

/// Turnaround the other way: let the last frame leave, hand the wire
/// back to the pull-up and listen again. It OWNS the wait for the line
/// to go idle - TXCIF is write-one-to-clear, so a caller that waits too
/// and then calls this would spin out its whole budget deaf.
void line_listen(bool wait = true) {
    if (wait) (void)Link::wait_line_idle(200'000u);
    if (!tx_idle_on()) {
        Link::enable_tx(false);
        LINK_PORT.DIRCLR = LinePin::mask;
        hold_pads();
    }
    if (shared()) {
        Link::flush_rx();
        Link::enable_rx(true);
    }
}

/// Command mode: async 8N1 at link::command_baud. On the full-duplex
/// wiring both directions are simply on; on a shared line the receiver
/// listens to the TXD pad through LBME and the transmitter is taken up
/// only for the duration of an answer. While the wiring is not proven
/// the transmitter is off, PE0 an input and NEITHER data pad pulled
/// (hold_pads): the peer is dark.
bool command_mode() {
    set_inven(link_port, link_pin0 + 2u, false);
    set_inven(link_port, link_pin0 + 1u, false);
    const bool ok = Link::init({.route = link_route,
                                .baud = usart_baud_reg(SysClock::hz, link::command_baud),
                                .tx = tx_idle_on(),
                                .loop_back = shared()});
    if (shared() || !proven) LINK_PORT.DIRCLR = LinePin::mask;
    // Once proven, the idle level of an input that nobody drives is the
    // pull-up's: a floating RXD invents frames. Before that, the frames
    // it invents are the decoder's to absorb - a pull here would load the
    // far board's single-board measurements.
    hold_pads();
    Link::flush_rx();
    Link::clear_txc();
    decoder.reset();
    one_wire_standby = false;
    return ok;
}

/// Apply a commanded configuration. False (and the link left as it was
/// found, in command mode) when this silicon cannot express it.
bool apply_cfg(const link::Cfg& c) {
    if (!c.apply) return true;
    // CTRLC.SBMODE: one or two stop bits and nothing else - the half and
    // one-and-a-half stops usart_link.hpp encodes (0x81, 0x83) are a
    // capability this USART has not got, refused like any other.
    if (c.stop != 1u && c.stop != 2u) return false;
    UsartConfig u{};
    u.route = link_route;
    switch (c.mode) {
        case link::Mode::sync_client:
        case link::Mode::sync_host: u.mode = UsartMode::sync; break;
        case link::Mode::ircom: u.mode = UsartMode::ircom; break;
        default: u.mode = UsartMode::async; break;
    }
    u.bits = bits_of(c.bits);
    u.parity = parity_of(c.parity);
    u.two_stop = c.stop >= 2;
    u.rx_mode = (c.flags & link::flag_clk2x) ? UsartRxMode::clk2x : UsartRxMode::normal;
    u.sync_client = c.mode == link::Mode::sync_client;
    u.multiprocessor = (c.flags & link::flag_mpcm) != 0;
    u.tx_pulse = pulse_of_ticks(c.txpl, true);
    u.rx_pulse = pulse_of_ticks(c.rxpl, false);
    if (shared()) {
        u.loop_back = true;      // the receiver listens to the TXD pad
        u.tx = false;            // the wire is taken only to answer
    }
    const uint8_t s = usart_samples(u.mode, u.rx_mode);
    u.baud = usart_baud_reg(SysClock::hz, c.rate, s);
    if (u.baud == 0) {
        if (u.sync_client) u.baud = 64;         // a client ignores BAUD entirely
        else return false;
    }
    if (!Link::init(u)) return false;
    set_inven(link_port, link_pin0 + 2u, (c.flags & link::flag_invert_xck) != 0);
    if (shared()) LINK_PORT.DIRCLR = LinePin::mask;
    hold_pads();
    Link::flush_rx();
    return true;
}

void put_link(uint8_t b) { (void)Link::send(b, 200'000u); }

void answer(Op op, const uint8_t* p, uint8_t len) {
    line_talk();
    link::write_frame(put_link, op, p, len);
    line_listen();
}

void ack(Op op, uint8_t sum, bool good) {
    const uint8_t p[2] = {link::byte_of(op), sum};
    answer(good ? Op::ack : Op::nak, p, 2);
}

// ---- accounting ----------------------------------------------------------------

void account(link::Report& r, const UsartFrame& f) {
    if (f.frame_error && r.ferr < 255) ++r.ferr;
    if (f.parity_error && r.perr < 255) ++r.perr;
    if (f.overflow && r.ovf < 255) ++r.ovf;
    r.sum = static_cast<uint16_t>(r.sum + f.data);
    ++r.count;
}

// ---- bit-banged shapes (what a clean UART cannot do) ---------------------------
//
// One _delay_loop_2 iteration is four cycles; the port write and the
// loop around it cost about a dozen more, taken off here. The DUT
// measures every shape back through a TCB pulse-width meter, so the
// absolute calibration matters less than the RATIO between a nominal
// cell and a distorted one - and that ratio is exact, both coming from
// this same routine.

[[gnu::always_inline]] inline void bb_wait(uint16_t cycles) {
    _delay_loop_2(cycles > 20 ? static_cast<uint16_t>((cycles - 12) / 4) : 2);
}

/// The width of bit cell `idx` (0 = start, 1..n = data, n+1 = stop),
/// stretched or shrunk by `pct` when it is the chosen one.
uint16_t cell_cycles(uint32_t nominal, int8_t cell, int8_t pct, int8_t idx) {
    int32_t v = static_cast<int32_t>(nominal);
    if (cell == idx && pct != 0) {
        v += static_cast<int32_t>((static_cast<int32_t>(nominal) * pct) / 100);
    }
    if (v < 24) v = 24;
    if (v > 60'000) v = 60'000;
    return static_cast<uint16_t>(v);
}

/// One 8N1 frame, LSB first, on `bm` of LINK_PORT. Interrupts off: this is
/// the only place in the peer where a cycle is a unit of measurement.
/// The ten cell widths are worked out BEFORE the timed section -
/// cell_cycles() multiplies and divides 32-bit values, which inside the
/// loop cost about a hundred cycles a cell and showed up on the DUT as a
/// four to five per cent baud error at 9600.
void bb_frame(uint8_t bm, uint32_t nominal, uint8_t value, int8_t cell, int8_t pct) {
    uint16_t w[10];
    for (int8_t i = 0; i < 10; ++i) w[i] = cell_cycles(nominal, cell, pct, i);
    const uint8_t saved = SREG;
    cli();
    LINK_PORT.OUTCLR = bm;                                    // start bit
    bb_wait(w[0]);
    for (uint8_t i = 0; i < 8; ++i) {
        if (value & (1u << i)) LINK_PORT.OUTSET = bm;
        else LINK_PORT.OUTCLR = bm;
        bb_wait(w[i + 1]);
    }
    LINK_PORT.OUTSET = bm;                                    // stop bit
    bb_wait(w[9]);
    SREG = saved;
}

/// `pulses` low pulses of `width` CPU cycles on an otherwise idle line,
/// `gap_us` apart: the false-start-rejection probe.
void bb_glitch(uint8_t bm, uint16_t pulses, uint16_t width, uint8_t gap_us) {
    // _delay_loop_1 counts in a BYTE (three cycles an iteration), so it
    // tops out around 765 cycles: anything wider goes through the 16-bit
    // loop instead. Below that it is the only way to shape a pulse a few
    // cycles wide.
    const bool fine = width <= 200;
    const uint8_t loops = width >= 6 ? static_cast<uint8_t>((width - 3) / 3) : 1;
    for (uint16_t i = 0; i < pulses; ++i) {
        const uint8_t saved = SREG;
        cli();
        LINK_PORT.OUTCLR = bm;
        if (fine) _delay_loop_1(loops);
        else delay_cycles(width - 8u);
        LINK_PORT.OUTSET = bm;
        SREG = saved;
        delay_us_runtime(cycles_per_us(SysClock::hz), gap_us ? gap_us : 1u);
    }
}

/// Take one PORTE pin away from the USART and hold it idle high.
void claim_line(uint8_t bm) {
    LINK_PORT.OUTSET = bm;
    Link::release();
    LINK_PORT.OUTSET = bm;
    LINK_PORT.DIRSET = bm;
    delay_us(clock, 200);
}

// ---- the actions ----------------------------------------------------------------

/// THE PULSE SENSE OF THE FAR CODER, read off the idle line. This
/// board's IRCOM receiver takes a LOW pulse on an idle-HIGH line as a 0
/// (DS40002247B 27.3.3.2.7: the pins carry the inverted values of the
/// infrared pulse) - what its own coder and every coder of its family
/// send. A coder of the opposite sense (the SAM C21's: a HIGH pulse for a
/// 0, the line idling low, DS60001479M 31.6.3.3) is recognized by the
/// level its line idles at once the DUT has taken up its end, and the
/// receive pin is inverted for it (PINnCTRL.INVEN, 18.3.2.3) - the one
/// inversion this end can supply. Toggling INVEN is an edge on the pin,
/// so the receiver is flushed after it; command_mode() clears it. On the
/// crossed pair alone: on a shared line the pin is this board's TXD too,
/// and INVEN would invert what it sends.
void match_ircom_sense() {
    if (shared()) return;
    for (uint16_t k = 0; k < 300u; ++k) {          // 300 us of idle line
        if ((LINK_PORT.IN & RxdPin::mask) != 0u) return;   // idles high: the sense matches
        delay_us(clock, 1);
    }
    set_inven(link_port, link_pin0 + 1u, true);
    delay_us(clock, 20);
    Link::flush_rx();
}

/// THE HOT PATH, the sink's above all: a far transmitter's gapless burst
/// arrives a frame every 80 CPU cycles at 3 Mbaud, and every character is
/// stamped as it completes, so a turn that lags the wire both loses
/// frames and moves the stamps. COUNTED IN THE RELEASE LISTING: a clean
/// character's sink path is the RXCIF test, the stamp's event strobe, the
/// two data-register reads, the error test, the sum and the count - some
/// twenty-five cycles, no call (the frame read is the driver's inline
/// receive_as<>() for the character size the Cfg names - the loop is
/// FLATTENED, or the frame's out-of-line frame_of() is a call and a stack
/// frame a character -, the counters are locals); an idle turn reads the
/// millisecond clock once in 256. Before,
/// a call to receive() and one to account() a character and a millis()
/// call every idle turn took the loop past 120 cycles, and a 2 Mbaud
/// burst lost one frame in five.
template <UsartBits B>
[[gnu::flatten]] link::Report run_echo_as(const link::Params& a, bool sink) {
    link::Report r{};
    settle();
    if (a.cfg.apply && a.cfg.mode == link::Mode::ircom) match_ircom_sense();
    // Whatever the DUT's own reconfiguration put on the line while this
    // end was already listening is not traffic: a released pad dips, and
    // a dip is a start bit. The DUT holds off until after this point.
    Link::flush_rx();
    (void)Span::captured();             // CAPT clear, so the first read() waits
    uint32_t first = 0;
    const uint16_t want = a.count;
    const uint16_t bound = a.ms;
    uint16_t n = 0, sum = 0;
    uint8_t ferr = 0, perr = 0, ovf = 0, idle = 0;
    const uint32_t t0 = Ticker::millis();
    while (n < want) {
        if (Link::rxc_flag()) {
            // The stamp first: the character is complete NOW, and what
            // the loop does with it is not the DUT's transmitter.
            if (n == 0) first = Span::read();
            else SpanSnap::pulse();
            const UsartFrame f = Link::receive_as<B>();
            if (!f.clean()) [[unlikely]] {
                if (f.frame_error && ferr < 255) ++ferr;
                if (f.parity_error && perr < 255) ++perr;
                if (f.overflow && ovf < 255) ++ovf;
            }
            sum = static_cast<uint16_t>(sum + f.data);
            ++n;
            if (!sink) {
                line_talk();
                (void)Link::send(f.data, 200'000u);
                line_listen();
            }
            continue;
        }
        if (++idle == 0u && Ticker::millis() - t0 >= bound) {
            r.flags |= link::report_timed_out;
            break;
        }
    }
    r.count = n;
    r.sum = sum;
    r.ferr = ferr;
    r.perr = perr;
    r.ovf = ovf;
    if (n >= 2) r.span = ticks_of_cycles(Span::captured() - first);
    line_listen();
    return r;
}

/// The loop for the character size the Cfg names: nine bits low byte
/// first shift the FIFO on RXDATAH, every other size on RXDATAL.
link::Report run_echo(const link::Params& a, bool sink) {
    return a.cfg.apply && a.cfg.bits == link::bits9_low
               ? run_echo_as<UsartBits::nine_low_first>(a, sink)
               : run_echo_as<UsartBits::eight>(a, sink);
}

/// `send` and `blast` over one generator: link::Stream for the shared
/// patterns, link::ParityHitStream for pattern_parity_hits - both a constant
/// cost a frame.
template <typename Gen>
link::Report run_send_with(const link::Params& a, bool blast, Gen stream) {
    link::Report r{};
    settle();
    // `send` reads aux16 as EXTRA lead-in milliseconds: a DUT that has to
    // stand up an interrupt-driven transport first needs more than the
    // rendezvous window.
    if (a.aux16) delay_us_runtime(cycles_per_us(SysClock::hz),
                                  static_cast<uint32_t>(a.aux16) * 1000u);
    const uint16_t mask = data_mask(a.cfg.bits);
    const uint32_t gap = blast ? 0u : (2u * 1'000'000u) / (a.cfg.rate ? a.cfg.rate : 1u);
    // A blast repeats (usart_link.hpp's Params): the stream runs on across
    // the repeats, the gap between them in 100 us units, the deadline
    // checked between them. A send is one run. The stream costs the same
    // every frame, so a blast stays gapless whatever the pattern.
    const uint16_t repeats = blast && a.aux16 > 1u ? a.aux16 : 1u;
    const uint32_t repeat_gap_us = static_cast<uint32_t>(a.aux8) * 100u;
    const uint32_t t0 = Ticker::millis();
    line_talk();
    for (uint16_t k = 0; k < repeats; ++k) {
        if (k != 0) {
            if (a.ms != 0 && Ticker::millis() - t0 >= a.ms) {
                r.flags |= link::report_timed_out;
                break;
            }
            if (repeat_gap_us) delay_us_runtime(cycles_per_us(SysClock::hz), repeat_gap_us);
        }
        bool sent = true;
        for (uint16_t i = 0; i < a.count; ++i) {
            const uint16_t v = static_cast<uint16_t>(stream.next()) & mask;
            if (!Link::send(v, 200'000u)) {
                sent = false;
                break;
            }
            r.sum = static_cast<uint16_t>(r.sum + v);
            ++r.count;
            if (gap) delay_us_runtime(cycles_per_us(SysClock::hz), gap);
        }
        if (!sent) break;
    }
    line_listen();
    return r;
}

link::Report run_send(const link::Params& a, bool blast) {
    if (a.pattern == link::pattern_parity_hits) {
        return run_send_with(a, blast, link::ParityHitStream(a.value));
    }
    return run_send_with(a, blast, link::Stream(a.pattern, a.value));
}

/// Address frame (ninth bit set) followed by its data frames, per group.
/// The groups are (address, count) pairs appended to the payload.
link::Report run_send_mpcm(const link::Params& a, const uint8_t* pairs) {
    link::Report r{};
    settle();
    uint8_t seq = a.value;
    line_talk();
    for (uint8_t g = 0; g < a.groups; ++g) {
        const uint16_t addr = static_cast<uint16_t>(0x100u | pairs[2 * g]);
        if (!Link::send(addr, 200'000u)) break;
        r.sum = static_cast<uint16_t>(r.sum + addr);
        ++r.count;
        for (uint8_t k = 0; k < pairs[2 * g + 1]; ++k) {
            const uint16_t v = seq++;                       // ninth bit clear: data
            if (!Link::send(v, 200'000u)) break;
            r.sum = static_cast<uint16_t>(r.sum + v);
            ++r.count;
        }
    }
    line_listen();
    return r;
}

/// TXD held low for `count` bit times, from PORT with the transmitter
/// off: the only way to make a break longer than a character.
link::Report run_break(const link::Params& a) {
    link::Report r{};
    settle();
    const uint32_t bit_cyc = cycles_per_bit(a.cfg.rate);
    line_talk();
    Link::enable_tx(false);
    LINK_PORT.OUTSET = LinePin::mask;
    LINK_PORT.DIRSET = LinePin::mask;
    delay_cycles(bit_cyc * 2u);
    LINK_PORT.OUTCLR = LinePin::mask;
    delay_cycles(bit_cyc * a.count);
    LINK_PORT.OUTSET = LinePin::mask;
    delay_cycles(bit_cyc * 2u);
    Link::enable_tx(true);
    line_listen(/*wait=*/false);        // nothing was transmitted, only a level held
    r.count = a.count;
    r.aux16 = Link::baud_reg();
    return r;
}

/// The foreign sender: a break of `aux16` bit times, a sync character
/// (0x55 or a deliberately wrong one) and `aux8` payload bytes, all at
/// a rate this board computes from ITS OWN crystal.
link::Report run_autobaud_tx(const link::Params& a) {
    link::Report r{};
    settle();
    const uint32_t bit_cyc = cycles_per_bit(a.cfg.rate);
    line_talk();
    Link::enable_tx(false);
    LINK_PORT.OUTSET = LinePin::mask;
    LINK_PORT.DIRSET = LinePin::mask;
    delay_cycles(bit_cyc * 4u);
    LINK_PORT.OUTCLR = LinePin::mask;
    delay_cycles(bit_cyc * (a.aux16 ? a.aux16 : 16u));
    LINK_PORT.OUTSET = LinePin::mask;
    delay_cycles(bit_cyc * 2u);
    Link::enable_tx(true);
    (void)Link::send(a.value, 200'000u);                 // the sync field
    r.sum = a.value;
    ++r.count;
    for (uint8_t k = 0; k < a.aux8; ++k) {
        const uint8_t v = static_cast<uint8_t>(0xA0 + k);
        if (!Link::send(v, 200'000u)) break;
        r.sum = static_cast<uint16_t>(r.sum + v);
        ++r.count;
    }
    r.aux16 = Link::baud_reg();                          // the peer's own divisor
    line_listen();
    return r;
}

link::Report run_bitbang(const link::Params& a, uint8_t bm) {
    link::Report r{};
    const uint32_t nominal = cycles_per_bit(a.cfg.rate);
    claim_line(bm);
    settle();
    if (a.aux16 != 0) {
        // A break field ahead of the frames: the auto-baud probes need
        // the break and the (distorted) sync character to come from the
        // same cycle-counted generator, with no command frame between.
        LINK_PORT.OUTCLR = bm;
        delay_cycles(nominal * a.aux16);
        LINK_PORT.OUTSET = bm;
        delay_cycles(nominal * 2u);
    }
    for (uint16_t i = 0; i < a.count; ++i) {
        bb_frame(bm, nominal, a.value, a.cell, a.pct);
        delay_cycles(nominal * 4u);                      // a clean idle between frames
        r.sum = static_cast<uint16_t>(r.sum + a.value);
        ++r.count;
    }
    r.aux16 = static_cast<uint16_t>(ticks_of_cycles(nominal));
    return r;
}

link::Report run_glitch(const link::Params& a, uint8_t bm) {
    link::Report r{};
    claim_line(bm);
    settle();
    bb_glitch(bm, a.count, static_cast<uint16_t>(cycles_of_ticks(a.aux16)), a.aux8);
    r.count = a.count;
    r.aux16 = a.aux16;
    return r;
}

/// A LEVEL on one link pad: the USART let go, the pad driven push-pull
/// at the commanded level for `ms`, read back at the end (the DUT holding
/// the wire the other way shows there), then handed back undriven with
/// OUT cleared - command mode then sets the pulls the dark discipline
/// allows (hold_pads()). The far board's CTS is its XCK wire, and a
/// synchronous host's XCK runs while the instance is enabled
/// (docs/avrxt/usart.md): this is the one level the desk can present on it.
link::Report run_hold_pad(const link::Params& a) {
    link::Report r{};
    uint8_t bm = 0;
    switch (a.value) {
        case link::pad_txd: bm = LinePin::mask; break;
        case link::pad_rxd: bm = RxdPin::mask; break;
        case link::pad_xck: bm = XckPin::mask; break;
        default: r.flags |= link::report_cfg_failed; return r;
    }
    Link::release();
    if (a.aux8 != 0) LINK_PORT.OUTSET = bm; else LINK_PORT.OUTCLR = bm;
    LINK_PORT.DIRSET = bm;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < a.ms) {
    }
    r.aux16 = (LINK_PORT.IN & bm) != 0 ? 1u : 0u;
    LINK_PORT.DIRCLR = bm;
    LINK_PORT.OUTCLR = bm;
    r.count = 1;
    return r;
}

/// Half duplex on the shared line: the peer joins with LBME + ODME and
/// answers every byte it hears, taking the line only to reply. Needs
/// the PE0-PE0 jumper, not the crossed pair.
link::Report run_onewire(const link::Params& a) {
    link::Report r{};
    UsartConfig u{};
    u.route = link_route;
    u.baud = usart_baud_reg(SysClock::hz, a.cfg.rate ? a.cfg.rate : link::command_baud);
    u.loop_back = true;
    u.open_drain = true;
    u.tx = false;                                        // listening first
    if (!Link::init(u)) {
        r.flags |= link::report_cfg_failed;
        return r;
    }
    settle();
    const uint32_t t0 = Ticker::millis();
    while (r.count < a.count) {
        if (Link::rxc_flag()) {
            const UsartFrame f = Link::receive();
            account(r, f);
            // RXCIF rises in the middle of the DUT's stop bit: answering at
            // once would start this frame while that stop bit is still on
            // the wire - a fight when the DUT's transmitter is push-pull
            // and not open drain (the SAM C21's SERCOM has none). The
            // command channel's guard, four bit times.
            turnaround_guard();
            Link::enable_tx(true);                       // talk
            (void)Link::send(static_cast<uint16_t>(f.data ^ 0xFFu), 200'000u);
            (void)Link::wait_line_idle();
            Link::enable_tx(false);                      // listen
            Link::flush_rx();                            // drop our own echo
            continue;
        }
        if (Ticker::millis() - t0 >= a.ms) {
            r.flags |= link::report_timed_out;
            break;
        }
    }
    return r;
}

/// Wait for one trigger frame, then transmit into the DUT's own frame
/// after a commanded delay: the collision the one-wire echo must catch.
link::Report run_collide(const link::Params& a) {
    link::Report r{};
    UsartConfig u{};
    u.route = link_route;
    u.baud = usart_baud_reg(SysClock::hz, a.cfg.rate ? a.cfg.rate : link::command_baud);
    u.loop_back = true;
    u.open_drain = true;
    if (!Link::init(u)) {
        r.flags |= link::report_cfg_failed;
        return r;
    }
    settle();
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < a.ms) {
        if (Link::rxc_flag()) {
            const UsartFrame f = Link::receive();
            account(r, f);
            delay_us_runtime(cycles_per_us(SysClock::hz), a.aux16);
            (void)Link::send(a.value, 200'000u);
            (void)Link::wait_line_idle();
            r.aux16 = a.value;
            return r;
        }
    }
    r.flags |= link::report_timed_out;
    return r;
}

// ---- the command handler --------------------------------------------------------

bool trace = false;

void handle(const link::Frame& f) {
    ++commands;
    engaged_until = Ticker::millis() + link::engage_ms;
    const Op op = f.op;
    if (trace) {
        print(console, "  [cmd op=", hex(link::byte_of(op)), " len=", f.len,
              " topo=", shared() ? "sh" : "fd", " proven=", proven ? 1 : 0,
              " standby=", standby_until != 0 ? 1 : 0, "]", crlf);
    }

    // STAND-OFF. On a SHARED line this peer sits on the DUT's own
    // loop-back, so while the DUT runs its single-board half the one
    // thing that must not happen is this board ANSWERING something. A
    // stand-off therefore does not release anything and does not stop
    // decoding: it just makes the peer mute to every command but the one
    // that ends it (`standby` with ms = 0). Muteness is the whole
    // requirement - a listener drives nothing.
    if (op == Op::standby) {
        const uint16_t ms = f.len >= link::params_size ? link::get_params(f.data).ms : 0;
        standby_until = ms ? Ticker::millis() + ms : 0;
        ack(op, f.sum, true);
        return;
    }
    if (standby_until != 0) {
        if (Ticker::millis() < standby_until) return;    // deaf AND mute
        standby_until = 0;
    }

    if (op == Op::ping) {
        ack(op, f.sum, true);
        return;
    }
    if (op == Op::ident) {
        ack(op, f.sum, true);
        link::Ident d{};
        auto board = board_id();
        for (uint8_t i = 0; i < 8 && i < board.size(); ++i) d.label[i] = board[i];
        d.xtal = crystal_ok ? 1 : 0;
        d.sanity = link::ident_sanity;
        d.version = firmware_version;
        uint8_t p[link::ident_size];
        link::put_ident(p, d);
        answer(Op::ident_data, p, link::ident_size);
        return;
    }
    if (op == Op::report) {
        ack(op, f.sum, true);
        uint8_t p[link::report_size];
        link::put_report(p, last_report);
        answer(Op::report_data, p, link::report_size);
        return;
    }

    if (f.len < link::params_size) {
        ack(op, f.sum, false);
        ++naks;
        return;
    }
    ack(op, f.sum, true);
    ack_ms = Ticker::millis();
    ++actions;

    const link::Params a = link::get_params(f.data);
    link::Report r{};
    const uint32_t started = Ticker::millis();

    // The ack has left the line (answer() waits for TXCIF): the link may
    // change now. The DUT waits link::settle_ms before doing the same,
    // so the peer is always ready first.
    const bool bitbanged = op == Op::bitbang || op == Op::glitch || op == Op::drive_rxd;
    const bool own_config = op == Op::onewire || op == Op::collide || op == Op::hold_pad;
    bool ok = true;
    if (!bitbanged && !own_config) ok = apply_cfg(a.cfg);

    if (!ok) {
        r.flags |= link::report_cfg_failed;
    } else {
        switch (op) {
            case Op::set_link: {
                settle();
                const uint32_t t0 = Ticker::millis();
                while (Ticker::millis() - t0 < a.ms) {
                    if (Link::rxc_flag()) { account(r, Link::receive()); }
                }
                r.flags |= link::report_timed_out;
                break;
            }
            case Op::echo: r = run_echo(a, false); break;
            case Op::sink: r = run_echo(a, true); break;
            case Op::send: r = run_send(a, false); break;
            case Op::blast: r = run_send(a, true); break;
            case Op::send_mpcm: r = run_send_mpcm(a, f.data + link::params_size); break;
            case Op::brk: r = run_break(a); break;
            case Op::autobaud_tx: r = run_autobaud_tx(a); break;
            case Op::bitbang: r = run_bitbang(a, LinePin::mask); break;
            case Op::glitch: r = run_glitch(a, LinePin::mask); break;
            // The DUT's TXD pad is reached through the peer's RXD pin on
            // the crossed wiring and through the peer's own TXD pin on a
            // shared line: either way this drives THE OTHER BOARD's TXD.
            case Op::drive_rxd:
                r = run_bitbang(a, shared() ? LinePin::mask : RxdPin::mask);
                break;
            case Op::onewire: r = run_onewire(a); break;
            case Op::collide: r = run_collide(a); break;
            case Op::hold_pad: r = run_hold_pad(a); break;
            default: r.flags |= link::report_cfg_failed; break;
        }
        r.flags |= link::report_ran;
    }

    const uint32_t took = Ticker::millis() - started;
    r.ms = took > 255u ? 255u : static_cast<uint8_t>(took);
    r.op = link::byte_of(op);
    last_report = r;
    engaged_until = Ticker::millis() + link::engage_ms;
    (void)command_mode();
}

// ---- the console ------------------------------------------------------------------

void help() {
    print(console, "usart_peer: ? help | i status | 0 command mode | 1 one-wire standby "
                  "| 2 wiring probe | 3 trace", crlf);
}

void status() {
    print(console, "  topology=", shared() ? "shared line (PE0-PE0)"
                                           : "full duplex (crossed pair)",
          proven ? " PROVEN" : " searching", crlf);
    print(console, "  link route=", static_cast<uint8_t>(Link::routed()),
          " BAUD=", Link::baud_reg(), " mode=", static_cast<uint8_t>(Link::mode()),
          one_wire_standby ? " (one-wire standby)" : "", crlf);
    print(console, "  commands=", commands, " actions=", actions, " naks=", naks,
          standby_until != 0 && Ticker::millis() < standby_until ? "  (STAND-OFF)" : "",
          crlf);
    print(console, "  last report: op=", hex(last_report.op), " count=", last_report.count,
          " sum=", hex(last_report.sum), " ferr=", last_report.ferr,
          " perr=", last_report.perr, " ovf=", last_report.ovf,
          " flags=", hex(last_report.flags), " aux=", last_report.aux16,
          " ms=", last_report.ms, crlf);
}

/// Wiring probe. A desk whose jumpers are missing, loose or straight
/// instead of crossed looks exactly like a dead protocol from inside the
/// protocol, so this asks the question the wires themselves answer:
/// PE0..PE3 are driven at four different rates (2, 4, 8, 16 Hz) for six
/// seconds and then listened to for six more, and the EDGE COUNT on a
/// pin names which pin of the other board it is tied to. Run it together
/// with the DUT's own probe (test_avr_serial command 'v'), which does
/// the two phases in the opposite order.
constexpr uint16_t probe_ms = 6000;
constexpr uint16_t probe_half_ms[4] = {250, 125, 62, 31};

/// The link's four pads as one nibble of its port.
constexpr uint8_t probe_mask = static_cast<uint8_t>(0x0Fu << link_pin0);

void probe_drive() {
    LINK_PORT.DIRSET = probe_mask;
    for (uint16_t t = 0; t < probe_ms; ++t) {
        uint8_t out = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if ((t / probe_half_ms[i]) & 1u) out = static_cast<uint8_t>(out | (1u << i));
        }
        LINK_PORT.OUT = static_cast<uint8_t>((LINK_PORT.OUT & static_cast<uint8_t>(~probe_mask)) |
                                             static_cast<uint8_t>(out << link_pin0));
        delay_us(clock, 1000);
    }
    LINK_PORT.DIRCLR = probe_mask;
}

void probe_listen(uint16_t* edges) {
    LINK_PORT.DIRCLR = probe_mask;
    for (uint8_t i = 0; i < 4; ++i) pinctrl_of(link_port, link_pin0 + i) |= PORT_PULLUPEN_bm;
    uint8_t prev = static_cast<uint8_t>((LINK_PORT.IN & probe_mask) >> link_pin0);
    for (uint16_t t = 0; t < probe_ms; ++t) {
        delay_us(clock, 1000);
        const uint8_t now = static_cast<uint8_t>((LINK_PORT.IN & probe_mask) >> link_pin0);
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

/// Which driven pin an edge count names, or -1 when the pin heard nothing.
int8_t probe_source(uint16_t edges) {
    if (edges < 8) return -1;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t want = probe_ms / probe_half_ms[i];
        if (edges * 4u >= want * 3u && edges * 3u <= want * 4u) return static_cast<int8_t>(i);
    }
    return -2;                                   // heard something, but not one driver
}

void wire_probe() {
    Link::release();
    print(console, "  driving PE0..PE3 at 2/4/8/16 Hz for 6 s, then listening 6 s", crlf);
    probe_drive();
    uint16_t edges[4] = {0, 0, 0, 0};
    probe_listen(edges);
    for (uint8_t i = 0; i < 4; ++i) {
        const int8_t src = probe_source(edges[i]);
        print(console, link_on_porte ? "  here PE" : "  here PC",
              static_cast<uint8_t>(i + link_pin0), ": ", edges[i], " edges -> ");
        if (src >= 0) print(console, "the DUT's PE", static_cast<uint8_t>(src), crlf);
        else if (src == -1) print(console, "nothing", crlf);
        else print(console, "several or noise", crlf);
    }
    (void)command_mode();
}

void one_wire_standby_mode() {
    UsartConfig u{};
    u.route = link_route;
    u.baud = usart_baud_reg(SysClock::hz, link::command_baud);
    u.loop_back = true;
    u.open_drain = true;
    u.tx = false;
    one_wire_standby = Link::init(u);
    print(console, one_wire_standby ? "  one-wire standby on PE0 (needs the PE0-PE0 jumper)"
                                    : "  one-wire config refused",
          crlf);
}

}  // namespace

ISR(USART2_RXC_vect) { (void)Console::rxc(); }
ISR(USART2_DRE_vect) { Console::dre(); }
ISR(RTC_PIT_vect) { Ticker::pit(); }

int main() {
    crystal_ok = SysClock::init();
    Console::init(clock, 460800);
    Ticker::init();
    Span::init(TcbClock::div1, SpanCarry{}, SpanSnap{});
    Span::reset();
    sei();

    auto board = board_id();
    if (board.empty()) board = "?";
    print(console, crlf, "usart_peer - USART instrument peer (board ", board,
          ", clk=", crystal_ok ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
          SysClock::hz == 24'000'000UL ? " 24 MHz, silicon rev " : " 20 MHz, silicon rev ",
          hex(SYSCFG.REVID), ", fw ", hex(firmware_version), ")", crlf);
    print(console, link_on_porte ? "link USART4 default: TXD PE0, RXD PE1, XCK PE2; command mode 8N1 @ "
                                 : "link USART1 ALT1: TXD PC4, RXD PC5, XCK PC6 (jumpered onto "
                                   "PE0..PE2); command mode 8N1 @ ",
          link::command_baud, crlf);
    print(console, "waiting for the DUT: the wiring (crossed pair or shared PE0 line) is "
                   "found by alternating", crlf);
    if (!crystal_ok) {
        print(console, SysClock::hz == 24'000'000UL
                           ? "WARNING: the 24 MHz crystal did NOT start - every rate on this "
                             "board comes from OSCHF"
                           : "WARNING: the 20 MHz crystal did NOT start - every rate on this "
                             "board comes from OSCHF", crlf);
    }
    (void)command_mode();
    last_frame_ms = Ticker::millis();
    last_flip_ms = last_frame_ms;
    help();
    print(console, "> ");

    for (;;) {
        uint8_t c;
        if (Console::read_byte(c)) {
            if (c != '\r' && c != '\n') {
                print(console, static_cast<char>(c), crlf);
                if (c == '?') help();
                else if (c == 'i') status();
                else if (c == '0') {
                    // The manual way back: forget the topology, drop any
                    // stand-off, and start looking again from scratch.
                    proven = false;
                    engaged_until = 0;
                    standby_until = 0;
                    one_wire_standby = false;
                    decoder.reset();
                    (void)command_mode();
                    last_flip_ms = Ticker::millis();
                    print(console, "  command mode, discovery restarted", crlf);
                }
                else if (c == '1') one_wire_standby_mode();
                else if (c == '2') wire_probe();
                else if (c == '3') { trace = !trace; print(console, trace ? "  trace on" : "  trace off", crlf); }
                else print(console, "? for help", crlf);
                print(console, "> ");
            }
        }
        if (one_wire_standby) continue;      // the DUT owns the line now

        const uint32_t now = Ticker::millis();
        if (standby_until != 0 && now >= standby_until) standby_until = 0;

        // RENDEZVOUS, and RE-rendezvous. A topology is believed only
        // while the command channel keeps proving it: once it has been
        // silent for link::rediscover_ms the peer stops believing and
        // goes back to alternating the two wirings until a frame decodes
        // again. That is what lets a desk be re-jumpered under two
        // running firmwares. A stand-off is the one silence that is
        // expected, so it suspends all of this - flipping topology under
        // a DUT that asked for quiet is exactly what the stand-off is
        // there to prevent.
        if (standby_until == 0) {
            if (proven && now - last_frame_ms > link::rediscover_ms) {
                proven = false;
                last_flip_ms = now;
                (void)command_mode();    // stop driving: the wiring is unknown again
            }
            if (!proven && now - last_flip_ms > link::rendezvous_ms) {
                topo = topo == link::Topology::full_duplex ? link::Topology::shared
                                                           : link::Topology::full_duplex;
                (void)command_mode();
                last_flip_ms = now;
            }
        }
        // A frame that stops half way (a desync, a reconfiguration in the
        // middle of it) must not eat the next one: a quiet line for longer
        // than any inter-byte gap resets the reassembly. This is the other
        // half of the recovery guarantee.
        if (decoder.partial() && Ticker::millis() - last_byte_ms > 50u) {
            decoder.reset();
        }
        if (Link::rxc_flag()) {
            const UsartFrame f = Link::receive();
            last_byte_ms = Ticker::millis();
            if (!f.clean()) {
                decoder.reset();
                continue;
            }
            switch (decoder.feed(static_cast<uint8_t>(f.data))) {
                case link::Decoder::Result::frame:
                    proven = true;
                    handle(decoder.frame());
                    last_byte_ms = Ticker::millis();
                    last_frame_ms = last_byte_ms;
                    break;
                case link::Decoder::Result::bad_checksum:
                    // Only while engaged: noise, or the far board's own
                    // single-wire traffic, is never answered.
                    if (engaged()) {
                        ack(decoder.pending_op(), decoder.frame().sum, false);
                        ++naks;
                    }
                    break;
                default: break;
            }
        }
    }
}
