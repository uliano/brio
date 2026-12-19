// test_vx03_i2c - the reference bench suite for the I2C chapter of the
// CH32V203 and the CH32V303: ch32vx03/i2c.hpp over RM ch. 19, the host
// engine under its two vectors, the client half addressed by a real
// controller, the DMA engines, and util/i2c_bus.hpp's arbiter with not
// one line changed - every letter on I2C1, and every far end a second
// chip running `twi_peer`. I2C2 reaches no wire on the desk this suite is
// written for (its pads carry a serial link there): its block is
// compiled in the stratum's fixture and declared in docs/ch32vx03/i2c.md.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE CLOCK IS 96 MHz AND THAT IS THE CHAPTER'S DOING. CTLR2.FREQ
// states PB1 in whole megahertz and RM 19.12.2 confines the field to
// 4..60 MHz, so the 72 MHz PB1 reaches at the top of this tree has no
// legal timing at all: a program with an I2C keeps HCLK at or below 120
// MHz. 96 MHz gives PB1 = 48 MHz (CCR 240 and 40, exactly 100 and 400
// kHz) and TIM4 = 96 MHz, which is the ruler below.
//
// WHAT IT MEASURES WITH. Two instruments, and neither is a scope:
//
//  - TIM4's CHANNEL 1 IS SCL'S OWN PAD. PB6 is I2C1's clock line and
//    TIM4_CH1 on its default column at once, and a pad driven by one
//    peripheral still reaches another's input on this family (the SPI
//    chapter's finding). In PWM input mode the channel pair measures
//    the PERIOD and the HIGH TIME of every SCL cycle with no wire; in
//    external clock mode 1 the same channel COUNTS SCL edges, which is
//    what prices an unstick().
//
//  - A PEER BOARD running `twi_peer` (a board of the other series of
//    this stratum, the desk partner - the CH32V303 of a CH32V203 and the
//    other way round - or a board of another family; the peer's ident
//    says which), commanded IN BAND over the bus under test through
//    avrxt/src/apps/twi_link.hpp, included by relative path: one source
//    of truth for the wire format on every architecture. Three wires,
//    both boards at 3.3 V:
//
//      PB6 (SCL)  <->  the peer's SCL
//      PB7 (SDA)  <->  the peer's SDA
//      GND        <->  GND
//
//    THE PULL-UPS ARE NOT THIS BOARD'S. An open-drain pad has no pull
//    in any output mode on this family (the pin chapter), so nothing
//    here holds the bus up - and nothing on a CH32 peer does either,
//    for the same reason: the wire wants resistors (the desk's pair
//    carries a 2.2 kOhm pair, docs/boards/), and letter a measures what
//    they are worth in nanoseconds of rise. The peer's command-mode
//    client answers ONE address (0x6B) with no general call and no
//    second address, which is why every wireless letter can run with it
//    attached.
//
//    Every peer letter asks first, and FAILS - "no peer answered on the
//    I2C wires" - when nothing holds the wire up or three command
//    retries go unanswered: a suite that hangs on an absent instrument,
//    or passes over it, is worse than one that says so.
//
// THE PADS. PB6 and PB7. NEVER TOUCHED: PA9/PA10 (the
// console), PA13/PA14 (the debug port), PA11/PA12 (the USB pads),
// PC14/PC15 and the crystal's pins, PB10..PB15 (the pair's serial and SPI
// links on the CH32V203C8 and the CH32V303CB, the SPI2-SPI3 jumpers on the
// CH32V303VC), the rest
// of PA0..PA8 - and PB2, the LED, left undriven, as in every suite of this
// target.
//
// What is exercised, letter by letter:
//   a  THE BLOCK AND THE ARITHMETIC: the reset values, the three
//      timing registers at both speeds and both duties, the enable
//      protection measured, the wire's RISE TIME from the pad, and SCL
//      itself measured by the capture while the host probes - TIM4's
//      clock read against the core's counter first, since the timer runs
//      on PB1 with the divisor - and judged against the rate asked
//   b  THE HOST WITH NO ANSWER: an absent address as i2c_nack_addr,
//      the peer's command address as i2c_ok, BUSY before and after,
//      then the STUCK BUS the peer makes and unstick() with its clocks
//      counted by the timer
//   c  THE PEER: the twi_link command channel, ident, ten round trips
//   d  the tenure shapes against the peer, the four receive
//      procedures, the counted serve ending with the wire at rest after
//      the read that moved its count, 0x7A and the general call refused
//      inside start() with nothing on the wire, the repeated START counted
//      at the far end
//   e  the vocabulary on the wire (nack_addr from a deaf client,
//      nack_data at a commanded byte) and commanded stretching priced
//   f  the speeds against a second chip, each timed on the wire and
//      judged against the rate asked
//   g  THE DMA ENGINES on channels 6 and 7, every request naming its
//      engine: the shapes on the engines (a read of one among them), the
//      shortest halves on them and a long tenure under `interrupt`, each
//      channel's vector entries and its count against a sentinel saying
//      which ran; on the CH32V303 a half the engine refuses (a span of
//      flash across 64 KB) finished by the event vector;
//      `dma` on the plain host refused inside start(); a NACK on the
//      address and on a byte under `dma`
//   h  THE KERNEL: I2cBus over I2cHost, the NACK in its place, the
//      rejection, both votes, a wedge the peer holds and the per-bus
//      timeout that answers it
//   i  ARBITRATION in both directions (the losing one again through the
//      DMA host under `dma`), and THIS BOARD AS THE CLIENT
//      of the peer's own controller
//   j  the flags, both vectors, the client's addresses and the PE
//      cycle that drops an unclocked byte, ACK as the program left it
//   k  a ten-second stress with the error counters at both ends
//   l  THIS BOARD'S TARGET under the peer's controller: its second
//      address written to, a general call commanded of that controller
//      refused there, and THE TARGET AS A
//      TRANSMITTER - the peer's host reading one, two, three, four and
//      eight bytes, twice each, and every byte the shifter asked for
//      beyond the closing NACK dropped by flush()
//   n  A FAR TARGET STUCK MID-BYTE: the peer's target serving zeros, left
//      holding SDA low by this host taken off the bus through its reset
//      line, and unstick()'s clocks counted on the pad by the timer
//   o  THE REFUSED LAST BYTE: the peer's target refusing the last written
//      byte of a write-then-read (one to four written, two read) - the
//      NACK arriving with the repeated START already requested - through
//      the pump and the engines, at 100 and 400 kHz, the core at 96, 48
//      and 8 MHz (the console and the tick re-made at each, and back at
//      96): the status, the controller two milliseconds on (START, STOP,
//      MSL), the next tenure on the same host, the far end's own word that
//      it refused; each count also acknowledged whole, the control; and at
//      each core a write of sixteen through the pump and the engines timed
//      on the core's counter against the rate CCR makes, PB1 another rate
//      at each
//   q  A CHANNEL THAT DOES NOT SERVE, staged by a request held on it by a
//      peripheral gated without its reset (TIM3's on channel 6, USART2's
//      on 7): a DMA write and a DMA read with the event vector entered for
//      the START and the address alone, the far target short of the write's
//      block, each tenure answered by the caller's
//      bound and recover(); each again with the request let go by the
//      holder's reset line, whole
//   p  COMMIT(): the host initialized once at 96 MHz and carried by a
//      DynamicClock's round to 48, to 8 and back to 96 MHz - at each rate
//      CKCFGR and FREQ read against the timing solved for the new PB1, and a
//      write of 16 at 100 and 400 kHz taken whole by the far target, never
//      above the rate CCR makes
//   m  THIS BOARD'S TARGET ACROSS A CLOCK ROUND, listed in a DynamicClock of
//      96 and 8 MHz (PB1 48 and 8) and never armed again: told
//      acknowledge(false), carried to 8 MHz and back, and the peer's
//      controller still refused, as with no round; with ACK on, FREQ read back
//      at each rate and the peer's write taken whole at 8 MHz and after the
//      round back; and a STOPF left unread across both rounds, still standing
//   1  FLUSH() KEEPS THE ACK THE PROGRAM SET: the peer's controller reading this
//      board's target twice back to back, ACK lowered at the first read's address
//      and flush() at its closing NACK - the PE cycle run - then the peer's second
//      address refused; and the same with ACK raised after the flush, the second
//      read answered and exact
//   s  THE SAME OWNER OVER THE REQUEST ITS RELEASE LEFT STANDING
//      (docs/design/dma.md's release contract): I2C1's DMA read abandoned
//      with RxNE standing under DMAEN and the host released, then the same
//      host initialized again and a DMA read of sixteen from the same serve
//      judged in step, channel 7's count at zero
// and by name only, not in z, against the peer:
//   t  THE TWO BOUNDS OF start() AGAINST THEIR NAMES: bus_free_us with SCL held
//      and over an idle wire, stop_drain_us run out by a client holding the
//      clock, both speeds, start() answering i2c_timeout, raw and through the
//      arbiter with a per-bus timeout and with none, the next request on the wire
//      behind it; and both bounds with the STK stopped, a count of polls
//   w  A REQUEST INTO A TENURE ANOTHER CONTROLLER IS CLOCKING: the peer's long
//      write, the post's moment swept, both speeds, this board's block at 100
//      kHz and again at 400 (its window a completed 400 kHz probe): no reset
//      taken, the other controller's tenure whole at 100 and 400 kHz and not
//      ended in i2c_bus_error at 20
//   v  THE REMEDIES UNDER A HELD CLOCK: letter t's 45 ms hold, and into it
//      unstick() - i2c_unstick_clock_held in its one half bit, the standing STOP
//      out at the hold's end - and release() - stop_drain_us and no
//      longer, the block disabled anyway, no STOP condition on the wire while the
//      hold ends, the host back after its next init()
//   r  THE LATE REPEATED START: a write of one to four bytes and a
//      one-byte read with the repeated START requested AFTER BTF, the
//      order the engine does not use, driven through the resource by
//      hand - once as soon as BTF is seen and once with SCL held 20 us
//      past it - and the engine's own order beside each as the control;
//      the peer's tally says how many of the written bytes its target
//      received. It names a target as losing the last byte or not and
//      judges neither answer: it passes when the peer answered
//   y  THE ENGINES' CHANNELS STARVED: a memory-to-memory block at very_high above
//      them, up before the START, caught at the third byte and on a read's second-
//      last byte, writes and reads: the status, the far end's count, the next read's
//      bytes, the event vector's entries; and a write's completion served behind its
//      last byte with that byte refused ahead of a read, and with the target
//      stretching it past the STOP poll's bound (i2c_dma_fault)
// and in this board's set, no peer needed:
//   u  THE BUS ERROR, staged: a write to an address nobody answers, through the
//      plain host and the DMA host, and this board's own SDA pad pulled low
//      across the address's ninth clock and let go while SCL is still high - a
//      STOP where none belongs, which RM 19.5.1 calls a bus error (BERR), with
//      no NACK and no lost arbitration beside it: the status, the error
//      vector's entry, the controller two milliseconds on (START, STOP, MSL,
//      BUSY, both lines high), the next tenure on the same host
//
// With the peer attached `x` outlasts `brio run`'s default 60 s (the
// peer's command windows are hundreds of milliseconds each): pass
// `--timeout 400`.
//
// THE 32 KB TIER CANNOT HOLD THIS CHAPTER WHOLE. Built for the
// CH32V203C6 (the family's small-part link guard) the whole suite is
// some seven kilobytes over that part's flash, and the letters' prose
// is not for shortening: the chapter's own surface - two speeds with
// two duty shapes, four receive procedures, two DMA engines, the
// arbiter, both roles and the arbitration - is simply bigger than the
// tier. So the four 32 KB parts build it as one image per GROUP of
// letters (the groups line below; design/overview.md, "A suite's image
// fits the family's smallest chip"). The CH32V203C8 builds six images of
// its own (the groups.v203c8 line); the CH32V303 builds one. On the 32 KB
// parts i and j share an image and k and r another: the second set's run
// and its proof did not fit beside all four.
//
// THE TWO KEYS (util/testbench.hpp, "A second set"): `z` runs the letters
// of this board alone, a, j and u, whatever image the far board runs; `x` runs
// every other letter but r, which runs by name, with that board on
// `twi_peer`. Each letter of `x` proves its peer first - the pull-ups read
// high, then a ping twi_peer alone acknowledges with an ack frame
// (link_peer()) - and fails on "no peer answered" without it. An image of
// one letter (m, o, p, t, v, w and y on the 32 KB parts, m, p and y on the CH32V203C8) names no
// `x`: its letter runs by name and opens with its own need_peer(), which
// fails the same way without the peer, and its `z` says it runs nothing.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = ab,cd,ef,g,h,ij,kr,ln1,o,p,qs,t,w,y,u,v,m
// build: groups.v203c8 = abcdefgh,ijklnru1,oqstvw,y,p,m
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>
#include <variant>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/i2c.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/i2c_bus.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: pure encoding, not one
// register, and every architecture on this link compiles the same file.
#include "../../../avrxt/src/apps/twi_link.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
using SysClock = Clock<ClockSource::pll, 96'000'000>;
constexpr SysClock clock;

using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;

/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("bcdefghiklmnopyqstvw1", 'x');
/// The table's size: a group image holds its own keys (the default), the whole
/// suite its 25 letters, one more than the default's 24.
constexpr uint8_t letters_max = brio::test_letters == nullptr ? 25 : brio::test_letters_default_max();
TwoKeyTestBench<Serial, second_key, letters_max> bench;

/// The ruler of the letters' waits and spans (util/test_wait.hpp): the
/// core's cycle count through the ticker, at this suite's 96 MHz. Letter
/// o alone moves the core to 48 and 8 MHz, so the helpers it shares with
/// the other letters - the console's drain, the waits of a tenure, the
/// settling spans - wait on the kernel tick, which the ticker keeps a
/// millisecond at every core it is initialized for.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

using H = I2c<1>;
using Host = I2cHost<1>;
using DmaHost = I2cHost<1, i2c_default_pins<1>, DmaTxEngine<1, 6>, DmaRxEngine<1, 7>>;
using Client = I2cClient<1>;

/// THE ENGINE A REQUEST NAMES, per host: the DMA host's requests ask for
/// its engines by name - every data half on a channel, at any length -
/// and the plain host's take the default, its event vector. A letter that
/// means the other names it itself.
template <typename HostT>
constexpr I2cEngine engine_of = HostT::has_dma ? I2cEngine::dma : I2cEngine::interrupt;
using SclPin = Pin<'B', 6>;
using SdaPin = Pin<'B', 7>;

/// The ruler on SCL's own pad.
using Meter = Tim<4>;
using SclMeter = TimPeriodMeter<Meter>;

/// An address nobody on this bus answers.
constexpr uint8_t nobody_addr = 0x23;

/// A tenure that never answered: the suite's own word, not a wire code.
constexpr uint8_t no_answer = 200;

/// WHO IS HOLDING THE CLOCK, asked of a stalled tenure. THE RCC RESET
/// AND NOT PE: clearing PE does not let a stretching machine's pads go
/// on this silicon (measured - a master parked at SB kept SCL down with
/// PE clear), while the block's reset line provably does, so a level
/// that survives the reset is the far end's. The peripheral is left in
/// pieces; every stall path recovers it in the next breath.
bool clock_held_by_the_far_end() {
    if (SclPin::read()) {
        return false;
    }
    H::reset();
    (void)delay_us(clock, 20);
    return !SclPin::read();
}

/// How many distinct samples a stalled tenure's trail keeps.
constexpr uint8_t trail_len = 8;

volatile bool host_done = false;
volatile bool dma_host_live = false;
volatile bool bus_ao_live = false;
/// The arbiter with no per-bus timeout, letter t's, owns the host's completions.
volatile bool bus_ao_untimed = false;
volatile bool client_live = false;
volatile uint32_t host_isr_entries = 0;
volatile uint32_t error_isr_entries = 0;
/// The DMA host's channel vectors entered, each: what says a block ran on
/// that engine (letter g).
volatile uint32_t ch6_entries = 0;
volatile uint32_t ch7_entries = 0;
/// The host's storm budget: a vector that fires this many times inside
/// one tenure is silenced and the fact reported.
constexpr uint32_t host_isr_budget = 60'000;
volatile bool host_stormed = false;
volatile uint32_t storms = 0;
volatile uint16_t storm_s1 = 0;
volatile uint16_t storm_s2 = 0;

/// Letter w's client half is up: the event vector serves it, ahead of the host.
volatile bool live_client = false;
/// Letter w: whether this host has a request in hand (its window's probe, or the
/// request posted into the foreign tenure). While it has none, the client half's
/// entries end in the client's own code: the host's isr() in its idle phase puts the
/// event and buffer enables down, which would silence the client half after its
/// first entry and leave its block stretching SCL behind the next byte. start()
/// answers a refusal by going back to that phase, some reads before the letter can
/// take this flag down, and a byte of 400 kHz lands there in a few rounds of a
/// hundred: the handler asks the host's own busy() beside it.
volatile bool live_host = false;
volatile uint16_t live_count = 0;
volatile uint16_t live_sum = 0;
uint8_t tx_buf[64];
uint8_t rx_buf[64];

/// A fixed span of at least `ms` milliseconds on the kernel tick: right
/// at every core letter o visits. Kept as a name because sixty call sites
/// read better with it than with the verb it wraps.
void settle_ms(uint32_t ms) {
    (void)brio::wait_ticks<P>([] { return false; }, ms);   // a fixed span: never true
}

/// Every queued byte of the console off the wire (tx_idle() covers the
/// shift register), bounded at 200 ms on the kernel tick - right at
/// every core letter o visits.
void console_drain() {
    (void)brio::wait_ticks<P>([] { return Serial::tx_idle(); },
                              200u);   // a wedged console shows as missing lines
}

/// The bound on one tenure waited out by host_tenure() or dma_tenure():
/// the longest this suite starts through them is a 64-byte transfer at
/// 100 kHz (5.8 ms) or eight bytes under the far target's commanded 2 ms
/// hold a byte (some 20 ms); 500 ms on the kernel tick is that with a
/// factor of twenty-five, and right at every core.
constexpr uint32_t tenure_bound_ms = 500u;

// ---------------------------------------------------------------------------
// The host, waited out
// ---------------------------------------------------------------------------

/// Put the plain host back where a letter can use it.
void host_ready() {
    dma_host_live = false;
    bus_ao_live = false;
    client_live = false;
    (void)Host::init(clock);
    if (H::busy()) {
        (void)Host::unstick();
        (void)Host::recover();
    }
}

/// One tenure through the TASK, waited out. Returns the status.
uint8_t host_tenure(uint8_t addr, const uint8_t* tx, uint8_t tx_len, uint8_t* rx,
                    uint8_t rx_len, I2cSpeed speed) {
    Host::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rx_len;
    r.speed = speed;
    host_done = false;
    host_isr_entries = 0;
    host_stormed = false;
    if (Host::start(r)) {
        return Host::status();
    }
    // A STALL IS A REPORT, and what a wedged tenure needs is not one
    // snapshot but its TRAJECTORY: the status word with the two lines
    // beside it, sampled through the wait and kept whenever it changes.
    uint16_t trail[trail_len] = {};
    uint8_t trail_n = 0;
    uint16_t last_sample = 0xFFFF;
    const bool done = brio::wait_ticks<P>(
        [&] {
            const uint16_t sample = static_cast<uint16_t>(
                (H::status1() & 0x1FFFu) | (SclPin::read() ? 0x8000u : 0u) |
                (SdaPin::read() ? 0x4000u : 0u));
            if (sample != last_sample) {
                last_sample = sample;
                trail[trail_n % trail_len] = sample;
                ++trail_n;
            }
            return host_done;
        },
        tenure_bound_ms);
    if (!done) {
        print(serial, "    STALL: STAR1=", hex(H::status1()), " STAR2=", hex(H::status2()),
              " CTLR1=", hex(H::regs().CTLR1), " CTLR2=", hex(H::regs().CTLR2), " SCL=",
              SclPin::read() ? "high" : "LOW", " SDA=", SdaPin::read() ? "high" : "LOW",
              " ev entries ", host_isr_entries, " er ", error_isr_entries,
              host_stormed ? " STORMED" : "", "; storms so far ", storms, crlf);
        print(serial, "      the clock, with this peripheral held in its reset: ",
              clock_held_by_the_far_end() ? "STILL LOW - the far end holds it"
                                          : "free - it was this end's",
              crlf);
        print(serial, "      the wait's LAST samples (bit 15 = SCL, bit 14 = SDA, the rest "
                      "STAR1), ", trail_n, " changes in all:");
        const uint8_t first = trail_n > trail_len ? static_cast<uint8_t>(trail_n % trail_len)
                                                  : uint8_t{0};
        const uint8_t count = trail_n > trail_len ? trail_len : trail_n;
        for (uint8_t i = 0; i < count; ++i) {
            print(serial, " ", hex(trail[(first + i) % trail_len]));
        }
        print(serial, crlf);
        (void)Host::recover();
        return no_answer;
    }
    return Host::status();
}

/// The same through the DMA host, on the engine named (its engines unless
/// the caller says otherwise).
uint8_t dma_tenure(uint8_t addr, const uint8_t* tx, uint8_t tx_len, uint8_t* rx,
                   uint8_t rx_len, I2cSpeed speed, I2cEngine engine = I2cEngine::dma) {
    DmaHost::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rx_len;
    r.speed = speed;
    r.engine = engine;
    host_done = false;
    host_isr_entries = 0;
    if (DmaHost::start(r)) {
        return DmaHost::status();
    }
    if (!brio::wait_ticks<P>([] { return host_done; }, tenure_bound_ms)) {
        print(serial, "    STALL (dma): STAR1=", hex(H::status1()), " STAR2=",
              hex(H::status2()), " CTLR2=", hex(H::regs().CTLR2), " SCL=",
              SclPin::read() ? "high" : "LOW", " SDA=", SdaPin::read() ? "high" : "LOW",
              " ch6 flags=", hex(DmaChannel<1, 6>::flags()), " ch7 flags=",
              hex(DmaChannel<1, 7>::flags()), " ch7 ", DmaChannel<1, 7>::enabled() ? "on" : "OFF",
              " with ", DmaChannel<1, 7>::remaining(), " left; ev entries ", host_isr_entries,
              crlf);
        print(serial, "      the clock, with this peripheral held in its reset: ",
              clock_held_by_the_far_end() ? "STILL LOW - the far end holds it"
                                          : "free - it was this end's",
              crlf);
        (void)DmaHost::recover();
        return no_answer;
    }
    return DmaHost::status();
}

// ---------------------------------------------------------------------------
// The wire itself
// ---------------------------------------------------------------------------

/// Both lines read high with nothing driving: somebody holds the bus up.
bool wire_pulled_up() {
    SclPin::P::clock_on();   // a read through a shut gate answers zero
    SdaPin::P::clock_on();
    return SclPin::read() && SdaPin::read();
}

/// THE WIRE'S RISE TIME, in HCLK cycles: the pad pulled low as an
/// open-drain output for a while, released as a floating input, and the
/// cycles until it reads high counted on the ruler - the pull-up's
/// strength against the wire's capacitance, which a meter at rest cannot
/// tell (a 40 kOhm pull reads 3.3 V too, and misses a 400 kHz bit). The
/// reading is late by at most one turn of the poll (one pad read and one
/// ruler read). 0xFFFF = never rose within 500 us. Up to three tries, for
/// one no kernel tick landed in; `quiet` says whether one did (the
/// console is the caller's to drain first).
template <class Pad>
uint32_t rise_cycles(bool& quiet) {
    uint32_t cycles = 0xFFFFu;
    quiet = false;
    for (uint8_t t = 0; t < 3u && !quiet; ++t) {
        Pad::output(false, PinDrive::open_drain);
        (void)delay_us(clock, 20);
        const TickWitness<P> witness;
        Pad::input(PinPull::none);
        const auto took = brio::cycles_until<Ruler>([] { return Pad::read(); }, 500u);
        quiet = witness.quiet();
        Pad::release();
        cycles = took && *took < 0xFFFFu ? *took : 0xFFFFu;
    }
    return cycles;
}

/// Nanoseconds from HCLK cycles, rounded.
uint32_t cycles_to_ns(uint32_t cycles) {
    return (cycles * 1000UL + (SysClock::hz / 1'000'000UL) / 2u) / (SysClock::hz / 1'000'000UL);
}

/// TIM4 in PWM INPUT MODE on PB6: channel 1 captures the rising edges
/// (the period) and channel 2 the falling ones (the high time), the
/// counter reset on every rising edge. The pad stays the I2C's.
bool meter_arm() {
    Meter::init();
    return Meter::remap(0) && SclMeter::setup(0, 0, false);
}

/// The same channel as an EDGE COUNTER: external clock mode 1 on TI1,
/// so the count IS the number of SCL rising edges.
bool edges_arm() {
    Meter::init();
    if (!Meter::remap(0) || !Meter::configure({.prescaler = 0, .period = 0xFFFF})) {
        return false;
    }
    if (!Meter::capture_channel(0, {.select = TimChannelSelect::direct,
                                    .polarity = TimCapturePolarity::rising,
                                    .prescaler = TimCapturePrescaler::every,
                                    .filter = 0,
                                    .enable = true})) {
        return false;
    }
    if (!Meter::slave({.mode = TimSlaveMode::external_clock1, .trigger = TimTrigger::ti1})) {
        return false;
    }
    Meter::set_count(0);
    Meter::enable(true);
    return true;
}

void meter_off() { Meter::enable(false); }

/// Nanoseconds from TIM4 ticks (the timer counts at timclk1_hz).
uint32_t ticks_to_ns(uint32_t ticks) {
    return (ticks * 1000UL) / (SysClock::timclk1_hz / 1'000'000UL);
}

// ---------------------------------------------------------------------------
// The rate on the wire
// ---------------------------------------------------------------------------

/// TIM4'S OWN CLOCK ON THE CORE'S COUNTER. TIM4 counts a clock of PB1, the
/// bus whose rate the I2C's FREQ and CCR divide, so an SCL period read in
/// its ticks cannot tell a wrong PB1 - the period and the ruler would move
/// together. The STK counts HCLK: TIM4 free-running at a hundredth of its
/// clock for 20 ms of HCLK is the clock the ticks are read against - the
/// window's overshoot one turn of the loop, some ten cycles of 1.9 million.
uint32_t meter_clock_hz() {
    Meter::init();
    (void)Meter::configure({.prescaler = 99, .period = 0xFFFF});
    Meter::set_count(0);
    Meter::enable(true);
    brio::spin_us<Ruler>(20'000u);
    const uint32_t n = Meter::count();
    Meter::enable(false);
    Meter::release();
    return n * 100u * 50u;
}

/// The rate a speed ASKS for: 100 or 400 kHz, whatever CCR rounds it to.
constexpr uint32_t asked_hz(I2cSpeed speed) {
    return speed == I2cSpeed::standard_100k ? 100'000u : 400'000u;
}

/// SCL's mean rate over a tenure of `periods` SCL periods that took
/// `cycles` of a core at `core_hz`, in thousandths of the rate asked: the
/// START, the STOP and every clock either end stretched are inside it, so
/// it reads low by them and never high. Every core here is a whole number
/// of SCL periods at both rates, so the arithmetic stays in 32 bits.
uint32_t scl_permille(uint32_t cycles, uint32_t periods, I2cSpeed speed, uint32_t core_hz) {
    if (cycles == 0u) {
        return 0;
    }
    return periods * (core_hz / asked_hz(speed)) * 1000u / cycles;
}

/// The verdict on one SCL period captured by TIM4 (`period` in ticks of
/// `tim_hz`, the rate meter_clock_hz() read on the core's counter): THE
/// RATE NEVER ABOVE THE ONE ASKED. Derived, in three facts:
///  - TIM4 counts the tree's clock: meter_clock_hz() counts 20 ms at a
///    hundredth of it, so a right PB1 reads within one count, 5000 Hz, of
///    timclk1_hz (the window's two ends each fall between counts; its
///    overshoot, one poll turn, is under a thousandth of a count).
///  - The controller's period is CCR's arithmetic, a whole number of PB1
///    cycles, and TIM4 runs on the same PLL at twice PB1: in its ticks the
///    period is timclk1_hz / scl_hz(), 960, 240 or 250, and nothing on
///    the wire makes it shorter (a rise or a stretch only lengthens it).
///    The capture reads that period LESS ONE TICK, plus or minus one where
///    the analog rise crosses its threshold beside a tick boundary: every
///    rung of letters a and f read 959, 239 and 249 (958 and 238 in a few
///    runs), on both chips - a measurement of the instrument, so two ticks
///    short is the reading's floor.
///  - scl_hz(), CCR's own rate, is never above the rate asked.
/// The slow side is printed and not judged: a period longer than the
/// arithmetic is the controller waiting for SCL to be sensed high, or a
/// far target stretching it, and no written figure bounds either.
bool scl_ceiling_ok(uint32_t period, uint32_t tim_hz, I2cSpeed speed) {
    const uint32_t tree_hz = SysClock::timclk1_hz;
    const bool tim_right = tim_hz + 5000u >= tree_hz && tim_hz <= tree_hz + 5000u;
    const uint32_t arith = tree_hz / Host::scl_hz(speed);
    return tim_right && period != 0u && period + 2u >= arith &&
           Host::scl_hz(speed) <= asked_hz(speed);
}

/// The captured period's excess over CCR's arithmetic, in TIM4 ticks
/// (negative: the capture's tick short, above), for the print.
int32_t scl_excess_ticks(uint32_t period, I2cSpeed speed) {
    return static_cast<int32_t>(period) -
           static_cast<int32_t>(SysClock::timclk1_hz / Host::scl_hz(speed));
}

// ===========================================================================
// The peer's command channel (twi_link)
// ===========================================================================

using twilink::Op;

constexpr I2cSpeed link_speed = I2cSpeed::standard_100k;

uint8_t frame_buf[twilink::max_payload + 4];
uint8_t resp_buf[twilink::response_bytes];
twilink::Decoder dec;
bool link_quiet = false;

void link_ready() { host_ready(); }

bool send_frame(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame_buf) {
                frame_buf[n++] = b;
            }
        },
        op, p, len);
    return host_tenure(twilink::command_addr, frame_buf, n, nullptr, 0, link_speed) == i2c_ok;
}

bool recv_frame(twilink::Frame& out) {
    dec.reset();
    for (uint8_t i = 0; i < twilink::response_bytes; ++i) {
        resp_buf[i] = 0;
    }
    if (host_tenure(twilink::command_addr, nullptr, 0, resp_buf, twilink::response_bytes,
                    link_speed) != i2c_ok) {
        return false;
    }
    for (uint8_t i = 0; i < twilink::response_bytes; ++i) {
        if (dec.feed(resp_buf[i]) == twilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

bool command_once(Op op, const uint8_t* p, uint8_t len) {
    if (!send_frame(op, p, len)) {
        return false;
    }
    settle_ms(2);
    twilink::Frame f;
    if (!recv_frame(f)) {
        return false;
    }
    return f.op == Op::ack && f.len == 2 && f.data[0] == twilink::byte_of(op);
}

const uint8_t no_payload[1] = {0};

/// Three attempts with the peer's own recovery bound between them.
bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len)) {
            settle_ms(twilink::arm_ms);
            return true;
        }
        link_ready();
        settle_ms(400);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(twilink::byte_of(op)),
              ": the peer board must be running `twi_peer`; check the two SCL/SDA wires, "
              "the pull-ups and the GND.",
              crlf);
    }
    return false;
}

bool query(Op op, twilink::Frame& data) {
    if (!command(op)) {
        return false;
    }
    settle_ms(2);
    return recv_frame(data);
}

bool peer_report(twilink::Report& r) {
    for (uint8_t k = 0; k < 4; ++k) {
        twilink::Frame f;
        if (query(Op::report, f) && f.op == Op::report_data && f.len == twilink::report_size) {
            r = twilink::get_report(f.data);
            return true;
        }
        settle_ms(60);
    }
    return false;
}

bool peer_act(Op op, const twilink::Params& a) {
    uint8_t p[twilink::params_size];
    twilink::put_params(p, a);
    return command(op, p, twilink::params_size);
}

bool ensure_link() {
    link_quiet = true;
    link_ready();
    for (uint8_t k = 0; k < 3; ++k) {
        if (command(Op::ping)) {
            link_quiet = false;
            return true;
        }
    }
    link_quiet = false;
    print(serial,
          "  THE PEER DID NOT ANSWER. The peer board must be running `twi_peer`; its "
          "console '0' forces the command-mode client back. Check the two wires in this "
          "file's header.",
          crlf);
    return false;
}

/// The second set's peer proof (util/testbench.hpp, "The peer proved
/// first"): the wire's pull-ups first - lines that read low with nothing
/// driving hold no bus to ping, and a ping into them is not tried - then a
/// ping on the command address, which twi_peer alone acknowledges with an
/// ack frame (no pulled-up bus, no dark board and no other device produces
/// one). Quiet - lines read low print nothing, the proof's verdict names
/// the wire; no verdict.
bool link_peer() { return wire_pulled_up() && ensure_link(); }

/// The wire the peer proof names.
constexpr char peer_wire[] = "the I2C wires (twi_peer)";

/// Every two-board letter asks first, wherever it runs (by name, or under
/// the second key after the bench's own proof): the peer proof again, and
/// a peer that does not answer is a failing verdict - "no peer answered on
/// <wire>" (util/testbench.hpp's peer()) - never a skip.
bool need_peer() { return bench.peer(link_peer, peer_wire, false); }

// ===========================================================================
// a - the block, the arithmetic, the wire
// ===========================================================================

void ta_block() {
    dma_host_live = false;
    bus_ao_live = false;
    client_live = false;
    Pfic::disable(H::event_irq());
    Pfic::disable(H::error_irq());
    H::bus_clock(true);
    H::reset();
    print(serial, "  reset: CTLR1=", hex(H::regs().CTLR1), " CTLR2=", hex(H::regs().CTLR2),
          " OADDR1=", hex(H::regs().OADDR1), " STAR1=", hex(H::status1()), " CKCFGR=",
          hex(H::regs().CKCFGR), " RTR=", hex(H::regs().RTR), crlf);
    bench.verdict("the reset values are tables 19-1's: every register zero but RTR, whose "
                  "reset value is 2",
                  H::regs().CTLR1 == 0u && H::regs().CTLR2 == 0u && H::regs().CKCFGR == 0u &&
                      H::regs().OADDR1 == 0u && H::regs().RTR == 0x0002u);

    // ---- the arithmetic at this clock, in its three registers ----
    const auto sm = i2c_timing_for(SysClock::pclk1_hz, I2cSpeed::standard_100k);
    const auto fm = i2c_timing_for(SysClock::pclk1_hz, I2cSpeed::fast_400k);
    const auto f169 =
        i2c_timing_for(SysClock::pclk1_hz, I2cSpeed::fast_400k, I2cDuty::ratio_16_9);
    print(serial, "  PB1 = ", SysClock::pclk1_hz / 1'000'000u, " MHz; 100k: FREQ=",
          sm->freq_mhz, " CCR=", sm->ckcfgr & i2c_ccr_mask, " TRISE=", sm->trise, " -> ",
          i2c_scl_hz(SysClock::pclk1_hz, *sm), " Hz", crlf);
    print(serial, "  400k duty 2: CKCFGR=", hex(fm->ckcfgr), " TRISE=", fm->trise, " -> ",
          i2c_scl_hz(SysClock::pclk1_hz, *fm), " Hz; duty 16/9: CKCFGR=", hex(f169->ckcfgr),
          " -> ", i2c_scl_hz(SysClock::pclk1_hz, *f169), " Hz", crlf);
    bench.verdict("both speeds resolve at 48 MHz of PB1, exactly (CCR 240 and 40, TRISE 49 "
                  "and 15)",
                  sm->ckcfgr == 240u && sm->trise == 49u && fm->ckcfgr == (i2c_fs | 40u) &&
                      fm->trise == 15u && f169->ckcfgr == (i2c_fs | i2c_duty | 5u));
    bench.verdict("PB1 at the stratum's own ceiling of 72 MHz has NO legal timing - FREQ is "
                  "six bits and 19.12.2 stops at 60 MHz, which is this peripheral's ceiling "
                  "on the whole tree",
                  !i2c_timing_for(72'000'000UL, I2cSpeed::standard_100k).has_value() &&
                      i2c_timing_for(60'000'000UL, I2cSpeed::standard_100k).has_value());
    bench.verdict("the address refusals: 0x80 as a 7-bit address, a second address under "
                  "10-bit mode",
                  !i2c_address_config_valid({.own = 0x80}) &&
                      !i2c_address_config_valid(
                          {.own = 0x123, .ten_bit = true, .second = 0x10}));

    // ---- THE ENABLE PROTECTION, MEASURED ----
    // The chapter orders FREQ, CKCFGR and RTR before PE and says of RTR
    // alone that it "can only be set when PE is cleared" (19.12.9). What
    // the other two do under PE is a measurement.
    H::timing(*sm);
    H::enable();
    H::regs().CKCFGR = static_cast<uint16_t>(i2c_fs | 40u);
    const uint16_t ck_pe = H::regs().CKCFGR;
    H::regs().CTLR2 = static_cast<uint16_t>((H::regs().CTLR2 & ~i2c_freq_mask) | 24u);
    const uint16_t freq_pe = static_cast<uint16_t>(H::regs().CTLR2 & i2c_freq_mask);
    H::regs().RTR = 33u;
    const uint16_t rtr_pe = static_cast<uint16_t>(H::regs().RTR & i2c_trise_mask);
    print(serial, "  with PE set: CKCFGR written 0x8028 reads ", hex(ck_pe),
          ", FREQ written 24 reads ", freq_pe, ", RTR written 33 reads ", rtr_pe, crlf);
    print(serial, "  -> ",
          (ck_pe == (i2c_fs | 40u)) ? "CKCFGR TAKES a write under PE" : "CKCFGR is LOCKED",
          "; ", (freq_pe == 24u) ? "FREQ takes it" : "FREQ is locked", "; ",
          (rtr_pe == 33u) ? "RTR takes it too (against 19.12.9's own sentence)"
                          : "RTR is LOCKED, as 19.12.9 says",
          crlf);
    // The enable protection measured field by field and printed above:
    // either answer is a finding, so no verdict is claimed for it.
    H::disable();

    // ---- the addresses, where they land ----
    (void)H::addresses({.own = 0x2C, .second = 0x39, .general_call = true});
    print(serial, "  OADDR1=", hex(H::regs().OADDR1), " OADDR2=", hex(H::regs().OADDR2),
          " CTLR1=", hex(H::regs().CTLR1), crlf);
    bench.verdict("the own address lands shifted, the second under ENDUAL, the general call "
                  "in CTLR1",
                  H::regs().OADDR1 == (0x2Cu << 1) &&
                      H::regs().OADDR2 == (i2c_endual | (0x39u << 1)) &&
                      (H::regs().CTLR1 & i2c_engc) != 0u);
    (void)H::addresses({.own = 0x123, .ten_bit = true});
    print(serial, "  10-bit: OADDR1=", hex(H::regs().OADDR1), crlf);
    bench.verdict("a 10-bit own address lands whole under ADDMODE (19.12.3)",
                  H::regs().OADDR1 == (i2c_addmode | 0x123u));
    H::reset();

    // ---- THE WIRE: what holds it up, and how fast ----
    const bool up = wire_pulled_up();
    print(serial, "  the wire at rest: SCL ", SclPin::read() ? "high" : "LOW", ", SDA ",
          SdaPin::read() ? "high" : "LOW", " - the pads pull neither up (resistors on the "
          "board or a peer's pads do, where anything does)", crlf);
    if (up) {
        // Measured with the console silent, and each figure from a try no
        // kernel tick landed in where one of three was: a handler inside
        // the poll would be counted as rise.
        console_drain();
        bool scl_quiet = false;
        bool sda_quiet = false;
        const uint32_t scl_rise = rise_cycles<SclPin>(scl_quiet);
        const uint32_t sda_rise = rise_cycles<SdaPin>(sda_quiet);
        print(serial, "  rise from low, released: SCL ", scl_rise, " cycles (",
              cycles_to_ns(scl_rise), " ns), SDA ", sda_rise, " cycles (",
              cycles_to_ns(sda_rise), " ns) - an UPPER BOUND, the pad's own mode switch "
              "and one turn of the poll inside it",
              scl_quiet && sda_quiet ? "" : "; a kernel tick inside every try of one of them",
              crlf);
        print(serial, "  -> the wire's pull-up is ",
              cycles_to_ns(scl_rise) > 1000u ? "WEAK: a microsecond and more is an internal "
                                               "pull of tens of kiloohms, and fast mode "
                                               "would lose its high half to it"
                                             : "a RESISTOR: tens of kiloohms would take a "
                                               "microsecond and more, and the high halves "
                                               "measured below say the same",
              crlf);
        bench.verdict("both lines rise when released - something on the wire holds the bus up, "
                      "and the number above says how strongly",
                      scl_rise < 0xFFFFu && sda_rise < 0xFFFFu);
    } else {
        print(serial, "  no pull-up on the wire: the rise time cannot be measured and the "
                      "wire letters will decline.",
              crlf);
    }

    // ---- SCL ITSELF, measured on its own pad while the host probes ----
    const uint32_t tim_hz = meter_clock_hz();
    print(serial, "  TIM4 counts ", tim_hz / 1000u, " kHz on the core's counter (",
          SysClock::timclk1_hz / 1000u, " by the clock tree)", crlf);
    host_ready();
    const bool metered = meter_arm();
    bench.verdict("TIM4's channel 1 takes SCL's own pad (PB6) in PWM input mode - a pad "
                  "driven by one peripheral still reaches another's input",
                  metered);
    if (!metered) {
        return;
    }
    struct Rung {
        I2cSpeed speed;
        I2cDuty duty;
        const char* name;
    };
    const Rung rungs[] = {{I2cSpeed::standard_100k, I2cDuty::ratio_2, "100k     "},
                          {I2cSpeed::fast_400k, I2cDuty::ratio_2, "400k d2  "},
                          {I2cSpeed::fast_400k, I2cDuty::ratio_16_9, "400k d16/9"}};
    uint8_t measured = 0;
    uint8_t on_rate = 0;
    for (uint8_t i = 0; i < 3u; ++i) {
        (void)Host::init(clock, rungs[i].duty);
        // A probe of an address nobody answers: nine SCL pulses, and the
        // last complete cycle is what the capture registers hold.
        const uint8_t st = host_tenure(nobody_addr, nullptr, 0, nullptr, 0, rungs[i].speed);
        const uint32_t period = SclMeter::period_ticks();
        const uint32_t high = SclMeter::width_ticks();
        const uint32_t low = period > high ? period - high : 0u;
        const uint32_t asked = Host::scl_hz(rungs[i].speed);
        const uint32_t seen = period != 0u ? tim_hz / period : 0u;
        const uint32_t pm = 1000u * seen / asked_hz(rungs[i].speed);
        print(serial, "  ", rungs[i].name, ": the arithmetic gives ", asked / 1000u,
              " kHz, measured ", seen / 1000u, " kHz - ", pm, " thousandths of the ",
              asked_hz(rungs[i].speed) / 1000u, " asked (period ", ticks_to_ns(period),
              " ns, high ", ticks_to_ns(high), " ns, low ", ticks_to_ns(low), " ns; ",
              scl_excess_ticks(period, rungs[i].speed), " ticks over the arithmetic), probe=",
              st, crlf);
        if (period != 0u && high != 0u && st == i2c_nack_addr) {
            ++measured;
        }
        if (scl_ceiling_ok(period, tim_hz, rungs[i].speed)) {
            ++on_rate;
        }
    }
    // The high time is where the wire shows: the block releases SCL and
    // the pull-up has to carry it up, so what a capture sees as HIGH is
    // short by the rise, and the low half is the one the silicon drives.
    const uint32_t nominal_high_ns =
        (1000UL * (i2c_timing_for(SysClock::pclk1_hz, I2cSpeed::standard_100k)->ckcfgr &
                   i2c_ccr_mask)) /
        (SysClock::pclk1_hz / 1'000'000UL);
    print(serial, "  at 100 kHz the register asks for ", nominal_high_ns,
          " ns of high time: what the pad shows above is that less the rise the pull-up "
          "costs",
          crlf);
    bench.verdict("every rung was measured ON THE PAD with no wire and no scope, and each "
                  "probe reported nobody-home",
                  measured == 3u);
    bench.verdict("AND SCL NEVER RUNS ABOVE THE RATE ASKED: TIM4's clock read on the core's "
                  "counter within one count of the tree's (the timer alone shares PB1 with the "
                  "divisor and could not tell), and each rung's period no shorter than CCR's "
                  "arithmetic less the capture's two ticks (scl_ceiling_ok())",
                  on_rate == 3u);
    meter_off();
    (void)Host::init(clock);
}

// ===========================================================================
// b - the host with no answer, and the stuck bus
// ===========================================================================

void tb_no_answer() {
    host_ready();
    const bool idle_before = !H::busy();
    const uint8_t absent = host_tenure(nobody_addr, nullptr, 0, nullptr, 0, link_speed);
    // BUSY IS THE WIRE AND NOT A REGISTER BIT (19.12.7: "SDA or SCL has a
    // low level", cleared when the STOP is DETECTED), so the question is
    // not whether it is clear the instant the engine answers but HOW LONG
    // the STOP takes to leave: the answer comes back in microseconds.
    const auto stop_cycles = brio::cycles_until<Ruler>([] { return !H::busy(); }, 1000u);
    const uint32_t stop_us = stop_cycles ? *stop_cycles / (SysClock::hz / 1'000'000u) : 1000u;
    const bool idle_after = !H::busy();
    uint8_t w[2] = {0xA5, 0x5A};
    const uint8_t absent_write = host_tenure(nobody_addr, w, 2, nullptr, 0, link_speed);
    print(serial, "  an absent address: probe=", absent, " write=", absent_write,
          " (i2c_nack_addr = ", i2c_nack_addr, "); BUSY before the tenure ",
          idle_before ? 0 : 1, ", and it cleared ", stop_us,
          " us after the engine answered", crlf);
    bench.verdict("an address nobody answers is i2c_nack_addr, for a probe and for a write "
                  "alike - the scanner's result",
                  absent == i2c_nack_addr && absent_write == i2c_nack_addr);
    // THE BOUND, derived: the error path requests the STOP as it answers,
    // with the address's ninth clock just ended, so what is left of the STOP
    // is at most SCL's low half and its high half - one SCL period at the
    // rate asked, 10 us at 100 kHz (CCR's arithmetic, exact here) - plus
    // SCL's rise, under 1 us on a wire letter a calls a resistor, plus the
    // turns that see it (host_tenure's wait and cycles_until's poll, a few
    // tens of cycles each at 96 MHz) and the truncation to whole
    // microseconds: under 12 us.
    constexpr uint32_t stop_bound_us = 1'000'000u / asked_hz(link_speed) + 2u;
    bench.verdict("and the bus goes back to IDLE within one SCL period, its rise and the "
                  "polls' turns (stop_bound_us): the STOP the error path issues really goes "
                  "out, and BUSY follows the WIRE",
                  idle_before && idle_after && stop_us < stop_bound_us);

    if (!need_peer()) {
        return;
    }
    const uint8_t there = host_tenure(twilink::command_addr, nullptr, 0, nullptr, 0,
                                      link_speed);
    print(serial, "  the peer's command address probed: ", there, " (i2c_ok = ", i2c_ok, ")",
          crlf);
    bench.verdict("the peer's command address answers the empty tenure - the probe is a real "
                  "address scan, on a board that is there",
                  there == i2c_ok);

    // ---- THE STUCK BUS: the peer holds SDA down from its own port ----
    const uint8_t clean = Host::unstick();
    bench.verdict("unstick() on a healthy bus clocks nothing and says so", clean == 0u);

    twilink::Params h{};
    h.ms = 400;
    h.aux8 = 4;   // released after four SCL falling edges
    h.aux16 = 0;
    if (!peer_act(Op::hold_sda, h)) {
        bench.verdict("the peer accepted the hold_sda command", false);
        return;
    }
    // The peer enters its action when the command's ack read completes, so
    // the hold appears a moment later: it is WAITED FOR, and the wait is
    // the measurement.
    const auto held_cycles = brio::cycles_until<Ruler>([] { return !SdaPin::read(); }, 100'000u);
    const uint32_t held_after_ms = held_cycles ? *held_cycles / (SysClock::hz / 1000u) : 100u;
    const bool held = !SdaPin::read();
    const uint8_t wedged = host_tenure(twilink::command_addr, nullptr, 0, nullptr, 0,
                                       link_speed);
    print(serial, "  SDA went low ", held_after_ms, " ms after the command and is held: ",
          held ? "yes" : "no", "; a tenure into it answered ", wedged, crlf);
    bench.verdict("the peer really held SDA low", held);
    bench.verdict("a tenure into a wire a foreign chip holds down is answered IN ITS PLACE - "
                  "never silence and never i2c_ok",
                  wedged != i2c_ok && wedged != no_answer);
    // THE WIRE BEFORE THE START (util/i2c_bus.hpp): BUSY stands under the held
    // SDA, the lines stand still over bus_free_us with SDA low, and start()
    // answers i2c_line_held inside the call - no START, so no SCL fall of the
    // tenure's for the peer to count (the pulses below are all unstick()'s).
    bench.verdict("THE HELD SDA IS ANSWERED BY start() ITSELF: i2c_line_held, no START on the wire",
                  wedged == i2c_line_held);

    // The clocks unstick() makes, COUNTED on the pad by TIM4.
    if (!edges_arm()) {
        bench.verdict("TIM4's channel 1 counts SCL's edges", false);
        return;
    }
    host_isr_entries = 0;
    const uint32_t storms_before = storms;
    Meter::set_count(0);
    const uint8_t pulses = Host::unstick();
    const uint32_t edges = Meter::count();
    meter_off();
    print(serial, "  unstick() reported ", pulses, " pulse(s) and the timer counted ", edges,
          " SCL rising edges on the pad", crlf);
    // THE COUNTS ARE EXACT. The peer lets go after h.aux8 = 4 SCL falling
    // edges counted from the moment it took SDA, and a tenure into the
    // wedge answered i2c_arb_lost would have made one of them: its START
    // left (SCL's first fall) and lost at the address's first bit, a one
    // (0x6B) the held line reads low, the controller back to target mode
    // with SCL released. An answer that sent no START - start()'s own
    // i2c_line_held, the one expected here - made none. The peer
    // polls SCL in a loop far shorter than unstick()'s 5 us half bit, so it
    // lets go in the low half of the pulse that makes its fourth fall and
    // unstick() reads SDA high after that pulse. TIM4 counts SCL's rising
    // edges: one per pulse, and none for the STOP, which unstick() makes
    // with SCL already high after its last pulse (i2c.hpp: SDA low, then
    // released, SCL set before and left set) - edges == pulses.
    const uint8_t start_falls = wedged == i2c_arb_lost ? 1u : 0u;
    const uint8_t want_pulses = static_cast<uint8_t>(h.aux8 - start_falls);
    bench.verdict("unstick() clocked until the client released: exactly the falls the peer "
                  "still waited for, four less the wedged tenure's START",
                  pulses == want_pulses);
    bench.verdict("... and the timer counted the same clocks on the pad, the STOP's SCL already "
                  "high: the count is a MEASUREMENT of the remedy, not its own report",
                  edges == pulses);
    // THE STOP unstick() MAKES BY HAND raises STOPF on this instance's own
    // target half, and the event vector is the TENURE's (raised by start(),
    // down at the completion: docs/ch32vx03/i2c.md), so the flag stands in
    // silence until the next tenure's first entry takes it.
    settle_ms(450);
    const uint32_t idle_entries = host_isr_entries;
    const bool stopf_left = (H::status1() & i2c_stopf) != 0u;
    print(serial, "  the event vector, idle, after the hand-made STOP: ", idle_entries,
          " entries, STOPF ", stopf_left ? "standing" : "down", " (STAR1=", hex(H::status1()),
          ")", crlf);
    bench.verdict("the STOPF the hand-made STOP leaves stands in silence: the event vector, "
                  "down between tenures, never enters for it - no storm",
                  idle_entries == 0u && storms == storms_before);
    bench.verdict("with the wire free again unstick() clocks nothing", Host::unstick() == 0u);
    const bool back = command(Op::ping);
    print(serial, "  after the next tenures: STOPF ",
          (H::status1() & i2c_stopf) != 0u ? "STILL STANDING" : "taken", crlf);
    bench.verdict("and the command channel is back, its first tenure's vector taking the "
                  "standing STOPF",
                  back && (H::status1() & i2c_stopf) == 0u);
}

// ===========================================================================
// c - the peer link
// ===========================================================================

void tc_peer_link() {
    // need_peer() has judged the ping (a failed one is its FAIL line); every
    // command is TWO TENURES of the engine under test, a write carrying the
    // frame and a read collecting the answer.
    if (!need_peer()) {
        return;
    }

    twilink::Frame f;
    const bool got =
        query(Op::ident, f) && f.op == Op::ident_data && f.len == twilink::ident_size;
    if (got) {
        const auto id = twilink::get_ident(f.data);
        char label[9] = {};
        for (uint8_t i = 0; i < 8; ++i) {
            label[i] = id.label[i];
        }
        print(serial, "  peer: label '", label, "' xtal=", id.xtal, " sanity=",
              hex(id.sanity), " fw=", hex(id.version), crlf);
        bench.verdict("ident comes back and it IS twi_peer (the sanity byte), from a SECOND "
                      "BOARD of another architecture speaking the same wire format",
                      id.sanity == twilink::ident_sanity);
    } else {
        bench.verdict("ident comes back", false);
    }

    uint8_t good = 0;
    for (uint8_t i = 0; i < 10; ++i) {
        if (command(Op::ping)) {
            ++good;
        }
    }
    print(serial, "  ", good, " of 10 command round trips answered at ",
          Host::scl_hz(link_speed) / 1000u, " kHz", crlf);
    // The twenty-byte read of the answer is itself the answer to a
    // question the peer's own header asks: if this block's BTF stretch
    // fell BEFORE the ninth pulse, the closing NACK could never be
    // delivered and the channel would wedge on its last byte.
    bench.verdict("the channel is steady over ten command round trips - so the target's BTF "
                  "stretch falls AFTER the ninth pulse, or a twenty-byte read could not be "
                  "closed by the controller's NACK",
                  good == 10u);
}

// ===========================================================================
// d - the tenure shapes against the peer
// ===========================================================================

void td_shapes() {
    if (!need_peer()) {
        return;
    }
    twilink::Params a{};
    a.count = 64;
    a.ms = 250;
    a.addr = twilink::dut_addr;
    a.seed = 0x30;
    a.pattern = twilink::pattern_counting;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve command", false);
        return;
    }

    uint8_t w[8];
    for (uint8_t i = 0; i < 8; ++i) {
        w[i] = static_cast<uint8_t>(0x11u * (i + 1u));
    }
    const uint8_t ws = host_tenure(twilink::dut_addr, w, 8, nullptr, 0, link_speed);
    for (uint8_t i = 0; i < 8; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t rs = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 8, link_speed);
    uint8_t rmism = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (rx_buf[i] != twilink::pattern_value(a.pattern, a.seed, i)) {
            ++rmism;
        }
    }
    for (uint8_t i = 0; i < 4; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0xA0u + i);
        rx_buf[i] = 0xEE;
    }
    const uint8_t cs = host_tenure(twilink::dut_addr, tx_buf, 4, rx_buf, 4, link_speed);
    settle_ms(300);
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  write=", ws, " read=", rs, " mism=", rmism, " combined=", cs,
          "; peer: count=", r.count, " addr_hits=", r.addr_hits, " first=", hex(r.first),
          " sum=", hex(r.sum), crlf);
    bench.verdict("a write tenure, a read tenure and the combined write-then-read all "
                  "complete i2c_ok against a SECOND CHIP",
                  ws == i2c_ok && rs == i2c_ok && cs == i2c_ok);
    bench.verdict("the bytes read back are the peer's own pattern, byte-exact", rmism == 0u);
    // WHAT THE FAR END COUNTS IS WHAT REACHED THE WIRE: a target
    // transmitter of this lineage is asked for one byte more than the
    // controller takes (its data register refills while the shifter
    // sends), and twi_peer drops that byte at the closing NACK and takes
    // it off its tally (twi_peer.cpp, close_read()), so both counts are
    // exact.
    print(serial, "  the peer's own tally: ", r.aux0, " received, ", r.aux1,
          " served (12 and 12 on the wire)", crlf);
    bench.verdict("the peer received every byte this board wrote, exactly (8 then 4)",
                  rep && r.aux0 == 12u);
    bench.verdict("... and served every byte this board read, exactly (8 then 4): the byte "
                  "its data register held beyond the closing NACK dropped and not counted",
                  rep && r.aux1 == 12u && r.count == 24u);
    bench.verdict("and the COMBINED tenure hit the client's address machinery TWICE - the "
                  "repeated START, counted from the far end",
                  rep && r.addr_hits == 4u);

    // THE COUNTS THE RECEIVE PROCEDURE SWITCHES ON: one byte, two, three
    // and four are four different sequences in isr().
    bool counts_ok = true;
    for (uint8_t n = 1; n <= 4u; ++n) {
        twilink::Params c{};
        c.count = 64;
        c.ms = 250;
        c.addr = twilink::dut_addr;
        c.seed = static_cast<uint8_t>(0x40u + n);
        if (!peer_act(Op::serve, c)) {
            counts_ok = false;
            break;
        }
        for (uint8_t i = 0; i < 4; ++i) {
            rx_buf[i] = 0xEE;
        }
        const uint8_t st = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, n, link_speed);
        uint8_t mism = 0;
        for (uint8_t i = 0; i < n; ++i) {
            if (rx_buf[i] != twilink::pattern_value(c.pattern, c.seed, i)) {
                ++mism;
            }
        }
        settle_ms(300);
        twilink::Report cr{};
        const bool crep = peer_report(cr);
        print(serial, "  read of ", n, ": status=", st, " mism=", mism, " peer count=",
              cr.count, crlf);
        if (st != i2c_ok || mism != 0u || !crep || cr.count != n) {
            counts_ok = false;
        }
    }
    bench.verdict("reads of ONE, TWO, THREE and FOUR bytes - the chapter's four receive "
                  "procedures - each byte-exact, and the far end served exactly each one",
                  counts_ok);

    // THE COUNTED SERVE (twi_link.hpp's `count`): a serve armed for eight
    // bytes and a deadline far beyond them must end with the wire at rest
    // after the read that moved the eighth (twi_peer.cpp's counted exit, not
    // a STOP) - every byte the peer's own, the last one
    // included, and the peer back in command mode long before its
    // deadline. The bound: the read takes under a millisecond at either
    // speed and the peer's re-init a few more, the poll below looks every
    // 5 ms, so the counted exit is seen within some 10 ms and a serve that
    // waited for its deadline at no less than 2000 ms; half the deadline
    // parts the two with a factor of a hundred on the early side.
    {
        constexpr uint32_t deadline_ms = 2000;
        twilink::Params cnt{};
        cnt.count = 8;
        cnt.ms = deadline_ms;
        cnt.addr = twilink::dut_addr;
        cnt.seed = 0x58;
        cnt.pattern = twilink::pattern_counting;
        if (peer_act(Op::serve, cnt)) {
            for (uint8_t i = 0; i < 8; ++i) {
                rx_buf[i] = 0xEE;
            }
            const uint8_t st = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 8, link_speed);
            const uint32_t t0 = Ticker::millis();
            bool back = false;
            while (!back && Ticker::millis() - t0 < deadline_ms + 500u) {
                back = command_once(Op::ping, no_payload, 0);
                if (!back) {
                    link_ready();
                    settle_ms(5);
                }
            }
            const uint32_t back_ms = Ticker::millis() - t0;
            settle_ms(twilink::arm_ms);
            uint8_t mism = 0;
            for (uint8_t i = 0; i < 8; ++i) {
                if (rx_buf[i] != twilink::pattern_value(cnt.pattern, cnt.seed, i)) {
                    ++mism;
                }
            }
            twilink::Report cr{};
            const bool crep = peer_report(cr);
            print(serial, "  counted serve of 8: read status=", st, " mism=", mism, " last=",
                  hex(rx_buf[7]), "; the peer back in ", back_ms, " ms of its ", deadline_ms,
                  " ms deadline, its count=", cr.count, " stops=", cr.stops, " flags=",
                  hex(cr.flags), crlf);
            bench.verdict("a COUNTED SERVE ends with the wire at rest after the read that moved "
                          "its count: the eight bytes the peer's own, the last included, and the peer "
                          "back in command mode well inside half its deadline, not timed out",
                          st == i2c_ok && mism == 0u && back && back_ms < deadline_ms / 2u &&
                              crep && cr.count == 8u &&
                              (cr.flags & twilink::report_timed_out) == 0u);
        } else {
            bench.verdict("the peer accepted the counted serve", false);
        }
    }

    // The addresses no Request may name (util/i2c_bus.hpp): 0x7A, a 10-bit
    // prefix this block would send as a header, and the general call,
    // refused by start() itself - true, i2c_rejected, nothing armed -
    // against a peer at dut_addr ANSWERING THE GENERAL CALL, so a byte of
    // either on the wire would be an address match on its count; the
    // write to dut_addr after them is its one match and its two bytes.
    twilink::Params g{};
    g.count = 64;
    g.ms = 250;
    g.addr = twilink::dut_addr;
    g.flags = twilink::flag_general_call;
    if (peer_act(Op::serve, g)) {
        uint8_t gw[2] = {0x5A, 0xA5};
        Host::Request bad{};
        bad.addr = 0x7A;
        bad.tx = lend<Lease::reply>(static_cast<const uint8_t*>(gw));
        bad.tx_len = 2;
        bad.speed = link_speed;
        const bool sync_prefix = Host::start(bad);
        const uint8_t st_prefix = Host::status();
        bad.addr = 0x00;
        const bool sync_call = Host::start(bad);
        const uint8_t st_call = Host::status();
        const uint8_t own = host_tenure(twilink::dut_addr, gw, 2, nullptr, 0, link_speed);
        settle_ms(300);
        twilink::Report gr{};
        const bool grep = peer_report(gr);
        print(serial, "  0x7A: ", sync_prefix ? "refused at start()" : "STARTED", " ", st_prefix, "; 0x00: ",
              sync_call ? "refused at start()" : "STARTED", " ", st_call, "; then dut_addr ", own,
              "; peer: addr_hits=", gr.addr_hits, " count=", gr.count, " last_addr=", hex(gr.last_addr), crlf);
        bench.verdict("0x7A and the general call answered i2c_rejected inside start(), nothing on the wire: "
                      "the peer, answering the general call, took only the write to its own address",
                      sync_prefix && st_prefix == i2c_rejected && sync_call && st_call == i2c_rejected &&
                          own == i2c_ok && grep && gr.addr_hits == 1u && gr.count == 2u &&
                          gr.last_addr == twilink::dut_addr);
    } else {
        bench.verdict("the peer accepted the general-call serve", false);
    }
}

// ===========================================================================
// e - the vocabulary on the wire, and commanded stretching
// ===========================================================================

/// How many SCL low spans of a tenure the profile keeps.
constexpr uint8_t stretch_spans = 12;

/// THE STRETCH ON THE WIRE: one write's SCL low spans longer than 100 us,
/// in core cycles, in order - read from the pad by polling it from the
/// loop that waits for the tenure (the vectors do the tenure), so a span
/// is measured to a poll's few cycles.
struct StretchProfile {
    uint8_t status = no_answer;
    uint8_t n = 0;
    uint32_t span[stretch_spans] = {};
};

StretchProfile stretched_write(const uint8_t* w, uint8_t n) {
    StretchProfile p{};
    Host::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(w);
    r.tx_len = n;
    r.speed = link_speed;
    host_done = false;
    host_isr_entries = 0;
    if (Host::start(r)) {
        p.status = Host::status();
        return p;
    }
    const uint32_t min_span = SysClock::hz / 10'000u;   // 100 us
    const uint32_t c0 = Ticker::cycles();
    bool low = false;
    uint32_t fell = 0;
    while (!host_done && Ticker::cycles() - c0 < SysClock::hz / 10u) {
        const bool now_low = !SclPin::read();
        if (now_low && !low) {
            fell = Ticker::cycles();
        } else if (!now_low && low) {
            const uint32_t span = Ticker::cycles() - fell;
            if (span >= min_span) {
                if (p.n < stretch_spans) {
                    p.span[p.n] = span;
                }
                ++p.n;
            }
        }
        low = now_low;
    }
    if (!host_done) {
        (void)Host::recover();
        return p;
    }
    p.status = Host::status();
    return p;
}

void te_vocabulary() {
    if (!need_peer()) {
        return;
    }
    twilink::Params a{};
    a.count = 8;
    a.ms = 600;
    a.addr = twilink::dut_addr;
    a.flags = twilink::flag_deaf;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the deaf serve", false);
        return;
    }
    uint8_t w[4] = {1, 2, 3, 4};
    const uint8_t deaf = host_tenure(twilink::dut_addr, w, 4, nullptr, 0, link_speed);
    const uint8_t probe = host_tenure(twilink::dut_addr, nullptr, 0, nullptr, 0, link_speed);
    settle_ms(700);

    twilink::Params n{};
    n.count = 16;
    n.ms = 600;
    n.addr = twilink::dut_addr;
    n.nack_at = 3;
    if (!peer_act(Op::serve, n)) {
        bench.verdict("the peer accepted the nack-at serve", false);
        return;
    }
    uint8_t w6[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    const uint8_t nack = host_tenure(twilink::dut_addr, w6, 6, nullptr, 0, link_speed);
    settle_ms(700);
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  deaf=", deaf, " probe=", probe, " data-nack=", nack, " peer flags=",
          hex(r.flags), " count=", r.count, crlf);
    bench.verdict("an address nobody answers reports i2c_nack_addr - on a board that is "
                  "otherwise alive and listening",
                  deaf == i2c_nack_addr && probe == i2c_nack_addr);
    bench.verdict("a commanded NACK on the 3rd data byte reports i2c_nack_data - the "
                  "wire-level vocabulary is REAL statuses across two architectures",
                  nack == i2c_nack_data && rep && (r.flags & twilink::report_nacked) != 0u);

    twilink::Params base{};
    base.count = 128;   // never reached: the deadline ends the serve
    base.ms = 700;
    base.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, base)) {
        bench.verdict("the peer accepted the baseline serve", false);
        return;
    }
    uint8_t w8[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint32_t t0 = Ticker::millis();
    bool base_ok = true;
    for (uint8_t k = 0; k < 8; ++k) {
        if (host_tenure(twilink::dut_addr, w8, 8, nullptr, 0, link_speed) != i2c_ok) {
            base_ok = false;
        }
    }
    const uint32_t base_ms = Ticker::millis() - t0;
    settle_ms(750);

    twilink::Params st{};
    st.count = 64;
    st.ms = 150;
    st.addr = twilink::dut_addr;
    st.hold_us = 2000;
    if (!peer_act(Op::serve, st)) {
        bench.verdict("the peer accepted the stretched serve", false);
        return;
    }
    t0 = Ticker::millis();
    const StretchProfile prof = stretched_write(w8, 8);
    const uint8_t s2 = prof.status;
    const uint32_t stretched_ms = Ticker::millis() - t0;
    print(serial, "  the clock held low ON THE WIRE, span by span (us):");
    for (uint8_t i = 0; i < prof.n && i < stretch_spans; ++i) {
        print(serial, " ", prof.span[i] / (SysClock::hz / 1'000'000u));
    }
    print(serial, "; ", prof.n, " span(s) of more than 100 us", crlf);
    settle_ms(300);
    twilink::Report sr{};
    const bool srep = peer_report(sr);
    print(serial, "  8 x 8 bytes unstretched: ", base_ms,
          " ms; ONE 8-byte tenure at 2 ms per byte: ", stretched_ms, " ms; peer count=",
          sr.count, crlf);
    bench.verdict("the unstretched baseline tenures all complete i2c_ok", base_ok);
    // WHERE A POLLED CH32 TARGET'S HOLD LANDS ON THE WIRE (twi_peer's header:
    // the hold is spent at the address match and before each byte taken,
    // and the receiver stretches one byte late). The address match holds
    // SCL for the whole hold, h, plus the ninth clock's low half (T/2) and
    // the far loop's pass to the flag and from the hold to the release -
    // under two periods together; a hold before byte k is taken
    // overlaps byte k+1 entering the shifter (at most nine periods), and
    // SCL is held from that byte's BTF to the take: h - 9T to h; the hold
    // before byte 7 holds the clock only after this host's completion (its
    // BTF on byte 8) and the last falls after the tenure entirely. So a
    // write of 8 shows the address span and SIX byte spans inside the
    // tenure. The slack: the far end's hold is delay_us() in 500 us chunks,
    // each a fraction of a microsecond late, and this end polls the pad in
    // under one. Measured over twenty runs: 2008 to 2014 us at the address,
    // 1919 to 1929 at the bytes.
    constexpr uint32_t h_us = 2000;
    constexpr uint32_t t_us = 10;   // one period at 100 kHz
    constexpr uint32_t slack_us = 5;
    const uint32_t per_us = SysClock::hz / 1'000'000u;
    bool spans_ok = prof.n == 7u;
    for (uint8_t i = 0; i < prof.n && i < stretch_spans && spans_ok; ++i) {
        const uint32_t us = prof.span[i] / per_us;
        spans_ok = i == 0u ? (us + slack_us >= h_us && us <= h_us + 2u * t_us + slack_us)
                           : (us + slack_us >= h_us - 9u * t_us && us <= h_us + slack_us);
    }
    bench.verdict("a target stretching by 2 ms holds SCL where its model says - the address "
                  "match for the whole hold, then six byte spans of the hold less the byte the "
                  "shifter takes meanwhile (1910 to 2000 us, the derivation above) - and the "
                  "tenure still completes i2c_ok: stretching is flow control and the controller "
                  "simply waits",
                  s2 == i2c_ok && spans_ok && srep && sr.count == 8u);
}

// ===========================================================================
// f - the speeds against a second chip, each timed on the wire
// ===========================================================================

void tf_speeds() {
    if (!need_peer()) {
        return;
    }
    struct Rung {
        I2cSpeed speed;
        I2cDuty duty;
        const char* name;
    };
    const Rung rungs[] = {{I2cSpeed::standard_100k, I2cDuty::ratio_2, "100k      "},
                          {I2cSpeed::fast_400k, I2cDuty::ratio_2, "400k d2   "},
                          {I2cSpeed::fast_400k, I2cDuty::ratio_16_9, "400k d16/9"}};
    uint8_t exact = 0;
    uint8_t on_rate = 0;
    const uint32_t tim_hz = meter_clock_hz();
    if (!meter_arm()) {
        bench.verdict("TIM4's channel 1 takes SCL's pad in PWM input mode", false);
        return;
    }
    for (uint8_t i = 0; i < 3u; ++i) {
        (void)Host::init(clock, rungs[i].duty);
        twilink::Params a{};
        a.count = 64;
        a.ms = 250;
        a.addr = twilink::dut_addr;
        a.seed = static_cast<uint8_t>(0x50u + i * 0x10u);
        a.pattern = twilink::pattern_counting;
        if (!peer_act(Op::serve, a)) {
            bench.verdict("the peer accepted the serve for this rung", false);
            break;
        }
        for (uint8_t k = 0; k < 8; ++k) {
            tx_buf[k] = static_cast<uint8_t>(0xC0u + k);
            rx_buf[k] = 0xEE;
        }
        console_drain();   // the capture is of the BUS, with no print in it
        const uint8_t ws = host_tenure(twilink::dut_addr, tx_buf, 8, nullptr, 0,
                                       rungs[i].speed);
        const uint32_t period = SclMeter::period_ticks();
        const uint32_t high = SclMeter::width_ticks();
        const uint8_t rs = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 8,
                                       rungs[i].speed);
        uint8_t mism = 0;
        for (uint8_t k = 0; k < 8; ++k) {
            if (rx_buf[k] != twilink::pattern_value(a.pattern, a.seed, k)) {
                ++mism;
            }
        }
        settle_ms(300);
        const bool ok = ws == i2c_ok && rs == i2c_ok && mism == 0u;
        const uint32_t seen = period != 0u ? tim_hz / period : 0u;
        const uint32_t pm = 1000u * seen / asked_hz(rungs[i].speed);
        if (scl_ceiling_ok(period, tim_hz, rungs[i].speed)) {
            ++on_rate;
        }
        print(serial, "  ", rungs[i].name, ": asked ",
              Host::scl_hz(rungs[i].speed) / 1000u, " kHz, on the wire ", seen / 1000u,
              " kHz, ", pm, " thousandths of the rate asked (high ", ticks_to_ns(high), " ns of ",
              ticks_to_ns(period), " ns, ", scl_excess_ticks(period, rungs[i].speed),
              " ticks over the arithmetic); write=", ws, " read=", rs, " mism=", mism, " -> ",
              ok ? "byte-exact both ways" : "NOT exact", crlf);
        if (ok) {
            ++exact;
        }
    }
    meter_off();
    (void)Host::init(clock);
    print(serial, "  ", exact, " of 3 rungs byte-exact against the peer", crlf);
    bench.verdict("Standard mode and Fast mode in BOTH duty shapes carry a write and a read "
                  "byte-exact between TWO SEPARATE CHIPS - which is the highest rate this "
                  "chapter has, and the wire carries it",
                  exact == 3u);
    bench.verdict("and each rung's SCL never runs above the rate asked: TIM4's clock within one "
                  "count of the tree's on the core's counter, the period no shorter than CCR's "
                  "arithmetic less the capture's two ticks (scl_ceiling_ok(); a far target's "
                  "stretch, the slow side, printed)",
                  on_rate == 3u);
    bench.verdict("the command channel survives the ladder", command(Op::ping));
}

// ===========================================================================
// g - the DMA engines
// ===========================================================================

/// One serve armed for one measurement, and the count of bytes the far
/// end reports for it. A serve per shape is not decoration: THE
/// INSTRUMENT'S TARGET HALF IS RE-ARMED BY THE COMMAND that arms the
/// serve, and measured on this desk it needs that between the reads it
/// closes - the stall report's own question, which end is holding the
/// clock, answered the far end's more than once before each shape got
/// its own serve. Every other letter here arms one too.
struct PeerServe {
    bool armed = false;
    uint16_t received = 0;
    uint16_t served = 0;
};

PeerServe arm_serve(uint8_t seed) {
    twilink::Params a{};
    a.count = 0;   // no early exit: the deadline alone ends it
    a.ms = 300;
    a.addr = twilink::dut_addr;
    a.seed = seed;
    a.pattern = twilink::pattern_counting;
    PeerServe s{};
    s.armed = peer_act(Op::serve, a);
    return s;
}

bool collect_serve(PeerServe& s) {
    settle_ms(350);   // past the serve's own deadline: the peer is back
    twilink::Report r{};
    if (!peer_report(r)) {
        return false;
    }
    s.received = r.aux0;
    s.served = r.aux1;
    return true;
}

/// THE TWO HOSTS SHARE THE INSTANCE AND NOT THEIR STATICS: the command
/// channel is the plain engine's and the measurements are the engined
/// one's, so the vectors are handed over between them and never guessed.
void dma_host_up() {
    dma_host_live = true;
    (void)DmaHost::init(clock);
}

void dma_host_down() {
    DmaHost::release();
    dma_host_live = false;
    host_ready();
}

/// ONE TENURE ON THE ENGINE NAMED, against a serve of its own: the
/// status, each channel's vector entries and its count against a
/// sentinel stored before the tenure, and the far end's report.
constexpr uint16_t count_sentinel = 0x0A5A;
struct EngineRun {
    uint8_t status = no_answer;
    uint32_t ch6 = 0;
    uint32_t ch7 = 0;
    uint16_t left6 = 0;
    uint16_t left7 = 0;
    uint16_t sum = 0;     ///< what the far end should have summed
    bool read_ok = false; ///< every byte read the pattern's, judged at once
    bool reported = false;
    twilink::Report r{};

    bool on_tx() const { return ch6 == 1u && left6 == 0u; }
    bool on_rx() const { return ch7 == 1u && left7 == 0u; }
    bool untouched() const { return left6 == count_sentinel && left7 == count_sentinel; }
    /// i2c_ok, the far end's received count and sum and its address
    /// matches exact, and every byte read the pattern's.
    bool exact(uint8_t tx_len, uint8_t rx_len) const {
        const uint16_t hits = (tx_len != 0u && rx_len != 0u) ? 2u : 1u;
        return status == i2c_ok && read_ok && reported && r.aux0 == tx_len && r.sum == sum &&
               r.addr_hits == hits;
    }
};

EngineRun engine_run(const uint8_t* tx, uint8_t tx_len, uint8_t rx_len, uint8_t seed,
                     I2cEngine engine) {
    EngineRun out{};
    for (uint8_t k = 0; k < tx_len; ++k) {
        out.sum = static_cast<uint16_t>(out.sum + tx[k]);
    }
    for (uint8_t k = 0; k < rx_len; ++k) {
        rx_buf[k] = 0xEE;
    }
    const PeerServe s = arm_serve(seed);
    if (!s.armed) {
        return out;
    }
    dma_host_up();
    (void)DmaChannel<1, 6>::set_count(count_sentinel);
    (void)DmaChannel<1, 7>::set_count(count_sentinel);
    ch6_entries = 0;
    ch7_entries = 0;
    out.status = dma_tenure(twilink::dut_addr, tx, tx_len, rx_buf, rx_len, link_speed, engine);
    out.ch6 = ch6_entries;
    out.ch7 = ch7_entries;
    out.left6 = DmaChannel<1, 6>::remaining();
    out.left7 = DmaChannel<1, 7>::remaining();
    // The bytes read are judged now: the next run reads into the same
    // buffer.
    out.read_ok = true;
    for (uint8_t k = 0; k < rx_len; ++k) {
        if (rx_buf[k] != twilink::pattern_value(twilink::pattern_counting, seed, k)) {
            out.read_ok = false;
        }
    }
    dma_host_down();
    settle_ms(350);   // past the serve's own deadline: the peer is back
    out.reported = peer_report(out.r);
    return out;
}

void print_engine_run(const char* what, const EngineRun& e) {
    print(serial, "  ", what, ": status ", e.status, e.read_ok ? ", read exact" : ", READ OFF",
          ", channel 6 entries ", e.ch6, " count ",
          e.left6, ", channel 7 entries ", e.ch7, " count ", e.left7, "; the peer received ",
          static_cast<uint32_t>(e.reported ? e.r.aux0 : 0u), " summing ",
          static_cast<uint32_t>(e.reported ? e.r.sum : 0u), " (", e.sum, " sent), ",
          static_cast<uint32_t>(e.reported ? e.r.addr_hits : 0u), " address matches", crlf);
    console_drain();
}

void tg_dma() {
    if (!need_peer()) {
        return;
    }
    for (uint8_t i = 0; i < 16; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0x80u + i);
        rx_buf[i] = 0xEE;
    }
    DmaTxEngine<1, 6>::clear_faults();   // the counters live for the whole boot
    DmaRxEngine<1, 7>::clear_faults();

    // 1. sixteen bytes each way, the engines carrying both phases.
    PeerServe one = arm_serve(0x60);
    dma_host_up();
    const uint8_t ws = one.armed ? dma_tenure(twilink::dut_addr, tx_buf, 16, nullptr, 0,
                                              link_speed)
                                 : no_answer;
    const uint8_t rs = one.armed ? dma_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 16,
                                              link_speed)
                                 : no_answer;
    dma_host_down();
    uint8_t mism = 0;
    for (uint8_t i = 0; i < 16; ++i) {
        if (rx_buf[i] != twilink::pattern_value(twilink::pattern_counting, 0x60, i)) {
            ++mism;
        }
    }
    const bool got1 = collect_serve(one);

    // 2. the combined write-then-read, both engines inside one tenure.
    for (uint8_t i = 0; i < 4; ++i) {
        rx_buf[i] = 0xEE;
    }
    PeerServe two = arm_serve(0x70);
    dma_host_up();
    const uint8_t cs = two.armed ? dma_tenure(twilink::dut_addr, tx_buf, 4, rx_buf, 4,
                                              link_speed)
                                 : no_answer;
    dma_host_down();
    const bool got2 = collect_serve(two);

    // 3. the two-byte read, which the receive engine takes under POS.
    PeerServe three = arm_serve(0x80);
    dma_host_up();
    const uint8_t r2 = three.armed ? dma_tenure(twilink::dut_addr, nullptr, 0, rx_buf + 8, 2,
                                                link_speed)
                                   : no_answer;
    dma_host_down();
    const bool got3 = collect_serve(three);

    // 4. the one-byte read, on the receive engine now that the request
    //    names it: ACK down before the address, STOP after ADDR's clear
    //    (EVT6_1), the channel moving the byte.
    PeerServe four = arm_serve(0x90);
    dma_host_up();
    ch7_entries = 0;
    const uint8_t r1 = four.armed ? dma_tenure(twilink::dut_addr, nullptr, 0, rx_buf + 12, 1,
                                               link_speed)
                                  : no_answer;
    const uint32_t r1_ch7 = ch7_entries;
    dma_host_down();
    const bool got4 = collect_serve(four);

    const uint16_t received = static_cast<uint16_t>(one.received + two.received +
                                                    three.received + four.received);
    const uint16_t served = static_cast<uint16_t>(one.served + two.served + three.served +
                                                  four.served);
    print(serial, "  DMA: write16=", ws, " read16=", rs, " mism=", mism, " combined=", cs,
          " read2=", r2, " read1=", r1, " (", r1_ch7, " receive completion); the peer received ",
          received, " bytes and served ", served, " (20 and 23 on the wire), faults tx=",
          DmaTxEngine<1, 6>::faults(), " rx=", DmaRxEngine<1, 7>::faults(), crlf);
    // 19.12.1's own case, counted: a read that ended with the wire idle
    // and BUSY standing would have the engine take the chapter's SWRST
    // before the next START. This letter's reads read 0 here.
    print(serial, "  the stuck-BUSY remedy fired ", DmaHost::unwedges(), " time(s) on the "
                  "engined host and ", Host::unwedges(), " on the plain one", crlf);
    bench.verdict("a 16-byte write and a 16-byte read through the engines on channels 6 and "
                  "7 complete i2c_ok, byte-exact",
                  ws == i2c_ok && rs == i2c_ok && mism == 0u);
    bench.verdict("the combined tenure, the two-byte read (POS's NACK) and the one-byte "
                  "read (its NACK and STOP the event vector's, its byte the receive "
                  "channel's) all complete",
                  cs == i2c_ok && r2 == i2c_ok && r1 == i2c_ok && r1_ch7 == 1u &&
                      rx_buf[12] == twilink::pattern_value(twilink::pattern_counting, 0x90, 0));
    bench.verdict("the peer received the 20 bytes the engines wrote, exactly, and served "
                  "exactly the 23 they read, with no transfer fault on either channel",
                  got1 && got2 && got3 && got4 && received == 20u && served == 23u &&
                      DmaTxEngine<1, 6>::faults() == 0u && DmaRxEngine<1, 7>::faults() == 0u);

    // 5. THE ENGINE A REQUEST NAMES, shown by the channels themselves: each
    //    channel's count set to a sentinel before the tenure (both are
    //    disabled between tenures, which is when CNTR takes a store), and
    //    its vector's entries counted. A half the engine carried leaves its
    //    count at zero and one completion entry; a half the event vector
    //    carried leaves the sentinel and no entry.
    const EngineRun w1 = engine_run(tx_buf, 1, 0, 0xA0, I2cEngine::dma);
    const EngineRun rd1 = engine_run(nullptr, 0, 1, 0xA8, I2cEngine::dma);
    const EngineRun wr1 = engine_run(tx_buf + 1, 1, 1, 0xB0, I2cEngine::dma);
    const EngineRun wi = engine_run(tx_buf + 2, 32, 0, 0xC0, I2cEngine::interrupt);
    const EngineRun ri = engine_run(nullptr, 0, 32, 0xC8, I2cEngine::interrupt);
    print_engine_run("dma, write of 1", w1);
    print_engine_run("dma, read of 1", rd1);
    print_engine_run("dma, 1+1", wr1);
    print_engine_run("interrupt, write of 32", wi);
    print_engine_run("interrupt, read of 32", ri);
    bench.verdict("dma at the shortest lengths: a write of one on the transmit engine (its "
                  "completion, its count at zero), a read of one on the receive engine, and "
                  "a 1+1 on both - every byte exact at the far end and here",
                  w1.exact(1, 0) && w1.on_tx() && !w1.on_rx() && rd1.exact(0, 1) &&
                      rd1.on_rx() && !rd1.on_tx() && wr1.exact(1, 1) && wr1.on_tx() &&
                      wr1.on_rx());
    bench.verdict("interrupt at a long length touches no channel: a write of 32 and a read "
                  "of 32 through the engined host, neither channel's count moved nor its "
                  "vector entered, every byte exact",
                  wi.exact(32, 0) && !wi.on_tx() && !wi.on_rx() && wi.untouched() &&
                      ri.exact(0, 32) && !ri.on_tx() && !ri.on_rx() && ri.untouched());

    // 6. A HALF THE ENGINE CANNOT CARRY, under dma: where DMA1 keeps to
    //    64 KB, the CH32V303, a write from flash across 0x0801 0000, which
    //    the engine refuses (ch32vx03/dma.hpp). It completes on the event
    //    vector.
    if constexpr (dma1_bounded_to_64k) {
        const auto* across = reinterpret_cast<const uint8_t*>(0x0800FFF8UL);
        const EngineRun wx = engine_run(across, 16, 0, 0xD8, I2cEngine::dma);
        print_engine_run("dma, write of 16 from flash across 64 KB", wx);
        bench.verdict("dma on a written half DMA1 refuses (across a 64 KB boundary on this "
                      "part): the write of 16 completes on the event vector, exact",
                      wx.exact(16, 0) && !wx.on_tx() && wx.left6 == count_sentinel);
    } else {
        print(serial, "  no 64 KB rule on this part's DMA1: a span across it is the engine's",
              crlf);
    }

    // 7. dma ON A HOST WITH NO ENGINES: answered i2c_rejected inside
    //    start(), nothing on the wire, against a far target counting its
    //    address matches; the write that follows is its one match.
    twilink::Params z{};
    z.count = 64;
    z.ms = 250;
    z.addr = twilink::dut_addr;
    if (peer_act(Op::serve, z)) {
        uint8_t zw[2] = {0x3C, 0xC3};
        Host::Request named{};
        named.addr = twilink::dut_addr;
        named.tx = lend<Lease::reply>(static_cast<const uint8_t*>(zw));
        named.tx_len = 2;
        named.speed = link_speed;
        named.engine = I2cEngine::dma;
        host_done = false;
        const bool sync = Host::start(named);
        const uint8_t st = Host::status();
        const bool quiet = !host_done && !H::busy();
        const uint8_t next = host_tenure(twilink::dut_addr, zw, 2, nullptr, 0, link_speed);
        settle_ms(300);
        twilink::Report zr{};
        const bool zrep = peer_report(zr);
        print(serial, "  dma on the plain host: ", sync ? "refused at start()" : "STARTED", " ",
              st, "; then the same write on its default ", next, "; peer: addr_hits=",
              zr.addr_hits, " count=", zr.count, " sum=", zr.sum, crlf);
        bench.verdict("dma on a host with no engines bound: i2c_rejected inside start(), "
                      "nothing on the wire, and the next request exact - the far target's "
                      "one address match its two bytes",
                      sync && st == i2c_rejected && quiet && next == i2c_ok && zrep &&
                          zr.addr_hits == 1u && zr.count == 2u && zr.sum == 0x3Cu + 0xC3u);
    } else {
        bench.verdict("the peer accepted the serve for the plain host's refusal", false);
    }

    // 8. THE PROTOCOL'S EDGES UNDER dma: the address refused (a write and a
    //    read to an address nobody answers), and the third byte of six
    //    refused by the far target with the write on the transmit engine.
    //    The repeated START between two halves on the engines is 2. and 5.
    dma_host_up();
    const uint8_t na_w = dma_tenure(nobody_addr, tx_buf, 4, nullptr, 0, link_speed);
    const uint8_t na_r = dma_tenure(nobody_addr, nullptr, 0, rx_buf, 4, link_speed);
    dma_host_down();
    twilink::Params n3{};
    n3.count = 16;
    n3.ms = 250;
    n3.addr = twilink::dut_addr;
    n3.nack_at = 3;
    uint8_t nd = no_answer;
    uint32_t nd_ch6 = 0;
    if (peer_act(Op::serve, n3)) {
        dma_host_up();
        ch6_entries = 0;
        nd = dma_tenure(twilink::dut_addr, tx_buf, 6, nullptr, 0, link_speed);
        nd_ch6 = ch6_entries;
        dma_host_down();
        settle_ms(300);
    }
    const uint8_t after = host_tenure(twilink::command_addr, nullptr, 0, nullptr, 0, link_speed);
    print(serial, "  dma's edges: nobody's address ", na_w, " (write) and ", na_r,
          " (read); the third byte of six refused ", nd, " (", nd_ch6,
          " transmit entries); the next tenure ", after, crlf);
    bench.verdict("under dma an address nobody answers is i2c_nack_addr for a write and a "
                  "read, a refused third byte of six on the transmit engine i2c_nack_data, "
                  "and the bus is the next tenure's",
                  na_w == i2c_nack_addr && na_r == i2c_nack_addr && nd == i2c_nack_data &&
                      after == i2c_ok);
}

// ===========================================================================
// h - the kernel against the peer
// ===========================================================================

namespace kl {

constexpr uint32_t bus_timeout_ticks = ticks_from_ms<P>(20);
using I2cArb = I2cBus<Host, P, 4, BusPassThrough, bus_timeout_ticks>;
/// The arbiter with no per-bus timeout, `timeout_ticks` 0: letter t's alone.
using I2cArbUntimed = I2cBus<Host, P, 4>;

uint8_t out_a[4];
uint8_t out_b[4];

class Probe {
public:
    using Event = std::variant<I2cDone, SleepVote>;
    static inline EventQueue<Event, 12, P> queue;
    static inline uint8_t replies[8];
    static inline uint8_t n = 0;
    static inline uint8_t rejected = 0;
    static inline uint8_t votes = 0;
    static inline bool last_vote = false;

    static void init() { clear_tally(); }
    static void clear_tally() {
        n = 0;
        rejected = 0;
        votes = 0;
        last_vote = false;
    }

    static void dispatch(const Event& e) {
        brio::match(
            e,
            [](const I2cDone& d) {
                if (n < 8u) {
                    replies[n] = d.status;
                }
                ++n;
                if (d.status == i2c_rejected) {
                    ++rejected;
                }
            },
            [](const SleepVote& v) {
                ++votes;
                last_vote = v.ok;
            });
    }
};

using BusKernel = std::conditional_t<selection_carries(test_letters, 't'), Tenuto<P, Probe, I2cArb, I2cArbUntimed>,
                                     Tenuto<P, Probe, I2cArb>>;

void pump() {
    TimeEvents<P>::process();
    while (BusKernel::step()) {
        TimeEvents<P>::process();
    }
}

void pump_until(uint8_t want, uint32_t ms) {
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < ms) {
        pump();
        if (Probe::n >= want) {
            break;
        }
    }
    pump();
}

void drain(uint32_t ms) {
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < ms) {
        pump();
    }
}

Host::Request request(uint8_t addr, const uint8_t* tx) {
    Host::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = 4;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.rx_len = 0;
    r.speed = I2cSpeed::fast_400k;
    r.reply = reply_to<Probe, I2cDone>();
    return r;
}

}  // namespace kl

void fill_pattern(uint8_t* p, uint16_t n, uint8_t seed) {
    for (uint16_t i = 0; i < n; ++i) {
        p[i] = static_cast<uint8_t>(seed + i * 7u + (i >> 3));
    }
}

void th_kernel() {
    if (!need_peer()) {
        return;
    }
    twilink::Params a{};
    a.count = 512;   // never reached: the deadline is the exit
    a.ms = 900;
    a.addr = twilink::dut_addr;
    a.seed = 0x70;
    a.pattern = twilink::pattern_counting;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve the kernel letter drives", false);
        return;
    }

    kl::BusKernel::init_all();
    bus_ao_live = true;

    fill_pattern(kl::out_a, 4, 0x01);
    fill_pattern(kl::out_b, 4, 0x02);
    for (uint8_t i = 0; i < 4u; ++i) {
        post<kl::I2cArb>(
            kl::request((i == 2u) ? nobody_addr : twilink::dut_addr, kl::out_a));
    }
    kl::pump_until(4, 400);
    print(serial, "  four queued tenures: replies ", kl::Probe::n, " [", kl::Probe::replies[0],
          " ", kl::Probe::replies[1], " ", kl::Probe::replies[2], " ", kl::Probe::replies[3],
          "]", crlf);
    bench.verdict("four tenures through I2cBus against a SECOND CHIP, four replies - "
                  "util/i2c_bus.hpp and util/bus_master.hpp with not one line changed for "
                  "this architecture",
                  kl::Probe::n == 4u);
    bench.verdict("... in order, with the NACK from an address nobody answers delivered IN "
                  "ITS PLACE as a reply",
                  kl::Probe::replies[0] == i2c_ok && kl::Probe::replies[1] == i2c_ok &&
                      kl::Probe::replies[2] == i2c_nack_addr &&
                      kl::Probe::replies[3] == i2c_ok);

    kl::Probe::clear_tally();
    for (uint8_t i = 0; i < 6u; ++i) {
        post<kl::I2cArb>(kl::request(twilink::dut_addr, kl::out_b));
    }
    kl::pump_until(6, 400);
    print(serial, "  six posted into a four-deep queue: replies ", kl::Probe::n,
          ", rejected ", kl::Probe::rejected, crlf);
    bench.verdict("the arbiter rejects what it cannot queue, immediately",
                  kl::Probe::rejected != 0u);
    bench.verdict("... and every request is still answered exactly once", kl::Probe::n == 6u);

    kl::drain(100);
    kl::Probe::clear_tally();
    post<kl::I2cArb>(PrepareSleep{
        .depth = SleepDepth::standby,
        .reply = reply_to<kl::Probe, SleepVote>(),
    });
    kl::pump();
    bench.verdict("an IDLE bus votes for the sleep",
                  kl::Probe::votes == 1u && kl::Probe::last_vote);
    kl::Probe::clear_tally();
    post<kl::I2cArb>(kl::request(twilink::dut_addr, kl::out_a));
    post<kl::I2cArb>(PrepareSleep{
        .depth = SleepDepth::standby,
        .reply = reply_to<kl::Probe, SleepVote>(),
    });
    kl::pump();
    kl::drain(150);
    print(serial, "  the vote from a BUSY bus: ", kl::Probe::votes, " vote(s), last ",
          kl::Probe::last_vote ? "yes" : "no", crlf);
    bench.verdict("a BUSY bus votes against it",
                  kl::Probe::votes == 1u && !kl::Probe::last_vote);

    // ---- THE CLOCK HELD past the limit, by the OTHER BOARD ----
    // The F1 lineage's I2C has no clock-low time-out outside SMBus mode,
    // so the one thing that can answer a client holding SCL is the
    // arbiter's own per-bus limit.
    bus_ao_live = false;
    settle_ms(400);
    link_ready();
    twilink::Params held{};
    held.count = 16;
    held.ms = 300;
    held.addr = twilink::dut_addr;
    held.hold_us = 45'000;
    const bool armed_clock = peer_act(Op::serve, held);
    bus_ao_live = true;
    if (!armed_clock) {
        bench.verdict("the peer accepted the 45 ms stretch", false);
        bus_ao_live = false;
        return;
    }
    kl::drain(5);
    kl::Probe::clear_tally();
    const uint8_t stale_before = kl::I2cArb::stale_events();
    post<kl::I2cArb>(kl::request(twilink::dut_addr, kl::out_a));
    const uint32_t t1 = Ticker::ticks();
    kl::pump_until(1, 400);
    const uint32_t took = Ticker::ticks() - t1;
    print(serial, "  the tenure into a held CLOCK answered ", kl::Probe::n, " with status ",
          kl::Probe::replies[0], " after ", took, " ms (limit 20, hold 45); SCL at the "
          "reply: ", SclPin::read() ? "high" : "LOW", crlf);
    // THE BOUND, in whole ticks from t1: the arbiter arms its timeout as it
    // dispatches the request, in pump_until's first turn, deadline its
    // tick plus 20 (kernel/time_event.hpp: a delay of N ticks matures on
    // the first turn whose tick count has reached the deadline), so never
    // under 20; one tick more if that first dispatch fell past a tick, and
    // one more if the turn that serves the timeout, recover() and the reply
    // crosses one (microseconds of work): 20 to 22.
    constexpr uint32_t limit_ticks = kl::bus_timeout_ticks;
    bench.verdict("a client holding the CLOCK past the limit is answered i2c_timeout ON THE "
                  "ARBITER'S CLOCK, 20 to 22 ticks after the post - the one wedge this silicon "
                  "cannot answer by itself",
                  kl::Probe::n == 1u && kl::Probe::replies[0] == i2c_timeout &&
                      took >= limit_ticks && took <= limit_ticks + 2u);
    kl::drain(100);
    bus_ao_live = false;
    settle_ms(400);
    link_ready();
    twilink::Params after{};
    after.count = 64;
    after.ms = 250;
    after.addr = twilink::dut_addr;
    after.seed = 0x91;
    const bool re = peer_act(Op::serve, after);
    bus_ao_live = true;
    kl::drain(20);
    kl::Probe::clear_tally();
    post<kl::I2cArb>(kl::request(twilink::dut_addr, kl::out_a));
    kl::pump_until(1, 300);
    print(serial, "  after the clock came back: replies ", kl::Probe::n, " status ",
          kl::Probe::replies[0], ", stale events ",
          kl::I2cArb::stale_events() - stale_before, crlf);
    bench.verdict("the recover()ed engine carries the next tenure to i2c_ok through the same "
                  "arbiter",
                  re && kl::Probe::n == 1u && kl::Probe::replies[0] == i2c_ok);
    bus_ao_live = false;
    settle_ms(300);
    host_ready();
}

// ===========================================================================
// i - arbitration, and this board as the client
// ===========================================================================

/// A START CONDITION BY HAND: SDA pulled low from the port while SCL is
/// released high. Both ends' BUSY follows the WIRE (19.12.7), so this is
/// what opens the rendezvous window - and nothing but a STOP closes it.
void inject_start() { SdaPin::output(false, PinDrive::open_drain); }

/// AND THE STOP THAT CLOSES IT: SDA given back to the peripheral, so it
/// rises while SCL is still high. BUSY clears at both ends, and every
/// START that was set while the bus was busy leaves together.
void inject_stop() { SdaPin::function(PinDrive::open_drain); }

/// The rendezvous with no tenure of this board's own: the window is
/// opened, held for `us`, and closed - which is all the peer's host
/// action needs to arm and go.
void hold_bus_busy(uint16_t us) {
    inject_start();
    brio::spin_us<Ruler>(us);
    inject_stop();
}

/// ONE TENURE RACED ON ONE STOP, which is where two controllers' STARTs can
/// meet: this board makes a START condition by hand, gives the peer time to
/// see BUSY, makes the STOP that frees the bus and calls start() at once;
/// the peer, a CH32 that watches the pads, sets its START on the same STOP.
/// Neither start() is written inside the window: a host reads the wire
/// first and answers a busy bus or a held line from start()
/// (util/i2c_bus.hpp), so a START is never parked behind the hand-made one.
/// Both read the wire free after the STOP, and the wired-AND decides
/// between the two STARTs that follow.
template <typename HostT = Host>
uint8_t arb_tenure(uint8_t addr, const uint8_t* tx, uint8_t len, uint16_t lead_us) {
    typename HostT::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = len;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.rx_len = 0;
    r.speed = link_speed;
    r.engine = engine_of<HostT>;
    host_done = false;
    host_isr_entries = 0;
    inject_start();
    brio::spin_us<Ruler>(lead_us);
    inject_stop();
    const bool sync = HostT::start(r);
    if (sync) {
        return HostT::status();
    }
    if (!brio::wait_ticks<P>([] { return host_done; }, tenure_bound_ms)) {
        print(serial, "    the race never answered: STAR1=", hex(H::status1()), " STAR2=",
              hex(H::status2()), " CTLR1=", hex(H::regs().CTLR1), " SCL=",
              SclPin::read() ? "high" : "LOW", crlf);
        (void)HostT::recover();
        return no_answer;
    }
    return HostT::status();
}

/// THE ATTEMPTS A RACE MAY TAKE. Both hosts start after the window's one
/// STOP, each reading the wire first (util/i2c_bus.hpp): when one host's START
/// lands before the other has read the wire, the other answers i2c_bus_busy or
/// i2c_line_held and nothing races - a miss, not a fault - and a round where
/// both tenures ran one after the other with no loss is a miss too. The miss
/// rate of this staging is not yet measured: the letter prints its rounds and
/// misses, from which the attempts are to be derived as the CH32V00x suite
/// derives its five. Until then eight, so a miss rate up to one half fails a
/// round with odds of 1/256 - the figure the first runs replace.
constexpr uint8_t arb_attempts = 8;

/// Did a round race? False for a miss (arb_attempts' comment).
bool arb_missed(uint8_t st, bool rep, const twilink::Report& r) {
    if (st == i2c_bus_busy || st == i2c_line_held ||
        (rep && (r.mstatus == i2c_bus_busy || r.mstatus == i2c_line_held))) {
        return true;
    }
    const bool peer_lost = rep && (r.flags & twilink::report_arblost) != 0u;
    return st != i2c_arb_lost && !peer_lost;
}

void ti_arbitration() {
    if (!need_peer()) {
        return;
    }
    uint16_t race_rounds = 0;
    uint16_t race_misses = 0;

    // ---- both hosts racing, in both directions ----
    struct Round {
        uint8_t dut_target;   ///< where THIS board's controller aims
        uint8_t peer_target;  ///< where the peer's aims
        bool dut_should_lose;
        const char* name;
    };
    const Round rounds[] = {
        {twilink::command_addr, twilink::dut_addr, true,
         "this board -> 0x6B against the peer -> 0x2C (this board must lose)"},
        {twilink::low_addr, twilink::dut_addr, false,
         "this board -> 0x11 against the peer -> 0x2C (the peer must lose)"},
    };
    uint8_t as_expected = 0;
    for (uint8_t i = 0; i < 2u; ++i) {
        uint8_t st = 0xEE;
        twilink::Report r{};
        bool rep = false;
        for (uint8_t attempt = 0; attempt < arb_attempts; ++attempt) {
            twilink::Params a{};
            a.ms = 600;
            a.addr = twilink::dut_addr;
            a.target = rounds[i].peer_target;
            a.count = 4;
            a.seed = 0x40;
            a.aux16 = 120;   // the lead-in after BUSY, microseconds
            if (!peer_act(Op::arb, a)) {
                bench.verdict("the peer accepted the arbitration command", false);
                return;
            }
            host_ready();
            for (uint8_t k = 0; k < 5; ++k) {
                tx_buf[k] = static_cast<uint8_t>(0xD0u + k);
            }
            st = arb_tenure(rounds[i].dut_target, tx_buf, 5, 350);
            settle_ms(700);
            r = twilink::Report{};
            rep = peer_report(r);
            ++race_rounds;
            if (!arb_missed(st, rep, r)) {
                break;
            }
            ++race_misses;
            print(serial, "    no race (this board ", st, ", the peer ", r.mstatus, "), again", crlf);
        }
        const bool dut_lost = st == i2c_arb_lost;
        const bool peer_lost = rep && (r.flags & twilink::report_arblost) != 0u;
        print(serial, "  ", rounds[i].name, crlf, "    this board: status=", st,
              "; peer: flags=", hex(r.flags), " ran=",
              (rep && (r.flags & twilink::report_host_ran) != 0u) ? 1 : 0, " mstatus=",
              r.mstatus, crlf);
        if (rounds[i].dut_should_lose ? dut_lost : (!dut_lost && peer_lost)) {
            ++as_expected;
        }
        if (rounds[i].dut_should_lose) {
            bench.verdict("aiming at the HIGHER address, this controller loses the wired-AND "
                          "and reports i2c_arb_lost - the hardware released the bus and the "
                          "engine says so",
                          dut_lost);
        } else {
            bench.verdict("aiming at the LOWER address, this controller keeps the bus: its "
                          "own address went out (nobody answers 0x11, so the tenure ends "
                          "nack_addr) and it is the PEER that reports the loss",
                          !dut_lost && st == i2c_nack_addr && peer_lost);
        }
    }
    print(serial, "  ", as_expected, " of 2 rounds went as the wired-AND prescribes; races ", race_rounds,
          " rounds, ", race_misses, " missed (the rate arb_attempts is to be derived from)", crlf);
    bench.verdict("arbitration was observed in BOTH directions - which board aims at the "
                  "lower address decides the winner, and both ends report it",
                  as_expected == 2u);

    // ---- the losing round again through the DMA host, under dma: the
    // write of five named for the transmit engine, the bus lost in the
    // address byte, before the engine is started ----
    {
        uint8_t st = 0xEE;
        twilink::Report r{};
        bool rep = false;
        for (uint8_t attempt = 0; attempt < arb_attempts; ++attempt) {
            twilink::Params a{};
            a.ms = 600;
            a.addr = twilink::dut_addr;
            a.target = twilink::dut_addr;
            a.count = 4;
            a.seed = 0x40;
            a.aux16 = 120;
            if (!peer_act(Op::arb, a)) {
                bench.verdict("the peer accepted the arbitration command (dma)", false);
                return;
            }
            dma_host_up();
            for (uint8_t k = 0; k < 5; ++k) {
                tx_buf[k] = static_cast<uint8_t>(0xD0u + k);
            }
            st = arb_tenure<DmaHost>(twilink::command_addr, tx_buf, 5, 350);
            dma_host_down();
            settle_ms(700);
            r = twilink::Report{};
            rep = peer_report(r);
            ++race_rounds;
            if (!arb_missed(st, rep, r)) {
                break;
            }
            ++race_misses;
            print(serial, "    no race under dma (this board ", st, ", the peer ", r.mstatus, "), again", crlf);
        }
        print(serial, "  races so far: ", race_rounds, " rounds, ", race_misses, " missed", crlf);
        print(serial, "  the DMA host under dma -> 0x6B against the peer -> 0x2C: status=", st,
              "; peer: flags=", hex(r.flags), crlf);
        bench.verdict("under dma the DMA host aiming at the HIGHER address loses the wired-AND "
                      "and reports i2c_arb_lost, as the event vector's path does",
                      st == i2c_arb_lost && rep);
    }

    // ---- THIS BOARD AS THE CLIENT of the peer's own controller ----
    link_ready();
    twilink::Params c{};
    c.ms = 800;
    c.addr = twilink::dut_addr;
    c.target = twilink::dut_addr;
    c.count = 6;
    c.seed = 0xB0;
    c.aux16 = 400;   // time for this end to put its client up
    if (!peer_act(Op::arb, c)) {
        bench.verdict("the peer accepted the host command that addresses this board", false);
        return;
    }
    // The host goes away and the client takes the pads; the peer is
    // waiting for the bus to go busy, which this end then makes by hand.
    Host::release();
    client_live = true;
    const bool up = Client::init(clock, {.own = twilink::dut_addr},
                                 {.no_stretch = false, .interrupts = false});
    hold_bus_busy(400);

    // THE STOP EVENTS ARE COUNTED BY WHEN THEY COME. Before the address
    // match: the STOP hold_bus_busy() makes by hand, which raises STOPF on
    // this target though nobody addressed it (a START condition, no clock,
    // a STOP). Between the match and the last byte: none should come.
    // Behind the last byte: the tenure's own, and the polling goes on for
    // two more ticks - a millisecond at least, a hundred bit periods at
    // 100 kHz - so that a second event for the same tenure is counted too.
    // Every count stops at 255 rather than wrap, so a flag that never
    // clears cannot read as one.
    const auto bump = [](uint8_t& v) {
        if (v != 0xFFu) {
            ++v;
        }
    };
    uint8_t got[16];
    uint8_t n_got = 0;
    uint8_t hits = 0;
    uint8_t stops_before = 0;
    uint8_t stops_mid = 0;
    uint8_t stops_after = 0;
    uint32_t closed_at = 0;
    bool wrote_to_us = false;
    // The two pads from the moment the last byte is taken, one sample a
    // loop turn and the span timed as a whole: at 96 MHz a turn is about
    // 0.36 to 0.38 us (the figure is printed), so 96 turns cover some
    // 35 us, past the 10 us the far STOP takes at 100 kHz.
    static constexpr uint8_t n_samples = 96;
    uint8_t samples[n_samples];
    uint32_t sample_cycles = 0;
    bool sampled = false;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 900u) {
        if (stops_after != 0u && Ticker::millis() - closed_at >= 2u) {
            break;
        }
        const I2cClientEvent e = Client::service();
        if (e == I2cClientEvent::addressed) {
            bump(hits);
            wrote_to_us = !Client::host_reads();
        } else if (e == I2cClientEvent::byte_received) {
            const uint8_t v = Client::take();
            if (n_got < sizeof got) {
                got[n_got] = v;
            }
            bump(n_got);
            if (n_got == c.count && !sampled) {
                sampled = true;
                const uint32_t s0 = Ticker::cycles();
                for (uint8_t k = 0; k < n_samples; ++k) {
                    samples[k] = static_cast<uint8_t>((SclPin::read() ? 1u : 0u) |
                                                      (SdaPin::read() ? 2u : 0u));
                }
                sample_cycles = Ticker::cycles() - s0;
            }
        } else if (e == I2cClientEvent::stop) {
            if (hits == 0u) {
                bump(stops_before);
            } else if (n_got < c.count) {
                bump(stops_mid);
            } else {
                if (stops_after == 0u) {
                    closed_at = Ticker::millis();
                }
                bump(stops_after);
            }
        } else if (Client::host_nacked()) {
            Client::clear_nack();
        }
    }
    const uint32_t waited_ms = Ticker::millis() - t0;
    // BUSY follows the wire and comes down when a STOP condition is
    // detected (19.12.7): down here, the far STOP was on the wire.
    const bool busy_left = (H::status2() & i2c_busy) != 0u;
    uint8_t mism = 0;
    for (uint8_t i = 0; i < n_got && i < c.count; ++i) {
        if (got[i] != twilink::pattern_value(twilink::pattern_counting, c.seed, i)) {
            ++mism;
        }
    }
    print(serial, "  as a CLIENT: init=", up ? 1 : 0, " address matches=", hits, " bytes=",
          n_got, " mism=", mism, " STOP events: ", stops_before, " before the match, ",
          stops_mid, " between it and the last byte, ", stops_after, " behind the last byte, in ",
          waited_ms, " ms; BUSY ", busy_left ? "STANDING" : "down", "; first=",
          n_got != 0u ? hex(got[0]) : hex(uint8_t{0}), crlf);
    if (sampled) {
        // PRINTED, not judged: a tick's handler running inside the span
        // stretches the samples around it, and the STOP's verdicts are the
        // event count and BUSY.
        const uint32_t sample_ns = cycles_to_ns(sample_cycles) / n_samples;
        uint8_t scl_at = n_samples;
        uint8_t sda_at = n_samples;
        for (uint8_t k = 0; k < n_samples; ++k) {
            if (scl_at == n_samples && (samples[k] & 1u) != 0u) {
                scl_at = k;
            }
            if (sda_at == n_samples && (samples[k] & 2u) != 0u) {
                sda_at = k;
            }
        }
        print(serial, "  the far host's STOP on the pads, from the last byte taken (a sample "
              "every ", sample_ns, " ns, ", n_samples, " of them): SCL=", samples[0] & 1u,
              " SDA=", (samples[0] >> 1) & 1u, " at first; SCL high ");
        if (scl_at < n_samples) {
            print(serial, "after ", scl_at * sample_ns, " ns");
        } else {
            print(serial, "never");
        }
        print(serial, ", SDA high ");
        if (sda_at < n_samples) {
            print(serial, "after ", sda_at * sample_ns, " ns", crlf);
        } else {
            print(serial, "never", crlf);
        }
    }
    // The peer's controller writes ONE tenure of c.count bytes (twi_link's
    // `arb` writes once), so every count is exact: one match, c.count bytes,
    // no STOP event among them and one behind them. The far host reports
    // its tenure complete when it requests the STOP, before the STOP is on
    // the wire, and the peer releases that host at once: the STOP event
    // here and BUSY down are its release() letting the STOP out before the
    // block goes (ch32vx03/i2c.hpp; docs/ch32vx03/i2c.md, "A tenure
    // completes before its STOP is on the wire").
    bench.verdict("the client answered its own address to a REAL controller on another "
                  "board, in a write tenure, once",
                  up && hits == 1u && wrote_to_us);
    bench.verdict("... and took exactly the bytes the peer's controller wrote, byte-exact, "
                  "with no STOP event among them and exactly one behind them",
                  n_got == c.count && mism == 0u && stops_mid == 0u && stops_after == 1u);
    bench.verdict("... and this target's BUSY is down after it: the far STOP was on the wire, "
                  "the far host released only once it had gone out",
                  !busy_left);
    bench.verdict("the START and STOP made by hand before the tenure, with no clock between "
                  "them, raised exactly one STOP event of their own before the match",
                  stops_before == 1u);
    Client::release();
    client_live = false;
    settle_ms(300);
    host_ready();
    bench.verdict("the command channel is back after the role swap", command(Op::ping));

    // ---- A TENURE THAT ADDRESSES NOBODY HERE, this board's target up ----
    // The same rendezvous, the peer's controller aiming at an address
    // nothing on this wire answers: a START, an address, its NACK and a
    // STOP pass this target by, and what it reports of them is counted.
    twilink::Params f{};
    f.ms = 800;
    f.addr = twilink::dut_addr;
    f.target = nobody_addr;
    f.count = 6;
    f.seed = 0xB0;
    f.aux16 = 400;
    if (!peer_act(Op::arb, f)) {
        bench.verdict("the peer accepted the host command that addresses nobody", false);
        return;
    }
    Host::release();
    client_live = true;
    const bool f_up = Client::init(clock, {.own = twilink::dut_addr},
                                   {.no_stretch = false, .interrupts = false});
    hold_bus_busy(400);
    uint8_t f_hits = 0;
    uint8_t f_bytes = 0;
    uint8_t f_stops_hand = 0;
    uint8_t f_stops_tenure = 0;
    // Four ticks, three milliseconds at least: the far tenure is a START,
    // nine clocks and a STOP, some 110 us at 100 kHz, right behind the
    // hand-made STOP. THE TWO STOPS ARE TOLD APART BY TIME: the hand-made
    // STOP's flag stands when hold_bus_busy() returns and the first poll
    // takes it about a microsecond later, and the tenure's STOP cannot come
    // before its START and nine clocks, 90 us; the split at 50 us falls
    // between the two.
    const uint32_t f_c0 = Ticker::cycles();
    const uint32_t f0 = Ticker::millis();
    while (Ticker::millis() - f0 < 4u) {
        const I2cClientEvent e = Client::service();
        if (e == I2cClientEvent::addressed) {
            bump(f_hits);
        } else if (e == I2cClientEvent::byte_received) {
            (void)Client::take();
            bump(f_bytes);
        } else if (e == I2cClientEvent::stop) {
            if (Ticker::cycles() - f_c0 < SysClock::hz / 20'000u) {
                bump(f_stops_hand);
            } else {
                bump(f_stops_tenure);
            }
        } else if (Client::host_nacked()) {
            Client::clear_nack();
        }
    }
    // BUSY down: the far tenure's STOP was on the wire, so no STOP event
    // means a STOP this target saw and did not flag.
    const bool f_busy_left = (H::status2() & i2c_busy) != 0u;
    Client::release();
    client_live = false;
    settle_ms(300);
    host_ready();
    twilink::Report fr{};
    const bool f_rep = peer_report(fr);
    print(serial, "  a tenure for 0x23, where nobody is, past this target: init=", f_up ? 1 : 0,
          " address matches=", f_hits, " bytes=", f_bytes, " STOP events: ", f_stops_hand,
          " for the hand-made STOP, ", f_stops_tenure, " for the tenure's; BUSY ",
          f_busy_left ? "STANDING" : "down", "; peer: flags=", hex(fr.flags), " mstatus=",
          fr.mstatus, crlf);
    bench.verdict("the far controller ran that tenure and met nobody (i2c_nack_addr)",
                  f_rep && (fr.flags & twilink::report_host_ran) != 0u &&
                      fr.mstatus == i2c_nack_addr);
    bench.verdict("this target, up at its own address, reported no match and no byte of it",
                  f_up && f_hits == 0u && f_bytes == 0u);
    bench.verdict("... and no STOP event for that tenure's STOP, which was on the wire (BUSY "
                  "down) behind an address nobody acknowledged - while the START and STOP made "
                  "by hand, no clock between them, raised their one",
                  f_stops_hand == 1u && f_stops_tenure == 0u && !f_busy_left);

    // The collision case (twi_link's `coll`, two clients on ONE address
    // with a third party reading) has no third party on this bench: an
    // instance is a host or a client, never both, so the two boards can
    // only ever be one of each. The document's gap list says so.
}

// ===========================================================================
// j - the flags, the vectors, the client's addresses, the PE cycle
// ===========================================================================

void tj_flags() {
    host_ready();

    // ---- the flags a tenure with nobody home raises, and their clears ----
    host_isr_entries = 0;
    error_isr_entries = 0;
    const uint8_t st = host_tenure(nobody_addr, nullptr, 0, nullptr, 0, link_speed);
    print(serial, "  a probe of an absent address: status=", st, ", event vector ",
          host_isr_entries, " entries, error vector ", error_isr_entries, ", STAR1=",
          hex(H::status1()), " STAR2=", hex(H::status2()), crlf);
    // Exact counts: SB is the event vector's one flag before the address's
    // acknowledge, and AF the error vector's one, which ends the tenure and
    // takes both vectors down with the STOP.
    bench.verdict("BOTH vectors carried the tenure, one entry each: the address went out on "
                  "the event one and the NACK came back on the error one",
                  st == i2c_nack_addr && host_isr_entries == 1u && error_isr_entries == 1u);
    bench.verdict("the error flags are write-zero-to-clear and the error path left none "
                  "standing",
                  (H::status1() & i2c_all_errors) == 0u);

    // AF by hand: set it, read it, clear it the way 19.12.6 says.
    H::regs().STAR1 = static_cast<uint16_t>(H::status1() | i2c_af);
    const bool af_settable = (H::status1() & i2c_af) != 0u;
    H::clear_errors(i2c_af);
    print(serial, "  AF written as a one: ", af_settable ? "stands" : "ignored",
          "; after the write-zero clear: ", (H::status1() & i2c_af) != 0u ? "stands" : "gone",
          crlf);
    bench.verdict("a status flag of this register is RW0: a one never sets it and a zero "
                  "clears it",
                  !af_settable && (H::status1() & i2c_af) == 0u);

    // ---- the client's own addresses, read back ----
    client_live = true;
    (void)Client::init(clock, {.own = twilink::dut_addr,
                               .second = twilink::shared_addr,
                               .general_call = true},
                       {.no_stretch = false, .interrupts = false});
    const uint16_t o1 = H::regs().OADDR1;
    const uint16_t o2 = H::regs().OADDR2;
    const bool gc = (H::regs().CTLR1 & i2c_engc) != 0u;
    print(serial, "  client: OADDR1=", hex(o1), " OADDR2=", hex(o2), " ENGC=", gc ? 1 : 0,
          " CTLR2=", hex(H::regs().CTLR2), " (the three interrupt enables down: this client "
          "is polled)",
          crlf);
    bench.verdict("the dual address and the general call are armed together, and a POLLED "
                  "client leaves all three interrupt enables down",
                  o1 == (twilink::dut_addr << 1) &&
                      o2 == (i2c_endual | (twilink::shared_addr << 1)) && gc &&
                      (H::regs().CTLR2 & (i2c_itevten | i2c_itbufen | i2c_iterren)) == 0u);

    // ---- THE PE CYCLE: what it drops and what it spares ----
    // A target transmitter is asked for one byte more than the
    // controller takes, and the chapter has no verb that throws the
    // loaded byte away. A PE cycle does - and the question a bench has
    // to answer is whether the address and the timing survive it.
    // ACK ACROSS A BARE PE CYCLE, PRINTED, NOT JUDGED: 19.12.1's sentence for
    // ACK is garbled ("when PE is set"), so whether the clear takes ACK down is
    // read here, with the resource's own verbs and no write-back - ACK up, PE
    // down, ACK read, PE up, ACK read - and then put back up. pe_cycle() writes
    // ACK back as it found it either way (the verdicts below).
    H::ack(true);
    H::disable();
    const bool ack_pe_down = (H::regs().CTLR1 & i2c_ack) != 0u;
    H::enable();
    const bool ack_pe_up = (H::regs().CTLR1 & i2c_ack) != 0u;
    H::ack(true);
    print(serial, "  a bare PE cycle over ACK=1: ACK=", ack_pe_down ? 1 : 0, " with PE down, ACK=",
          ack_pe_up ? 1 : 0, " with PE up again (no write-back)", crlf);

    const uint16_t ckcfgr_before = H::regs().CKCFGR;
    const uint16_t rtr_before = H::regs().RTR;
    const uint16_t ctlr2_before = H::regs().CTLR2;
    const bool txe_idle = Client::data_wanted();
    H::data(0x5A);
    const bool txe_loaded = Client::data_wanted();
    const bool dropped = Client::flush();
    const bool txe_after = Client::data_wanted();
    // PRINTED, NOT JUDGED: on a client nobody is addressing, TxE reads
    // down with or without a byte in DATAR (i2c.hpp, flush()), so neither
    // the flag nor flush()'s answer, which reads it, can say here whether
    // a byte was dropped; letter l judges the drop where it is real, after
    // a host's closing NACK. What flush()'s answer does say is whether its
    // PE cycle ran, which the verdict below asks: with no cycle every
    // register would be trivially what it was.
    print(serial, "  the transmit-empty flag of a client nobody is reading: ",
          txe_idle ? "up" : "down", " at rest, ", txe_loaded ? "up" : "down",
          " with a byte written into DATAR, ", txe_after ? "up" : "down",
          " after the PE cycle; flush() ",
          dropped ? "ran its PE cycle (TxE down)" : "found TxE up and did nothing", crlf);
    print(serial, "  across the PE cycle: OADDR1=", hex(H::regs().OADDR1), " CKCFGR=",
          hex(H::regs().CKCFGR), " RTR=", hex(H::regs().RTR), " CTLR2=",
          hex(H::regs().CTLR2), " ACK=", (H::regs().CTLR1 & i2c_ack) != 0u ? 1 : 0, crlf);
    bench.verdict("... and the PE cycle spares the configuration: the own address, both "
                  "timing registers and CTLR2 are what they were, and ACK is put back up",
                  dropped && H::regs().OADDR1 == o1 && H::regs().OADDR2 == o2 &&
                      H::regs().CKCFGR == ckcfgr_before && H::regs().RTR == rtr_before &&
                      H::regs().CTLR2 == ctlr2_before && (H::regs().CTLR1 & i2c_ack) != 0u);

    // ---- ... AND ACK AS THE PROGRAM LEFT IT ----
    // The same cycle over a client told acknowledge(false): 19.12.1 has PE clear
    // take ACK down (measured: the print above reads it down with PE up again), and the cycle must
    // write back what it found, not init()'s value. The
    // verdict asks flush() to have run its cycle - TxE reads down on a client
    // nobody is reading, as printed above - so a run in which no cycle ran fails
    // instead of passing on an ACK nothing touched.
    Client::acknowledge(false);
    const bool cycled = Client::flush();
    const bool ack_after = (H::regs().CTLR1 & i2c_ack) != 0u;
    Client::acknowledge(true);
    print(serial, "  acknowledge(false), then flush(): ", cycled ? "its PE cycle ran" : "NO PE CYCLE (TxE up)",
          ", ACK=", ack_after ? 1 : 0, " after it", crlf);
    bench.verdict("... and ACK LOWERED BY THE PROGRAM stays down across the cycle: acknowledge(false), flush() "
                  "ran its PE cycle, ACK reads 0 after it",
                  cycled && !ack_after);

    // ---- SMBus, with no SMBus device on the wire ----
    H::smbus(true, true);
    H::arp(true);
    const bool smbus_on = (H::regs().CTLR1 & i2c_smbus) != 0u &&
                          (H::regs().CTLR1 & i2c_smbtype) != 0u &&
                          (H::regs().CTLR1 & i2c_enarp) != 0u;
    H::pec(true);
    const bool pec_on = (H::regs().CTLR1 & i2c_enpec) != 0u;
    const uint8_t pec_value = H::pec_value();
    H::smbus(false);
    H::pec(false);
    H::arp(false);
    print(serial, "  SMBus mode, host type and ARP read back: ", smbus_on ? "yes" : "no",
          "; ENPEC: ", pec_on ? "yes" : "no", "; the PEC register reads ", hex(pec_value),
          " (no SMBus device on this bench - the bits are all that can be judged)", crlf);
    bench.verdict("the SMBus half of CTLR1 takes every bit the chapter gives it, and the "
                  "PEC register answers - what those bits DO needs a device this bench has "
                  "not got",
                  smbus_on && pec_on);
    Client::release();
    client_live = false;
    host_ready();
}

// ===========================================================================
// k - the stress
// ===========================================================================

void tk_stress() {
    if (!need_peer()) {
        return;
    }
    twilink::Params a{};
    a.count = 0;   // no early exit: the deadline alone ends the serve
    a.ms = 10'500;
    a.addr = twilink::dut_addr;
    a.seed = 0x10;
    a.pattern = twilink::pattern_counting;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the ten-second serve", false);
        return;
    }
    for (uint8_t i = 0; i < 16; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0x20u + i);
    }
    uint32_t tenures = 0, bytes = 0, bad = 0, mism = 0;
    // THE PEER'S COUNTING PATTERN ACROSS TENURES: its serve counts every
    // byte it puts on the wire through the whole action (the byte dropped
    // at each closing NACK given back, twi_peer.cpp), so each read
    // continues where the one before ended - the first at the seed. After
    // a tenure that was not whole the next read's first byte re-synchronizes,
    // and a byte off the sequence counts once and re-synchronizes too.
    uint8_t next = twilink::pattern_value(a.pattern, a.seed, 0);
    bool in_step = true;
    error_isr_entries = 0;
    console_drain();   // the ten seconds are the bus's, not the console's
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 10'000u) {
        for (uint8_t i = 0; i < 16; ++i) {
            rx_buf[i] = 0xEE;
        }
        const uint8_t ws = host_tenure(twilink::dut_addr, tx_buf, 16, nullptr, 0,
                                       I2cSpeed::fast_400k);
        const uint8_t rs = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 16,
                                       I2cSpeed::fast_400k);
        if (ws != i2c_ok || rs != i2c_ok) {
            ++bad;
            in_step = false;
        } else {
            bytes += 32u;
            if (!in_step) {
                next = rx_buf[0];
                in_step = true;
            }
            for (uint8_t i = 0; i < 16; ++i) {
                if (rx_buf[i] != next) {
                    ++mism;
                }
                next = static_cast<uint8_t>(rx_buf[i] + 1u);
            }
        }
        tenures += 2u;
    }
    const uint32_t took = Ticker::millis() - t0;
    settle_ms(800);
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  ", tenures, " tenures in ", took, " ms at 400 kHz: ", bytes,
          " bytes moved, ", bad, " tenures not i2c_ok, ", mism, " byte mismatches; the peer "
          "counted ", r.addr_hits, " address matches and ", r.count,
          " bytes (both its own 16-bit counters, wrapped), flags=", hex(r.flags), crlf);
    // The count is printed, not bounded: a pair that never answered would
    // be `bad`, so the verdict asks only that the ten seconds ran tenures.
    bench.verdict("ten seconds of back-to-back tenures at fast mode with not one failure at "
                  "this end",
                  bad == 0u && tenures != 0u);
    bench.verdict("... and every byte read continued the peer's counting pattern, read after "
                  "read",
                  mism == 0u && bytes != 0u);
    bench.verdict("... and the peer saw no bus error and no arbitration loss of its own",
                  rep && (r.flags & (twilink::report_buserr | twilink::report_arblost)) == 0u);
    bench.verdict("the command channel is unchanged after the stress", command(Op::ping));
}

// ===========================================================================
// r - the late repeated START, by name
// ===========================================================================
//
// THE ENGINE REQUESTS A WRITE-THEN-READ'S REPEATED START WHILE THE LAST
// WRITTEN BYTE STILL SHIFTS (ch32vx03/i2c.hpp's header), because a CH32
// target was measured losing that byte when the START came after BTF.
// This letter drives the OTHER order on purpose - the engine keeps no
// hook for it, so the tenure runs through the resource by hand, every
// flag polled - and asks the far end how many of the written bytes it
// received. The bytes written are 0x01, 0x02, 0x04 and 0x08, so the
// peer's running sum of what it received is also the SET of what it
// received. What a target does with the late START is the measurement:
// the letter judges nothing about it.

/// Poll STAR1 until a flag of `want` or an error flag rises: the word
/// seen, or zero when the bound ran out.
uint16_t await_star1(uint16_t want) {
    // 50 ms: a flag of a tenure at 100 kHz comes within a byte time (90 us)
    // unless a target stretches, and the far target here holds nothing.
    uint16_t s1 = 0;
    const bool came = brio::wait_until<Ruler>(
        [&] {
            s1 = H::status1();
            return (s1 & (want | i2c_errors)) != 0u;
        },
        50'000u);
    return came ? s1 : uint16_t{0};
}

/// A hand-driven tenure's failure in i2c_bus.hpp's words: the error flags
/// cleared and the STOP issued where the chapter leaves it to the host
/// (19.5) - an arbitration loss has released the bus already.
uint8_t by_hand_failed(uint16_t s1, bool on_address) {
    if (s1 == 0u) {
        return no_answer;
    }
    H::clear_errors(s1);
    if ((s1 & i2c_arlo) != 0u) {
        return i2c_arb_lost;
    }
    H::stop();
    if ((s1 & i2c_af) != 0u) {
        return on_address ? i2c_nack_addr : i2c_nack_data;
    }
    return i2c_bus_error;
}

/// Whether a polled wait ended on the flag it waited for, and not on an
/// error or on its bound.
bool arrived(uint16_t s1, uint16_t want) {
    return (s1 & i2c_errors) == 0u && (s1 & want) != 0u;
}

/**
 * ONE WRITE-THEN-READ IN THE ORDER THE ENGINE DOES NOT USE: the address
 * and every written byte on their flags (EVT5, EVT6, EVT8), then BTF
 * waited for - the last byte and its acknowledge done, this end holding
 * SCL low - and `hold_us` more, and only then the repeated START; behind
 * it a ONE-byte read by 19.3's procedure for one (ACK clear before ADDR is
 * cleared, STOP right after). The engine's two vectors are silenced for
 * the tenure, and host_ready() gives them back.
 */
uint8_t late_start_tenure(uint8_t addr, const uint8_t* w, uint8_t n, uint16_t hold_us,
                          uint8_t& got) {
    Pfic::disable(H::event_irq());
    Pfic::disable(H::error_irq());
    H::event_interrupt(false);
    H::buffer_interrupt(false);
    H::error_interrupt(false);
    H::clear_errors(i2c_all_errors);
    H::pos(false);
    H::ack(false);
    H::start();
    uint16_t s1 = await_star1(i2c_sb);
    if (!arrived(s1, i2c_sb)) {
        return by_hand_failed(s1, true);
    }
    H::data(static_cast<uint8_t>(addr << 1));
    s1 = await_star1(i2c_addr);
    if (!arrived(s1, i2c_addr)) {
        return by_hand_failed(s1, true);
    }
    (void)H::clear_addr();
    for (uint8_t i = 0; i < n; ++i) {
        s1 = await_star1(i2c_txe);
        if (!arrived(s1, i2c_txe)) {
            return by_hand_failed(s1, false);
        }
        H::data(w[i]);
    }
    // EVT8_2 - TxE and BTF, the last byte out and acknowledged - and only
    // now the repeated START.
    s1 = await_star1(i2c_btf);
    if (!arrived(s1, i2c_btf)) {
        return by_hand_failed(s1, false);
    }
    if (hold_us != 0u) {
        (void)delay_us(clock, hold_us);
    }
    H::start();
    s1 = await_star1(i2c_sb);
    if (!arrived(s1, i2c_sb)) {
        return by_hand_failed(s1, true);
    }
    H::data(static_cast<uint8_t>((addr << 1) | 1u));
    s1 = await_star1(i2c_addr);
    if (!arrived(s1, i2c_addr)) {
        return by_hand_failed(s1, true);
    }
    (void)H::clear_addr();
    H::stop();
    s1 = await_star1(i2c_rxne);
    if (!arrived(s1, i2c_rxne)) {
        return by_hand_failed(s1, false);
    }
    got = H::data();
    return i2c_ok;
}

void tr_late_start() {
    if (!need_peer()) {
        return;
    }
    // WHICH TARGET this is, in its own words: the high byte of the firmware
    // version names the peer's port (twi_link.hpp), the label the board.
    twilink::Frame f;
    if (query(Op::ident, f) && f.op == Op::ident_data && f.len == twilink::ident_size) {
        const auto id = twilink::get_ident(f.data);
        char label[9] = {};
        for (uint8_t i = 0; i < 8; ++i) {
            label[i] = id.label[i];
        }
        print(serial, "  the target: label '", label, "', fw ", hex(id.version),
              " (the high byte names the peer's port, twi_link.hpp)", crlf);
    }

    struct Order {
        bool by_hand;
        uint16_t hold_us;
        const char* name;
    };
    const Order orders[3] = {{true, 0, "the START after BTF, at once "},
                             {true, 20, "the START after BTF, +20 us  "},
                             {false, 0, "the engine's order (control) "}};
    const uint8_t w[4] = {0x01, 0x02, 0x04, 0x08};
    uint8_t reports = 0;
    uint8_t last_in[3] = {};
    uint8_t last_out[3] = {};
    for (uint8_t n = 1; n <= 4u; ++n) {
        for (uint8_t k = 0; k < 3u; ++k) {
            const Order& o = orders[k];
            host_ready();
            const PeerServe s = arm_serve(static_cast<uint8_t>(0x40u + 0x10u * k + n));
            uint8_t got = 0xEE;
            uint8_t st = no_answer;
            if (s.armed) {
                if (o.by_hand) {
                    st = late_start_tenure(twilink::dut_addr, w, n, o.hold_us, got);
                    // The STOP off the wire within a bit time; host_ready()
                    // re-initializes the block either way.
                    (void)brio::wait_until<Ruler>([] { return !H::stopping(); }, 1000u);
                    host_ready();
                } else {
                    rx_buf[0] = 0xEE;
                    st = host_tenure(twilink::dut_addr, w, n, rx_buf, 1, link_speed);
                    got = rx_buf[0];
                }
            }
            settle_ms(350);   // past the serve's own deadline: the peer is back
            twilink::Report r{};
            const bool rep = s.armed && peer_report(r);
            print(serial, "  ", n, n == 1u ? " byte,  " : " bytes, ", o.name, ": status ", st,
                  ", read ", hex(got));
            if (!rep) {
                print(serial, "; no report from the peer", crlf);
                continue;
            }
            ++reports;
            const bool last = (r.sum & (1u << (n - 1u))) != 0u;
            if (last) {
                ++last_in[k];
            } else {
                ++last_out[k];
            }
            print(serial, "; the target took ", r.aux0, " of ", n, " (the set ", hex(r.sum),
                  ", the last byte ", last ? "in" : "MISSING", "), ", r.addr_hits,
                  " address matches", crlf);
        }
    }
    for (uint8_t k = 0; k < 3u; ++k) {
        print(serial, "  ", orders[k].name, ": the last byte in ", last_in[k], " and MISSING ",
              last_out[k], " of the four counts", crlf);
    }
    bench.verdict("the peer answered - the counts above name its target as losing the last "
                  "written byte before a late repeated START or not, and neither answer is "
                  "judged",
                  reports != 0u);
}

// ===========================================================================
// l..q - the subjects a second chip on the wire judges
// ===========================================================================
//
// Letters l to q run against the peer like every letter above: the
// chip's I2C2 reaches no wire on the desk this suite is written for (its
// pads PB10/PB11 carry a serial link there), so every far end below is
// the peer's - a target the core under test does not serve, polled by
// its own core, or a controller of its own.

/// THIS BOARD'S SECOND ADDRESS (dual addressing) for letter l: no letter
/// of the single-board half sends it, and it is neither the command
/// address nor one the peer takes.
constexpr uint8_t dut_second = 0x4B;
static_assert(dut_second != twilink::command_addr && dut_second != twilink::dut_addr &&
                  dut_second != twilink::low_addr && dut_second != twilink::deaf_addr &&
                  dut_second != twilink::shared_addr && dut_second != nobody_addr,
              "the second address is one nobody else on this bus answers");

/// What this board's POLLED target did while the peer's controller
/// addressed it: the bytes it took, the ones its shifter asked for, and
/// the events that framed them.
struct TargetLog {
    uint8_t in[16];
    uint8_t in_n;
    uint8_t served;
    uint8_t addressed;
    uint8_t reads;
    uint8_t second;
    uint8_t general;
    uint8_t stops;
    uint8_t nacks;
    uint8_t flushed;
};

/// The rendezvous of every peer host action (twi_link.hpp's `arb` and
/// `host_read`): the plain host gone, this board's target up at its own
/// address - and at the second one and the general call when asked - and
/// the bus made busy by hand and freed, the STOP on which the peer's
/// controller starts. Then the target is POLLED until `tenures` read or
/// write tenures have closed or the bound runs out. A read tenure gives
/// `seed`, `seed + 1`, ... from its first byte, the pattern the peer
/// checks.
TargetLog serve_live(uint8_t tenures, uint8_t seed, uint32_t bound_ms);

TargetLog serve_peer_host(bool dual, uint8_t tenures, uint8_t seed, uint32_t bound_ms) {
    Host::release();
    client_live = true;
    (void)Client::init(clock,
                       dual ? I2cAddressConfig{.own = twilink::dut_addr,
                                               .second = dut_second,
                                               .general_call = true}
                            : I2cAddressConfig{.own = twilink::dut_addr},
                       {.no_stretch = false, .interrupts = false});
    const TargetLog log = serve_live(tenures, seed, bound_ms);
    Client::release();
    client_live = false;
    return log;
}

/// The rendezvous and the polled serve of serve_peer_host(), over a target
/// the caller has already brought up and leaves up: letter m's, whose
/// target is carried across a clock round with no init() between.
TargetLog serve_live(uint8_t tenures, uint8_t seed, uint32_t bound_ms) {
    TargetLog log{};
    hold_bus_busy(400);
    uint8_t pos = 0;
    uint8_t closed = 0;
    // A tenure is OPEN from its address match to its close - a read's
    // NACK, a write's STOP. The hand-made STOP above raised STOPF on this
    // target too (letter b) and closes nothing.
    bool open = false;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < bound_ms && closed < tenures) {
        if (Client::data_ready()) {
            const uint8_t v = Client::take();
            if (log.in_n < sizeof log.in) {
                log.in[log.in_n] = v;
            }
            ++log.in_n;
            continue;
        }
        if (Client::addressed()) {
            ++log.addressed;
            open = true;
            if (Client::answer_address()) {
                ++log.reads;
                pos = 0;
            }
            if (Client::second_address_matched()) {
                ++log.second;
            }
            if (Client::general_call_matched()) {
                ++log.general;
            }
            continue;
        }
        if (Client::host_nacked()) {
            // A read tenure's close: the byte the shifter asked for beyond
            // the NACK is dropped, and the peer's STOP follows.
            Client::clear_nack();
            ++log.nacks;
            if (Client::flush()) {
                ++log.flushed;
            }
            if (open) {
                ++closed;
                open = false;
            }
            continue;
        }
        if (Client::data_wanted() && log.reads > log.nacks) {
            Client::give(twilink::pattern_value(twilink::pattern_counting, seed, pos));
            ++pos;
            ++log.served;
            continue;
        }
        if (Client::stop_seen()) {
            Client::clear_stop();
            ++log.stops;
            if (open) {
                ++closed;   // a write tenure closes on its STOP
                open = false;
            }
            continue;
        }
        const uint16_t errs = static_cast<uint16_t>(H::status1() & i2c_errors & ~i2c_af);
        if (errs != 0u) {
            H::clear_errors(errs);
        }
    }
    return log;
}

// ---------------------------------------------------------------------------
// l - this board's target under the peer's controller
// ---------------------------------------------------------------------------

void tl_target() {
    if (!need_peer()) {
        return;
    }

    // ---- THE SECOND ADDRESS, written by the peer, and THE GENERAL CALL ----
    // The peer's host refuses address 0x00 as every host does
    // (util/i2c_bus.hpp): commanded to write the general call at this
    // board's target - the general call armed here - it answers
    // i2c_rejected in its report and nothing reaches this target.
    const uint8_t w_seed = 0x21;
    struct Aim {
        uint8_t target;
        const char* name;
    };
    const Aim aims[2] = {{dut_second, "the second address"}, {0x00, "the general call"}};
    uint8_t hits[2] = {};
    bool bytes_ok[2] = {};
    uint8_t matches[2] = {};
    uint8_t host_st[2] = {0xFF, 0xFF};
    for (uint8_t k = 0; k < 2u; ++k) {
        link_ready();
        twilink::Params a{};
        a.ms = 800;
        a.addr = twilink::dut_addr;
        a.target = aims[k].target;
        a.count = 2;
        a.seed = w_seed;
        a.aux16 = 400;   // time for this end to put its target up
        if (!peer_act(Op::arb, a)) {
            bench.verdict("the peer accepted the host command that addresses this board", false);
            return;
        }
        const TargetLog log = serve_peer_host(true, 1, 0, 900);
        hits[k] = k == 0u ? log.second : log.general;
        matches[k] = log.addressed;
        bytes_ok[k] = log.in_n == 2u && log.in[0] == w_seed &&
                      log.in[1] == static_cast<uint8_t>(w_seed + 1u) && log.addressed == 1u;
        print(serial, "  ", aims[k].name, " (", hex(aims[k].target), "): ", log.addressed,
              " match(es), DUALF ", log.second, ", GENCALL ", log.general, ", ", log.in_n,
              " byte(s) taken, ", log.stops, " STOP(s)", crlf);
        settle_ms(200);
        host_ready();
        twilink::Report r{};
        if (peer_report(r)) {
            host_st[k] = r.mstatus;
        }
        print(serial, "  the peer's host status ", host_st[k], crlf);
    }
    host_ready();
    bench.verdict("the second address opens a write tenure on this board's target from ANOTHER "
                  "CHIP's controller, the bytes taken exact, and the target says it matched "
                  "(DUALF)",
                  hits[0] == 1u && bytes_ok[0] && host_st[0] == i2c_ok);
    bench.verdict("the general call commanded of the peer's host is refused there "
                  "(i2c_rejected), and this target, the general call armed, matches nothing",
                  host_st[1] == i2c_rejected && matches[1] == 0u && hits[1] == 0u);

    // ---- THE TARGET AS A TRANSMITTER, read by the peer's controller ----
    // The counts the peer's own receive procedure switches on, two reads
    // back to back each (twi_link.hpp's host_read).
    const uint8_t counts[5] = {1, 2, 3, 4, 8};
    uint8_t exact = 0;
    uint8_t over_all = 0;
    uint8_t flushed_all = 0;
    for (uint8_t c : counts) {
        link_ready();
        const uint8_t seed = static_cast<uint8_t>(0x60u + c);
        twilink::Params a{};
        a.ms = 800;
        a.addr = twilink::dut_addr;
        a.target = twilink::dut_addr;
        a.count = c;
        a.aux8 = 2;
        a.seed = seed;
        a.aux16 = 400;
        if (!peer_act(Op::host_read, a)) {
            print(serial, "  the peer refused host_read (a peer before the extended repertoire)",
                  crlf);
            break;
        }
        const TargetLog log = serve_peer_host(false, 2, seed, 900);
        settle_ms(200);
        host_ready();
        twilink::Report r{};
        const bool rep = peer_report(r);
        uint16_t want_sum = 0;
        for (uint8_t i = 0; i < c; ++i) {
            want_sum = static_cast<uint16_t>(
                want_sum + twilink::pattern_value(twilink::pattern_counting, seed, i));
        }
        want_sum = static_cast<uint16_t>(2u * want_sum);
        const bool ok = rep && r.mstatus == i2c_ok && r.addr_hits == 2u &&
                        r.count == static_cast<uint16_t>(2u * c) && r.sum == want_sum &&
                        r.first == seed && r.aux0 == seed;
        const uint8_t over = log.served > 2u * c ? static_cast<uint8_t>(log.served - 2u * c) : 0u;
        print(serial, "  read of ", c, " twice: the peer's host ", ok ? "exact" : "NOT exact",
              " (status ", r.mstatus, ", reads ", r.addr_hits, ", bytes ", r.count, ", sum ",
              hex(r.sum), " of ", hex(want_sum), "); this target served ", log.served,
              ", flushed ", log.flushed, " at ", log.nacks, " closing NACK(s)", crlf);
        if (ok) {
            ++exact;
        }
        over_all = static_cast<uint8_t>(over_all + over);
        flushed_all = static_cast<uint8_t>(flushed_all + log.flushed);
    }
    bench.verdict("THE TARGET AS A TRANSMITTER: another chip's controller read one, two, three, "
                  "four and eight bytes out of this board's data register, twice each, "
                  "byte-exact",
                  exact == 5u);
    bench.verdict("... and every byte the shifter asked for beyond the host's closing NACK was "
                  "dropped by flush()",
                  exact == 5u && flushed_all == over_all);
    bench.verdict("the command channel is back after the role swaps", command(Op::ping));
}

// ---------------------------------------------------------------------------
// n - a target stuck mid-byte, and unstick()
// ---------------------------------------------------------------------------

void tn_unstick() {
    if (!need_peer()) {
        return;
    }
    host_ready();
    const uint8_t clean = Host::unstick();
    bench.verdict("unstick() on a healthy bus clocks nothing and says so", clean == 0u);

    // A READ OF ZEROS, CUT OFF MID-BYTE: the peer's target serves 0x00 for
    // every byte, so it drives SDA low for every data bit, and this host
    // is taken off the bus through its reset line a few bit times into the
    // first byte - the one way this silicon lets a controller's pads go -
    // which leaves the far target holding SDA down with SCL released high.
    twilink::Params a{};
    a.ms = 400;
    a.addr = twilink::dut_addr;
    a.seed = 0x00;
    a.pattern = twilink::pattern_fixed;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve the stuck target needs", false);
        return;
    }
    Host::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    r.tx_len = 0;
    r.rx = lend<Lease::reply>(rx_buf);
    r.rx_len = 4;
    r.speed = I2cSpeed::standard_100k;
    host_done = false;
    host_isr_entries = 0;
    (void)Host::start(r);
    // The event vector's SECOND entry is the address's ADDR, cleared there:
    // the first data byte starts as the far target answers its own ADDR,
    // and some four of its bits (10 us each at 100 kHz) go by before the cut.
    const uint32_t c0 = Ticker::cycles();
    while (host_isr_entries < 2u && Ticker::cycles() - c0 < SysClock::hz / 200u) {
    }
    const bool reached = host_isr_entries >= 2u;
    (void)delay_us(clock, 45);
    Pfic::disable(H::event_irq());
    Pfic::disable(H::error_irq());
    H::reset();
    (void)delay_us(clock, 20);
    const bool scl_high = SclPin::read();
    const bool sda_low = !SdaPin::read();
    print(serial, "  the host cut off ", reached ? "after its ADDR" : "BEFORE its ADDR",
          ": SCL ", scl_high ? "high" : "LOW", ", SDA ", sda_low ? "LOW - held" : "high", crlf);
    bench.verdict("ANOTHER CHIP's target holds SDA low mid-byte once its host is gone - the "
                  "stuck bus a reset controller leaves",
                  reached && scl_high && sda_low);

    // The remedy, its clocks COUNTED on the pad by TIM4.
    (void)Host::init(clock);
    (void)edges_arm();
    Meter::set_count(0);
    const uint8_t pulses = Host::unstick();
    const uint32_t edges = Meter::count();
    meter_off();
    const bool free_now = SclPin::read() && SdaPin::read();
    print(serial, "  unstick() reported ", pulses, " pulse(s) and TIM4 counted ", edges,
          " SCL rising edges on the pad; the bus is ", free_now ? "free" : "STILL HELD", crlf);
    // THE COUNTS. The far target drives a zero for each data bit and lets
    // SDA go at the fall that ends the eighth, for the acknowledge; cut in
    // data bit j (1..8), each pulse clocks one bit and SDA reads high after
    // pulse 9 - j: 1 to 8 pulses, never 9 and never 0xFF. Which bit the cut
    // lands in is the far target's answer to its own address (its stretch)
    // plus the 45 us above, so the count is judged as that range and
    // printed (4 on every run so far, 45 us being four and a half bits).
    // TIM4's rising edges equal the pulses exactly: the STOP unstick()
    // makes leaves SCL high from its last pulse (letter b's derivation).
    bench.verdict("unstick() clocked the stuck target out - one pulse for each data bit left "
                  "after the cut, 1 to 8 - and the timer counted exactly those on the pad, the "
                  "STOP's SCL already high",
                  pulses >= 1u && pulses <= 8u && edges == pulses && free_now);
    settle_ms(450);   // past the serve's deadline: the peer is back
    host_ready();
    twilink::Report pr{};
    const bool prep = peer_report(pr);
    print(serial, "  the peer's target: ", prep ? "reported" : "NO REPORT", ", served ", pr.aux1,
          ", ", pr.addr_hits, " address match(es), at the closing NACK STAR1-lo ",
          hex(pr.mstatus), crlf);

    // The bus is usable again: a read of four from the same far target.
    twilink::Params b{};
    b.ms = 300;   // the deadline alone ends it (arm_serve's reason)
    b.addr = twilink::dut_addr;
    b.seed = 0x71;
    bool exact = false;
    uint8_t after = no_answer;
    if (peer_act(Op::serve, b)) {
        for (uint8_t i = 0; i < 4u; ++i) {
            rx_buf[i] = 0xEE;
        }
        after = host_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 4, link_speed);
        exact = after == i2c_ok;
        for (uint8_t i = 0; i < 4u && exact; ++i) {
            exact = rx_buf[i] == twilink::pattern_value(twilink::pattern_counting, 0x71, i);
        }
        settle_ms(350);
    }
    print(serial, "  the read of four after: status ", after, ", ", hex(rx_buf[0]), " ",
          hex(rx_buf[1]), " ", hex(rx_buf[2]), " ", hex(rx_buf[3]), crlf);
    bench.verdict("... and the same two chips carry a read of four byte-exact right after",
                  prep && exact);
}

// ---------------------------------------------------------------------------
// o - the refused last byte, at three core clocks
// ---------------------------------------------------------------------------

/// THE SLOWER CORES letter o also runs at: the PLL at 48 MHz (PB1 48, the
/// suite's own FREQ) and the HSI alone at 8 MHz (PB1 8; CTLR2.FREQ's
/// floor is 4 MHz, 19.12.2). The slower the core, the later the error
/// vector's answer to a NACK lands against what the controller does on
/// its own after it - which is the race this letter looks for.
using Core48 = Clock<ClockSource::pll, 48'000'000>;
using Core8 = Clock<ClockSource::internal, 8'000'000>;

/// What a run of refusals came to, over one core, one host, one speed.
struct RefusalTally {
    uint8_t refused;     ///< refusals tried
    uint8_t nack_data;   ///< answered i2c_nack_data
    uint8_t let_go;      ///< START and STOP down and MSL clear a millisecond on
    uint8_t next_ok;     ///< the probe that followed on the same host: i2c_ok
    uint8_t taken;       ///< refusals the far target reports as such (report_nacked)
    uint8_t acked_ok;    ///< the controls - every byte acknowledged - exact
    uint16_t first_bad_c1;   ///< CTLR1 and STAR2 of the first refusal not let go
    uint16_t first_bad_s2;
    uint8_t first_bad_st;
};

/// The refusing target's deadline: the action ends on it, since after a
/// refused byte the far target sees no Stop it was addressed in (19.12.6).
constexpr uint16_t refusal_ms = 40;

/// The far target armed for one write-then-read: `refuse` false
/// acknowledges all `n` written bytes and serves the two read, true
/// refuses the n-th - the last - written byte. No early exit: the
/// deadline alone ends the serve (arm_serve's reason).
bool arm_refusal(uint8_t n, bool refuse) {
    twilink::Params a{};
    a.ms = refusal_ms;
    a.addr = twilink::dut_addr;
    a.seed = 0x70;
    a.nack_at = refuse ? n : uint8_t{0};
    return peer_act(Op::serve, a);
}

/// One tenure through `HostT`, waited out on the tick for at most 20 ms.
template <typename HostT>
uint8_t refusal_run(uint8_t addr, uint8_t tx_len, uint8_t rx_len, I2cSpeed speed) {
    typename HostT::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(rx_buf);
    r.rx_len = rx_len;
    r.speed = speed;
    r.engine = engine_of<HostT>;
    host_done = false;
    host_isr_entries = 0;
    if (HostT::start(r)) {
        return HostT::status();
    }
    const uint32_t t0 = Ticker::millis();
    while (!host_done && Ticker::millis() - t0 < 20u) {
    }
    return host_done ? HostT::status() : no_answer;
}

/// THE COMMAND CHANNEL IS THE PLAIN ENGINE'S: a letter measuring through
/// the engined one hands the instance over for each command and back.
template <typename HostT, typename Clk>
void measuring_host_up(const Clk& clk) {
    if constexpr (std::is_same_v<HostT, DmaHost>) {
        Host::release();
        dma_host_live = true;
        (void)DmaHost::init(clk);
    } else {
        dma_host_live = false;
        (void)Host::init(clk);
    }
}
template <typename HostT, typename Clk>
void command_host_up(const Clk& clk) {
    if constexpr (std::is_same_v<HostT, DmaHost>) {
        DmaHost::release();
        dma_host_live = false;
    }
    (void)Host::init(clk);
}

/// One to four bytes written then two read, at one speed through one
/// host: each count once acknowledged whole (the control) and four times
/// with its last written byte refused by the far target.
template <typename HostT, typename Clk>
RefusalTally refusal_point(const Clk& clk, I2cSpeed speed) {
    RefusalTally t{};
    for (uint8_t n = 1; n <= 4u; ++n) {
        command_host_up<HostT>(clk);
        if (arm_refusal(n, false)) {
            measuring_host_up<HostT>(clk);
            rx_buf[0] = 0xEE;
            rx_buf[1] = 0xEE;
            const uint8_t ack_st = refusal_run<HostT>(twilink::dut_addr, n, 2, speed);
            settle_ms(refusal_ms + 5u);
            command_host_up<HostT>(clk);
            twilink::Report r{};
            if (ack_st == i2c_ok && rx_buf[0] == 0x70u && rx_buf[1] == 0x71u &&
                peer_report(r) && r.aux0 == n) {
                ++t.acked_ok;
            }
        }
        for (uint8_t trial = 0; trial < 4u; ++trial) {
            command_host_up<HostT>(clk);
            if (!arm_refusal(n, true)) {
                continue;
            }
            measuring_host_up<HostT>(clk);
            const uint8_t st = refusal_run<HostT>(twilink::dut_addr, n, 2, speed);
            settle_ms(2);
            const uint16_t c1 = H::regs().CTLR1;
            const uint16_t s2 = H::status2();
            settle_ms(refusal_ms + 5u);   // past the far target's deadline
            // The next tenure on the same host: a probe of the command
            // address, which the far target answers again once its
            // deadline has put it back.
            const uint8_t next = refusal_run<HostT>(twilink::command_addr, 0, 0, speed);
            command_host_up<HostT>(clk);
            twilink::Report r{};
            const bool rep = peer_report(r);
            const bool gone = (c1 & (i2c_start | i2c_stop)) == 0u && (s2 & i2c_msl) == 0u;
            ++t.refused;
            t.nack_data = static_cast<uint8_t>(t.nack_data + (st == i2c_nack_data ? 1u : 0u));
            t.taken = static_cast<uint8_t>(
                t.taken + (rep && (r.flags & twilink::report_nacked) != 0u ? 1u : 0u));
            t.let_go = static_cast<uint8_t>(t.let_go + (gone ? 1u : 0u));
            t.next_ok = static_cast<uint8_t>(t.next_ok + (next == i2c_ok ? 1u : 0u));
            if ((!gone || next != i2c_ok) && t.first_bad_c1 == 0u) {
                t.first_bad_c1 = c1;
                t.first_bad_s2 = s2;
                t.first_bad_st = static_cast<uint8_t>(st << 4 | (next & 0x0Fu));
            }
            if (!gone || next != i2c_ok) {
                (void)Host::recover();
                (void)Host::unstick();
            }
        }
    }
    command_host_up<HostT>(clk);
    return t;
}

/// One host at one speed, its counts printed; true when every refusal
/// was answered i2c_nack_data with the bus let go and the next tenure
/// running, the far target reporting each refusal, and every control
/// exact.
template <typename HostT, typename Clk>
[[gnu::noinline]] bool refusal_report(const Clk& clk, const char* core, I2cSpeed speed) {
    constexpr bool engines = std::is_same_v<HostT, DmaHost>;
    const RefusalTally t = refusal_point<HostT>(clk, speed);
    print(serial, "  ", core, speed == I2cSpeed::fast_400k ? " 400 kHz " : " 100 kHz ",
          engines ? "engines" : "pump   ", ": acked exact ", t.acked_ok, "/4; refused ",
          t.refused, ": nack_data ", t.nack_data, " (the far target refused ", t.taken,
          "), let go ", t.let_go, ", next ok ", t.next_ok);
    if (t.first_bad_c1 != 0u) {
        print(serial, "; first stuck: status|next ", hex(t.first_bad_st), " CTLR1 ",
              hex(t.first_bad_c1), " STAR2 ", hex(t.first_bad_s2));
    }
    print(serial, crlf);
    console_drain();
    return t.acked_ok == 4u && t.refused == 16u && t.nack_data == t.refused &&
           t.taken == t.refused && t.let_go == t.refused && t.next_ok == t.refused;
}

/// THE RATE ON THE WIRE AT THIS CORE. A write of sixteen, every byte
/// acknowledged by the far target, through `HostT` at `speed`: SCL's mean
/// rate over its 153 periods (sixteen bytes and the address, nine clocks
/// each) on the core's counter, in thousandths of the rate asked - PB1 is
/// another rate at each core, and the core's counter is the one ruler here
/// that does not run on it. 0 when the far target did not take it whole.
/// The kernel ticks that landed inside the timed write come back beside it,
/// printed (mean_rate_ceiling_ok() says why they are not judged).
struct TimedWrite {
    uint32_t permille = 0;
    uint32_t ticks = 0;
};

template <typename HostT, typename Clk>
TimedWrite refusal_rate(const Clk& clk, I2cSpeed speed) {
    for (uint8_t i = 0; i < 16u; ++i) {
        tx_buf[16u + i] = static_cast<uint8_t>(0x35u + 7u * i);
    }
    command_host_up<HostT>(clk);
    twilink::Params a{};
    a.ms = refusal_ms;
    a.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, a)) {
        return {};
    }
    measuring_host_up<HostT>(clk);
    typename HostT::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + 16));
    r.tx_len = 16;
    r.speed = speed;
    r.engine = engine_of<HostT>;
    host_done = false;
    // THE WINDOW: the console silent first (its vector would be one more
    // service inside it), and the kernel ticks that land in it counted -
    // a write of 16 at 100 kHz is 1.5 ms, so it always holds one or two.
    console_drain();
    const TickWitness<P> witness;
    const uint32_t c0 = Ticker::cycles();
    uint8_t st = no_answer;
    if (HostT::start(r)) {
        st = HostT::status();
    } else {
        while (!host_done && Ticker::cycles() - c0 < Clk::hz / 50u) {
        }
        st = host_done ? HostT::status() : no_answer;
    }
    const uint32_t took = Ticker::cycles() - c0;
    const uint32_t ticks = witness.ticks();
    settle_ms(refusal_ms + 5u);
    command_host_up<HostT>(clk);
    twilink::Report pr{};
    const bool whole = st == i2c_ok && peer_report(pr) && pr.aux0 == 16u;
    return {whole ? scl_permille(took, 9u * 17u, speed, Clk::hz) : 0u, ticks};
}

/**
 * THE CEILING OF A TENURE'S MEAN RATE on the core's counter (17 bytes of
 * nine clocks: a write or a read of 16 and its address), DERIVED:
 *
 *  - the rate MADE is CCR's, `made_hz` (the engine's scl_hz()): the rate
 *    asked at 48 MHz of PB1, and at 8 MHz 100 kHz exact but 400 kHz CCR 7,
 *    381 kHz - rounded up, never fast; SCL and the counter share HCLK, so
 *    no clock error enters;
 *  - the interval may end half a period short of the 153 counted (the
 *    completion is the last byte's BTF, on the ninth clock's falling edge),
 *    so a reading is at most 153 / 152.5 of the rate made.
 *
 * THE SLOW SIDE IS PRINTED, NOT JUDGED. Below the rate made the interval
 * also holds the START's lead and the completion's half period, the
 * vector services that hold the bus or the completion back (SB, ADDR, the
 * channel's or the last TxE's, BTF) and any kernel tick's service: those
 * services' cycles rest on peripheral loads whose cost no written source
 * states (letter t's poll shows the release listing's count falling short
 * of the measured cycles by a third), so no floor can be derived for them. The four readings and the ticks inside them are
 * printed.
 */
bool mean_rate_ceiling_ok(TimedWrite w, I2cSpeed speed, uint32_t made_hz) {
    const uint64_t asked = asked_hz(speed);
    // The rate made, in thousandths of the rate asked, times 1530: the
    // reading's scale.
    const uint64_t made = 1530ULL * 1000u * made_hz / asked;
    return w.permille != 0u && static_cast<uint64_t>(w.permille) * 1525u <= made;
}

template <typename Clk>
bool refusal_core(const char* core, bool& on_rate) {
    constexpr Clk clk;
    console_drain();
    const bool up = Clk::init();
    (void)Serial::init(clk, 115200);
    (void)Ticker::init(clk);
    print(serial, "  the core at ", core, " (", up ? "up" : "FAILED", "), PB1 ",
          Clk::pclk1_hz / 1'000'000u, " MHz", crlf);
    (void)Host::init(clk);
    const TimedWrite pm100 = refusal_rate<Host>(clk, I2cSpeed::standard_100k);
    const TimedWrite pm400 = refusal_rate<Host>(clk, I2cSpeed::fast_400k);
    const TimedWrite dm100 = refusal_rate<DmaHost>(clk, I2cSpeed::standard_100k);
    const TimedWrite dm400 = refusal_rate<DmaHost>(clk, I2cSpeed::fast_400k);
    print(serial, "  ", core, " a write of 16 in thousandths of the rate asked: the pump ",
          pm100.permille, " at 100 kHz and ", pm400.permille, " at 400 kHz, the engines ",
          dm100.permille, " and ", dm400.permille, " (kernel ticks inside: ", pm100.ticks, ", ",
          pm400.ticks, ", ", dm100.ticks, ", ", dm400.ticks, ")", crlf);
    (void)Host::init(clk);
    const uint32_t made100 = Host::scl_hz(I2cSpeed::standard_100k);
    const uint32_t made400 = Host::scl_hz(I2cSpeed::fast_400k);
    print(serial, "  ", core, " CCR makes ", made100, " Hz and ", made400, " Hz", crlf);
    on_rate = mean_rate_ceiling_ok(pm100, I2cSpeed::standard_100k, made100) &&
              mean_rate_ceiling_ok(pm400, I2cSpeed::fast_400k, made400) &&
              mean_rate_ceiling_ok(dm100, I2cSpeed::standard_100k, made100) &&
              mean_rate_ceiling_ok(dm400, I2cSpeed::fast_400k, made400);
    bool clean = up;
    clean = refusal_report<Host>(clk, core, I2cSpeed::standard_100k) && clean;
    clean = refusal_report<Host>(clk, core, I2cSpeed::fast_400k) && clean;
    clean = refusal_report<DmaHost>(clk, core, I2cSpeed::standard_100k) && clean;
    clean = refusal_report<DmaHost>(clk, core, I2cSpeed::fast_400k) && clean;
    command_host_up<Host>(clk);
    return clean;
}

void to_refusal() {
    if (!need_peer()) {
        return;
    }
    for (uint8_t i = 0; i < 4u; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0xC1u + i);
    }
    bool fast_rate = false;
    bool mid_rate = false;
    bool slow_rate = false;
    bool again_rate = false;
    const bool fast = refusal_core<SysClock>("96 MHz", fast_rate);
    const bool mid = refusal_core<Core48>("48 MHz", mid_rate);
    const bool slow = refusal_core<Core8>(" 8 MHz", slow_rate);
    (void)refusal_core<SysClock>("96 MHz again", again_rate);
    host_ready();
    bench.verdict("the last written byte refused by ANOTHER CHIP's target at 96 MHz: "
                  "i2c_nack_data, the bus let go, the next tenure ok",
                  fast);
    bench.verdict("... and at 48 MHz", mid);
    bench.verdict("... and at 8 MHz", slow);
    bench.verdict("AND SCL NEVER RUNS ABOVE THE RATE CCR MAKES AT ANY CORE - PB1 at 48 and at "
                  "8 MHz: a write of 16 through the pump and through the engines, each taken "
                  "whole, under the ceiling derived above on the core's counter (the slow side "
                  "printed)",
                  fast_rate && mid_rate && slow_rate);
}

// ===========================================================================
// p - commit(): the host under a DynamicClock
// ===========================================================================
//
// The host initialized ONCE, at the suite's 96 MHz, then carried by a clock round
// through 48 MHz, 8 MHz (the HSI alone, PB1 8, CTLR2.FREQ's floor 4) and back to 96 -
// the same three cores letter o re-makes the host at, here with no init() between, so
// what moves the bus rate is commit() alone. At each rate, after the switch:
//  - THE BOOK: the bus rate the host works from is the new PB1, and CKCFGR and
//    CTLR2.FREQ hold what i2c_timing_for() solves for that PB1 at 100 kHz, the speed
//    the host applied - read from the registers, so a commit that solved the table
//    and did not write it is caught;
//  - THE WIRE: a write of 16 at 100 kHz and one at 400 kHz to the far target, each
//    taken whole, SCL's mean rate on the core's counter under the ceiling letter o
//    derives (mean_rate_ceiling_ok(), the slow side printed). The way back up is the
//    one a stale table shows on: CCR solved for 8 MHz of PB1 run at 48 would clock
//    100 kHz at 600.
// The console and the tick are users of the clock, so the letter speaks at every
// rate; the command channel is the same host, and its tenures run at the rate in
// force.
using DynI2c = DynamicClock<Rates<SysClock, Core48, Core8>, Ticker, Serial, Host>;
using DynI2cRounds = brio::RateRound<brio::Managed<P, DynI2c>>;   // its one switch: a clock round

/// A write of 16 at `speed` through the host as it stands - no init() - timed on the
/// core's counter at `hz`, the rate in force: its permille of the rate asked, 0 when
/// the far target did not take it whole.
uint32_t committed_rate(I2cSpeed speed, uint32_t hz) {
    for (uint8_t i = 0; i < 16u; ++i) {
        tx_buf[16u + i] = static_cast<uint8_t>(0x35u + 7u * i);
    }
    twilink::Params a{};
    a.ms = refusal_ms;
    a.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, a)) {
        return 0;
    }
    Host::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + 16));
    r.tx_len = 16;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.speed = speed;
    host_done = false;
    console_drain();
    const uint32_t c0 = Ticker::cycles();
    uint8_t st = no_answer;
    if (Host::start(r)) {
        st = Host::status();
    } else {
        // 153 periods are 1.5 ms at 100 kHz; 20 ms bounds it at any core.
        while (!host_done && Ticker::cycles() - c0 < hz / 50u) {
        }
        st = host_done ? Host::status() : no_answer;
    }
    const uint32_t took = Ticker::cycles() - c0;
    settle_ms(refusal_ms + 5u);
    twilink::Report pr{};
    const bool whole = st == i2c_ok && peer_report(pr) && pr.aux0 == 16u;
    return whole ? scl_permille(took, 9u * 17u, speed, hz) : 0u;
}

void tp_commit() {
    if (!need_peer()) {
        return;
    }
    console_drain();
    (void)Host::init(DynI2c{});
    bool books = true;
    bool wires = true;
    bool switches = true;
    constexpr uint8_t order[3] = {1, 2, 0};
    for (const uint8_t i : order) {
        console_drain();
        const bool switched =
            brio::drained_switch<Ruler, Serial>([i] { return DynI2cRounds::set_index(i); }) == RateChange::done;
        switches = switches && switched;
        const uint32_t hz = DynI2c::rate_hz(i);
        const uint32_t bus = DynI2c::rate_pclk1_hz(i);
        const auto want = i2c_timing_for(bus, I2cSpeed::standard_100k);
        const uint16_t ccr = H::regs().CKCFGR;
        const uint16_t freq = static_cast<uint16_t>(H::regs().CTLR2 & i2c_freq_mask);
        const bool book = switched && want.has_value() && Host::reference_hz() == bus &&
                          ccr == want->ckcfgr && freq == bus / 1'000'000u;
        books = books && book;
        const uint32_t pm100 = committed_rate(I2cSpeed::standard_100k, hz);
        const uint32_t pm400 = committed_rate(I2cSpeed::fast_400k, hz);
        const uint32_t made100 = Host::scl_hz(I2cSpeed::standard_100k);
        const uint32_t made400 = Host::scl_hz(I2cSpeed::fast_400k);
        const bool wire = mean_rate_ceiling_ok(TimedWrite{pm100, 0}, I2cSpeed::standard_100k, made100) &&
                          mean_rate_ceiling_ok(TimedWrite{pm400, 0}, I2cSpeed::fast_400k, made400);
        wires = wires && wire;
        console_drain();
        print(serial, "  ", hz / 1'000'000u, " MHz (PB1 ", bus / 1'000'000u, "): ", switched ? "switched" : "NOT SWITCHED",
              ", the host's bus ", Host::reference_hz() / 1'000'000u, " MHz, CKCFGR ", hex(ccr), " (",
              hex(want ? want->ckcfgr : uint16_t{0}), " solved), FREQ ", freq, "; a write of 16 at ", pm100,
              " and ", pm400, " thousandths of 100 and 400 kHz (CCR makes ", made100, " and ", made400, " Hz)", crlf);
    }
    host_ready();
    bench.verdict("every switch of the round done with the host idle (its prepare() ready)", switches);
    bench.verdict("COMMIT() FOLLOWS THE CLOCK: at 48, 8 and 96 MHz again, the host's bus rate is the new PB1 and "
                  "CKCFGR and FREQ hold the timing solved for it, with no init() between",
                  books);
    bench.verdict("... and on the wire: at each rate a write of 16 at 100 and at 400 kHz taken whole by the far "
                  "target, never above the rate CCR makes (letter o's ceiling)",
                  wires);
    bench.verdict("and the command channel is back at the suite's own rate", command(Op::ping));
}

// ===========================================================================
// m - this board's target carried across a clock round, no init() between
// ===========================================================================
//
// THIS BOARD'S TARGET listed in a DynamicClock of the suite's 96 MHz (PB1 48) and
// the HSI's bare 8 MHz (PB1 8) - the client is a clock user whose commit() writes
// FREQ alone for the new PB1, PE up (ch32vx03/i2c.hpp) - brought up through it
// once per run and never armed again across the rounds:
//  - THE CONTROL, no round: told acknowledge(false), and a write of two bytes
//    from the peer's controller to its address - what the far side sees of a
//    target told not to answer: the peer's host status in its report;
//  - ACK AS THE PROGRAM SET IT: the same, carried to 8 MHz and back to 96 by
//    two rounds between acknowledge(false) and the write - the far side sees
//    what the control saw;
//  - A TARGET RE-TIMED: ACK on, a round to 8 MHz, CTLR2's FREQ read back (8),
//    and the peer's write served AT 8 MHz - taken whole and byte-exact, the
//    peer's host i2c_ok -, then the round back and FREQ read again (48); and
//    once more with the write served after the round back;
//  - AN UNREAD EVENT STAYS: a START and a STOP made by hand on the pads, no
//    clock between, raise STOPF on this target (letter i counts exactly one);
//    a round to 8 MHz and back with it unread is done both ways, and STOPF is
//    still standing after each - the commit touches no flag.
// A return round that does not come back to 96 MHz is asked again, twice; if
// the suite's rate is still not in force, the suite's static clock task puts it
// back (the console drained first, its divisor and the tick restarted) and the
// letter fails there and stops, so no later letter runs at a rate its static
// clock type does not name.
// No verdict here is a bound: each is an equality - a status, a count of bytes,
// a register field, an answer.
using DynTarget = DynamicClock<Rates<SysClock, Core8>, Ticker, Serial, Client>;
using DynTargetRounds = brio::RateRound<brio::Managed<P, DynTarget>>;   // its one switch: a clock round
constexpr uint8_t target_top = 0;   // 96 MHz, the suite's rate, PB1 48
constexpr uint8_t target_low = 1;   // the HSI's 8 MHz, PB1 8
constexpr uint8_t target_seed = 0x51;

/// CTLR2's FREQ as it stands.
uint16_t freq_now() { return static_cast<uint16_t>(H::regs().CTLR2 & i2c_freq_mask); }

/// After a return round that did not come back: the suite's own rate put
/// back by its static clock task - the console drained first, on the tick -
/// and the console's divisor and the tick restarted at it, so the letters
/// after this one in the same image run at the rate their static type names.
/// Defined after main(), so that main() stays the first user of the clock
/// task and the images of the groups without this letter keep their layout.
void restore_suite_rate();

/// Back to the suite's rate: the round asked up to three times. False when
/// the rate in force is still not the suite's.
bool target_back() {
    for (uint8_t k = 0; k < 3u; ++k) {
        if (DynTargetRounds::set_index(target_top) == RateChange::done) {
            return true;
        }
        settle_ms(10);
    }
    return DynTarget::hz() == SysClock::hz;
}

/// Where the peer's write is served relative to the two rounds.
enum class ServeAt : uint8_t { no_round, after_back, at_low };

/// One run of the peer's controller writing two bytes at this board's target,
/// the target brought up through DynTarget and told `ack`, then carried as
/// `at` says.
struct TargetRun {
    uint8_t peer_status;    ///< the peer's host status, no_answer without a report
    TargetLog log;
    bool rounds_done;
    bool back;              ///< the suite's rate in force at the end
    uint16_t freq_low;      ///< CTLR2.FREQ at 8 MHz
    uint16_t freq_back;     ///< and at 96 again
};

TargetRun target_across(bool ack, ServeAt at) {
    TargetRun out{no_answer, {}, at == ServeAt::no_round, true, 0, 0};
    link_ready();
    twilink::Params a{};
    a.ms = 800;
    a.addr = twilink::dut_addr;
    a.target = twilink::dut_addr;
    a.count = 2;
    a.seed = target_seed;
    a.aux16 = 400;   // the peer's START waits for the hand-made busy, then this long
    if (!peer_act(Op::arb, a)) {
        return out;
    }
    Host::release();
    client_live = true;
    (void)Client::init(DynTarget{}, {.own = twilink::dut_addr}, {.no_stretch = false, .interrupts = false});
    Client::acknowledge(ack);
    // A refused address opens nothing, so the serve runs to its bound: 300 ms
    // on the tick (right at every rate), past the peer's two bytes at 100 kHz
    // (some 0.3 ms) a thousandfold and inside the peer's 800 ms action.
    if (at == ServeAt::no_round) {
        out.log = serve_live(1, 0, 300);
    } else {
        const bool low = DynTargetRounds::set_index(target_low) == RateChange::done;
        out.freq_low = freq_now();
        if (at == ServeAt::at_low) {
            out.log = serve_live(1, 0, 300);
        }
        out.back = target_back();
        out.freq_back = freq_now();
        if (at == ServeAt::after_back) {
            out.log = serve_live(1, 0, 300);
        }
        out.rounds_done = low && out.back;
    }
    Client::release();
    client_live = false;
    if (!out.back) {
        return out;
    }
    settle_ms(200);
    host_ready();
    twilink::Report r{};
    if (peer_report(r)) {
        out.peer_status = r.mstatus;
    }
    return out;
}

bool is_nack(uint8_t st) { return st == i2c_nack_addr || st == i2c_nack_data; }

bool took_two(const TargetLog& log) {
    return log.in_n == 2u && log.in[0] == target_seed && log.in[1] == static_cast<uint8_t>(target_seed + 1u);
}

void print_run(const char* what, const TargetRun& r) {
    print(serial, "  ", what, ": rounds ", r.rounds_done ? "done" : "NOT DONE", ", FREQ ", r.freq_low, " at 8 MHz and ",
          r.freq_back, " back at 96; the peer's host status ", r.peer_status, ", this target took ", r.log.in_n,
          " byte(s)", crlf);
}

void tm_target_round() {
    if (!need_peer()) {
        return;
    }
    const uint16_t want_low = static_cast<uint16_t>(DynTarget::rate_pclk1_hz(target_low) / 1'000'000u);
    const uint16_t want_top = static_cast<uint16_t>(DynTarget::rate_pclk1_hz(target_top) / 1'000'000u);
    console_drain();
    struct Leg {
        bool ack;
        ServeAt at;
    };
    constexpr Leg legs[4] = {{false, ServeAt::no_round}, {false, ServeAt::after_back}, {true, ServeAt::at_low},
                             {true, ServeAt::after_back}};
    TargetRun runs[4]{};
    for (uint8_t k = 0; k < 4u; ++k) {
        runs[k] = target_across(legs[k].ack, legs[k].at);
        if (!runs[k].back) {
            restore_suite_rate();
            host_ready();
            bench.verdict("the suite's 96 MHz in force again after each return round - the letter stops here, "
                          "the suite's rate put back by its own clock task",
                          false);
            return;
        }
    }
    const TargetRun& control = runs[0];
    const TargetRun& silent = runs[1];
    const TargetRun& at_low = runs[2];
    const TargetRun& after = runs[3];

    // The unread event: STOPF from a hand-made START and STOP, nobody addressed.
    console_drain();
    Host::release();
    client_live = true;
    const bool up = Client::init(DynTarget{}, {.own = twilink::dut_addr}, {.no_stretch = false, .interrupts = false});
    hold_bus_busy(50);
    // STOPF rises once SDA, handed back open-drain, has climbed through the
    // pull-up and the block has seen the STOP - not at the instant
    // inject_stop() returns, so it is waited for, a millisecond at most
    // (a hundred bit periods at 100 kHz).
    const bool stood = brio::wait_until<Ruler>([] { return Client::stop_seen(); }, 1000u);
    const RateChange down = DynTargetRounds::set_index(target_low);
    const uint16_t freq_event = freq_now();
    const bool kept_low = Client::stop_seen();
    const bool event_back = target_back();
    const bool kept_back = Client::stop_seen();
    Client::clear_stop();
    Client::release();
    client_live = false;
    if (!event_back) {
        restore_suite_rate();
        host_ready();
        bench.verdict("the suite's 96 MHz in force again after the return round - the letter stops here, the "
                      "suite's rate put back by its own clock task",
                      false);
        return;
    }
    host_ready();

    print(serial, "  FREQ wanted ", want_low, " at 8 MHz and ", want_top, " at 96", crlf);
    print_run("acknowledge(false), no round", control);
    print_run("acknowledge(false), to 8 MHz and back, then the write", silent);
    print_run("ACK on, the write served at 8 MHz", at_low);
    print_run("ACK on, to 8 MHz and back, then the write", after);
    print(serial, "  STOPF unread: the target ", up ? "up" : "NOT UP", ", STOPF ", stood ? "standing" : "NOT SEEN",
          " before the rounds; the round down answered ", static_cast<uint8_t>(down), " (done is ",
          static_cast<uint8_t>(RateChange::done), "), FREQ ", freq_event, ", STOPF ", kept_low ? "standing" : "GONE",
          " at 8 MHz and ", kept_back ? "standing" : "GONE", " back at 96", crlf);

    bench.verdict("THE CONTROL: a target told acknowledge(false) is refused by the far controller - a NACK, on "
                  "the address or a byte (the peer's host status)",
                  is_nack(control.peer_status));
    bench.verdict("ACK AS THE PROGRAM SET IT: the same target, told acknowledge(false) and carried to 8 MHz and back "
                  "by two rounds with no init() between, still refuses - the far side sees what the control saw",
                  silent.rounds_done && is_nack(control.peer_status) && silent.peer_status == control.peer_status);
    // THE 8 MHz LEG'S MARGIN. The hand-made STOP raises STOPF, and serve_live()
    // must read it before the peer's address match stands, or that STOPF closes
    // the tenure with no byte: the match stands no sooner than nine SCL periods
    // after the peer's START, 9 x 10 us = 90 us at 100 kHz; the loop's first pass
    // down to clear_stop() is some 45 instructions in the release listing, about
    // 45 / 8 MHz = 6 us at one instruction a cycle and 10 us with the taken
    // branches and loads, 30 us with a tick entry inside it - a margin of three.
    bench.verdict("A TARGET RE-TIMED BY A ROUND: FREQ read back as the new PB1 at 8 MHz and at 96, and the far "
                  "controller's write served at 8 MHz taken whole and byte-exact, the peer's host i2c_ok",
                  at_low.rounds_done && at_low.freq_low == want_low && at_low.freq_back == want_top &&
                      at_low.peer_status == i2c_ok && took_two(at_low.log));
    bench.verdict("... and after the round back, FREQ the same two figures and the write taken whole again",
                  after.rounds_done && after.freq_low == want_low && after.freq_back == want_top &&
                      after.peer_status == i2c_ok && took_two(after.log));
    bench.verdict("AN UNREAD EVENT STAYS: STOPF from a hand-made START and STOP, a round to 8 MHz and one back both "
                  "done with it unread, FREQ the new PB1, and STOPF still standing after each",
                  up && stood && down == RateChange::done && freq_event == want_low && kept_low && kept_back);
}

// ===========================================================================
// 1 - flush() keeps the ACK the program set
// ===========================================================================
//
// THE STAGING. The peer's controller reads this board's target twice back to back
// (twi_link.hpp's host_read, ack_read_n bytes each). The target, polled, lowers ACK
// with acknowledge(false) as soon as the FIRST read's address is answered: this side
// transmits in that tenure, so ACK decides nothing inside it and decides the NEXT
// address match (19.12.1). At that read's closing NACK it calls flush(), which finds the
// byte the shifter asked for beyond the NACK standing in DATAR (one at every closing
// NACK: letter l) and runs its PE cycle - the cycle 19.12.1 has take ACK down with PE
// (measured by letter j). The
// peer's second address is then the judge: refused, i2c_nack_addr with one read
// completed, when the cycle put ACK back as the program left it; answered when the
// cycle put it back up from a constant. The verdict asks flush() to have answered
// true, so a run in which no PE cycle ran fails instead of passing on an ACK nothing
// touched. THE CONTROL: the same run with acknowledge(true) straight after the flush -
// the second address answered, both reads exact, the second opening on its own first
// byte.
//
// THE BOUNDS. Every count is an integer with no instrument between: the reads this
// target answered, the closing NACKs, flush()'s answers, and the peer's report - its
// status, the reads it completed, the bytes and their sum, each read's first byte.
// THE POLL: 300 ms on the core's counter (Ruler). The peer's controller starts aux16 =
// 400 us after the STOP that closes this board's window; each read is an address and
// ack_read_n = 4 bytes, 5 x 9 = 45 clocks, 450 us at the peer's 100 kHz, and its next
// START follows the STOP within tens of microseconds: the second address is on the
// wire within some 1.2 ms of the window, and 300 ms is over two hundred times that
// and inside the peer's 800 ms action. A refused second read opens nothing here, so
// the staging leg runs to the bound; the control ends at its second closing NACK.
// THE RACE: from the closing NACK to the second address's acknowledge clock the
// peer's controller needs its STOP and a START - standard mode's 4.0 us of STOP
// setup, 4.7 us of bus free time and 4.0 us of START hold - and eight bit periods,
// 80 us: no less than 92 us. This side's work in it is one pass of the poll, the
// flag cleared, flush() and acknowledge(true): some 80 instructions and 12 accesses
// to the block (read in the CH32V203's release listing), under 200 core cycles even
// at ten cycles an access - about 2 us at 96 MHz, a margin over forty.
constexpr uint8_t ack_read_n = 4;

/// One leg of letter 1: what this board's target saw and what the peer's controller
/// reported.
struct AckLeg {
    bool up;            ///< the target's init() answered true
    bool asked;         ///< the peer took the host_read command
    bool rep;           ///< and reported afterwards
    twilink::Report r;  ///< its report: its last status, the reads it completed
    uint8_t reads;      ///< read tenures this target answered
    uint8_t nacks;      ///< the closing NACKs it took
    bool first_flush;   ///< flush() at the FIRST closing NACK answered true: its PE cycle ran
    uint8_t flushed;    ///< closing NACKs at which flush() answered true
};

AckLeg ack_leg(bool raise_after_flush, uint8_t seed) {
    AckLeg out{};
    host_ready();
    twilink::Params a{};
    a.ms = 800;
    a.addr = twilink::dut_addr;
    a.target = twilink::dut_addr;
    a.count = ack_read_n;
    a.aux8 = 2;   // two reads back to back
    a.seed = seed;
    a.aux16 = 400;
    out.asked = peer_act(Op::host_read, a);
    if (!out.asked) {
        return out;
    }
    Host::release();
    out.up = Client::init(clock, {.own = twilink::dut_addr}, {.no_stretch = false, .interrupts = false});
    hold_bus_busy(400);
    bool serving = false;
    uint8_t pos = 0;
    // ONE STAR1 SNAPSHOT A PASS, every decision taken on it: the closing NACK is a
    // level, and a second read of the register that cleared the error flags would
    // swallow it uncounted. The wait's own answer is not judged: what the legs saw is.
    (void)brio::wait_until<Ruler>([&] {
        const uint16_t s1 = H::status1();
        if ((s1 & i2c_addr) != 0u) {
            serving = Client::answer_address();
            if (serving) {
                ++out.reads;
                pos = 0;
                if (out.reads == 1u) {
                    Client::acknowledge(false);   // for the NEXT match: this tenure is a read
                }
            }
        } else if ((s1 & i2c_af) != 0u) {
            H::clear_errors(static_cast<uint16_t>(s1 & i2c_errors));
            serving = false;
            ++out.nacks;
            const bool dropped = Client::flush();
            if (dropped) {
                ++out.flushed;
            }
            if (out.nacks == 1u) {
                out.first_flush = dropped;
            }
            if (raise_after_flush) {
                Client::acknowledge(true);
            }
            return out.nacks >= 2u;
        } else if (serving && (s1 & i2c_txe) != 0u) {
            Client::give(twilink::pattern_value(twilink::pattern_counting, seed, pos));
            ++pos;
        } else if ((s1 & i2c_stopf) != 0u) {
            Client::clear_stop();
        } else if ((s1 & i2c_rxne) != 0u) {
            (void)Client::take();   // no write is aimed at this target here
        } else if ((s1 & i2c_errors) != 0u) {
            H::clear_errors(static_cast<uint16_t>(s1 & i2c_errors));
        }
        return false;
    }, 300'000);
    Client::release();
    settle_ms(200);
    host_ready();
    out.rep = peer_report(out.r);
    return out;
}

/// The sum the peer's report carries for `reads` reads of the counting pattern from
/// `seed`, ack_read_n bytes each.
uint16_t ack_read_sum(uint8_t seed, uint8_t reads) {
    uint16_t one = 0;
    for (uint8_t i = 0; i < ack_read_n; ++i) {
        one = static_cast<uint16_t>(one + twilink::pattern_value(twilink::pattern_counting, seed, i));
    }
    return static_cast<uint16_t>(one * reads);
}

void print_ack_leg(const char* what, const AckLeg& l) {
    print(serial, "  ", what, ": init=", l.up ? 1 : 0, " reads answered=", l.reads, " closing NACKs=", l.nacks,
          " flush() true at the first ", l.first_flush ? "yes" : "NO", ", at ", l.flushed, " in all; the peer ",
          l.rep ? "reported" : "DID NOT REPORT", " status ", l.r.mstatus, ", reads completed ", l.r.addr_hits,
          ", bytes ", l.r.count, ", sum ", hex(l.r.sum), ", first ", hex(l.r.first), ", the last read's first ",
          hex(l.r.aux0), crlf);
}

void t1_ack_kept() {
    if (!need_peer()) {
        return;
    }
    constexpr uint8_t kept_seed = 0x30;
    constexpr uint8_t raised_seed = 0x50;
    const AckLeg kept = ack_leg(false, kept_seed);
    const AckLeg raised = kept.asked ? ack_leg(true, raised_seed) : AckLeg{};
    if (!kept.asked || !raised.asked) {
        bench.verdict("the peer accepted the host_read command (the extended repertoire)", false);
        return;
    }
    print_ack_leg("acknowledge(false) at the first read's address, then flush()", kept);
    print_ack_leg("the same, and acknowledge(true) after the flush", raised);
    bench.verdict("THE STAGING: ACK lowered at the first read's address and flush() run at its closing NACK, "
                  "a byte standing there (the PE cycle ran) and the read exact - and the peer's SECOND address "
                  "refused, i2c_nack_addr with one read completed: the cycle kept ACK as the program set it",
                  kept.up && kept.rep && kept.reads == 1u && kept.nacks == 1u && kept.first_flush &&
                      kept.r.mstatus == i2c_nack_addr && kept.r.addr_hits == 1u && kept.r.count == ack_read_n &&
                      kept.r.sum == ack_read_sum(kept_seed, 1) && kept.r.first == kept_seed);
    bench.verdict("THE CONTROL: the same, then acknowledge(true) straight after the flush - the second address "
                  "answered and both reads exact, the second opening on its own first byte",
                  raised.up && raised.rep && raised.reads == 2u && raised.nacks == 2u && raised.first_flush &&
                      raised.r.mstatus == i2c_ok && raised.r.addr_hits == 2u &&
                      raised.r.count == 2u * ack_read_n && raised.r.sum == ack_read_sum(raised_seed, 2) &&
                      raised.r.first == raised_seed && raised.r.aux0 == raised_seed);
    bench.verdict("the command channel is back after the role swaps", command(Op::ping));
}

// ===========================================================================
// y - the engines' channels starved
// ===========================================================================
//
// The event line is down for a DMA block in either direction, so a channel a load holds
// still is seen by nobody: SCL stands at BTF until the channel moves the next byte, and the
// tenure answers behind the load with every byte. The load is the worst this DMA offers:
// channel 1 at very_high, above the engines' `high`, memory to memory, load_beats words from
// a cell to a cell. A memory-to-memory channel has no request to wait for and gives the
// arbiter no gap (RM 11.2.1), so the channels below it move nothing until its block is over.
// It ends by itself, so even a vector re-entering for its whole length gives the suite back.
//
// A row is one tenure at link_speed, the load up before the START or, `late_us` non-zero,
// that long into it, then a read of next_n on the same host, no reset between: what the far
// end gave past the tenure's bytes shows there, and in its count. THE COUNT'S BOUND is exact:
// the target counts a byte as it loads it and stops at the host's NACK, so a tenure of tx_n +
// rx_n bytes and the next read count tx_n + rx_n + next_n, an integer with no instrument
// between (a row with no load is its control). THE ENTRIES' BOUND: SB, ADDR and a write's
// BTF, three; a write-then-read's address phases and the TxE that requests its repeated START
// five; a read's opening two; one more for a re-entry of a line still high. A level
// re-entering without end would take host_isr_budget, which the vector counts and stops.
// THE WINDOW: LAST's NACK follows the channel, so a read of three or more is exposed while
// its second-last byte is on the wire. From the START's request a read's byte k has arrived
// at (k + 1) x 90 us, nine clocks a byte at 100 kHz, the address the first: byte 6 of 8 at
// 630 us, byte 7 at 720; window_us lands in the middle, a request's few cycles early or late
// against a window 90 us wide. What a load there does is printed and its reply judged.
// THE LATE VECTOR: no load, the interrupts masked across a write of 8's end. Its block
// completes as byte 7 goes into the shifter, some (1 + 6) x 90 = 630 us in, and its last
// byte ends at (1 + 8) x 90 = 810 us: masked from 500 us for 500 us, the completion is
// served behind the last byte, BTF up and true.
namespace ly {
using Load = DmaChannel<1, 1>;
constexpr uint16_t load_beats = 30000;
constexpr uint8_t next_n = 4;
constexpr uint16_t third_byte_us = 300;   // the address and two bytes, 27 clocks at 100 kHz
constexpr uint16_t window_us = 675;
constexpr uint16_t masked_from_us = 500;
constexpr uint16_t masked_us = 500;
alignas(4) volatile uint32_t load_cell[2];

void load_start() {
    Load::stop();
    (void)Load::prepare(DmaTransfer{.peripheral = &load_cell[0], .memory = &load_cell[1], .count = load_beats,
                                    .config = {.direction = DmaDirection::peripheral_to_memory,
                                               .memory_to_memory = true, .memory_increment = false,
                                               .peripheral_width = DmaWidth::word, .memory_width = DmaWidth::word,
                                               .priority = DmaPriority::very_high}});
    Load::enable(true);
}

struct Row {
    uint16_t rows = 0;
    uint16_t ok = 0;         ///< i2c_ok with every byte
    uint16_t short_ok = 0;   ///< i2c_ok without them: the defect
    uint16_t fault = 0;      ///< i2c_dma_fault
    uint16_t nack = 0;       ///< i2c_nack_data
    uint16_t other = 0;      ///< any other answer, or none
    uint16_t early = 0;      ///< answered with the load up
    uint16_t more = 0;       ///< the far end gave more than the tenure asked
    uint16_t next_bad = 0;   ///< the read behind it not i2c_ok, or its bytes not consecutive
    uint8_t next_last = 0;   ///< the read behind it: the last row's status
    uint32_t entries = 0;    ///< the most event entries a tenure took
    uint16_t stormed = 0;
    uint16_t took_min = 0xFFFFu;
    uint16_t took_max = 0;
};

/// One tenure of tx_n written and rx_n read under the load (or none), then the read behind
/// it. The peer serves a short window; the plain host reads its report afterwards.
void row(uint8_t tx_n, uint8_t rx_n, uint16_t late_us, bool load, Row& out, uint8_t nack_at = 0, bool mask = false) {
    const uint8_t seed = 0x40;
    twilink::Params a{};
    a.count = 0;
    a.ms = 40;
    a.addr = twilink::dut_addr;
    a.seed = seed;
    a.pattern = twilink::pattern_counting;
    a.nack_at = nack_at;
    (void)peer_act(Op::serve, a);
    dma_host_live = true;
    (void)DmaHost::init(clock);
    for (uint8_t i = 0; i < tx_n; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0x20u + i);
    }
    for (uint8_t i = 0; i < rx_n; ++i) {
        rx_buf[i] = 0xEE;
    }
    DmaHost::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.tx_len = tx_n;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(rx_buf));
    r.rx_len = rx_n;
    r.speed = link_speed;
    r.engine = I2cEngine::dma;
    host_done = false;
    host_isr_entries = 0;
    host_stormed = false;
    if (load && late_us == 0u) {
        load_start();
    }
    const bool at_once = DmaHost::start(r);
    if (load && late_us != 0u) {
        (void)delay_us(clock, late_us);
        load_start();
    }
    if (mask) {
        (void)delay_us(clock, masked_from_us);
        InterruptGuard guard;
        (void)delay_us(clock, masked_us);
    }
    // The load's 30000 beats of memory to memory take a few milliseconds
    // at most; 50 ms bounds each wait on it.
    constexpr uint32_t load_bound_us = 50'000u;
    (void)brio::wait_until<Ruler>([load] { return !load || Load::remaining() == 0u || host_done; },
                                  load_bound_us);   // `early` below reads what it left
    // Beats landing as the load's last one does may answer between the two looks: only a
    // count still standing behind the answer says it came with the load up.
    const bool early = load && host_done && Load::remaining() != 0u;
    // The caller's bound on the tenure: 30 ms, a hundred times the
    // longest row's 300 us of wire.
    if (!at_once) {
        (void)brio::wait_until<Ruler>([] { return host_done; }, 30'000u);   // judged as `answered`
    }
    const bool answered = at_once || host_done;
    const uint8_t st = answered ? DmaHost::status() : no_answer;
    const uint32_t entries = host_isr_entries;
    const bool stormed = host_stormed;
    (void)brio::wait_until<Ruler>([load] { return !load || Load::remaining() == 0u; },
                                  load_bound_us);   // stopped either way on the next line
    Load::stop();
    if (!answered) {
        (void)DmaHost::recover();
    }
    uint8_t next[next_n] = {};
    const uint8_t next_st = dma_tenure(twilink::dut_addr, nullptr, 0, next, next_n, link_speed);
    dma_host_down();
    settle_ms(60);
    twilink::Report rep{};
    const uint16_t took = peer_report(rep) ? rep.count : uint16_t{0xFFFF};
    const uint16_t asked = static_cast<uint16_t>(tx_n + rx_n + next_n);
    bool whole = took >= asked;
    for (uint8_t i = 0; i < rx_n; ++i) {
        whole = whole && rx_buf[i] == twilink::pattern_value(twilink::pattern_counting, seed, i);
    }
    bool next_good = next_st == i2c_ok;
    for (uint8_t i = 1; i < next_n; ++i) {
        next_good = next_good && next[i] == static_cast<uint8_t>(next[i - 1u] + 1u);
    }
    out.rows = static_cast<uint16_t>(out.rows + 1u);
    if (st == i2c_ok) {
        if (whole) {
            out.ok = static_cast<uint16_t>(out.ok + 1u);
        } else {
            out.short_ok = static_cast<uint16_t>(out.short_ok + 1u);
        }
    } else if (st == i2c_dma_fault) {
        out.fault = static_cast<uint16_t>(out.fault + 1u);
    } else if (st == i2c_nack_data) {
        out.nack = static_cast<uint16_t>(out.nack + 1u);
    } else {
        out.other = static_cast<uint16_t>(out.other + 1u);
    }
    out.early = static_cast<uint16_t>(out.early + (early ? 1u : 0u));
    out.more = static_cast<uint16_t>(out.more + (took != 0xFFFFu && took > asked ? 1u : 0u));
    out.next_bad = static_cast<uint16_t>(out.next_bad + (next_good ? 0u : 1u));
    out.next_last = next_st;
    out.stormed = static_cast<uint16_t>(out.stormed + (stormed ? 1u : 0u));
    out.entries = entries > out.entries ? entries : out.entries;
    out.took_min = took < out.took_min ? took : out.took_min;
    out.took_max = took > out.took_max ? took : out.took_max;
}

void print_row(const char* what, const Row& r) {
    print(serial, "  ", what, ", ", r.rows, " rows: i2c_ok whole ", r.ok, ", i2c_ok short ", r.short_ok,
          ", i2c_dma_fault ", r.fault, ", i2c_nack_data ", r.nack, ", else ", r.other, "; with the load up ", r.early,
          "; event entries at most ", r.entries, r.stormed != 0u ? ", STORMED" : "", "; the far end counted ", r.took_min, " to ", r.took_max,
          ", more than asked in ", r.more, ", the next read off in ", r.next_bad, crlf);
}

/// THE STRETCHED END: a write of 3 the peer's target stretches, its completion served
/// behind its last byte - so end_behind() runs, finds TxE, requests the STOP and polls
/// for it to leave CTLR1 while the target still holds SCL. twi_peer spends its hold S
/// at the address match and before it takes each data byte, and its block stretches
/// SCL behind a byte while its data register is still full. So at 100 kHz, from the
/// START's request: SCL stands S behind the address; byte 1 ends at about 185 + S us,
/// byte 2 enters the shifter and the channel's block completes (byte 3 into DATAR);
/// byte 2 waits behind the target's full register until about 185 + 2S, so byte 3's
/// acknowledge and BTF come at about 275 + 2S, and SCL stays held until about 185 + 3S.
/// The interrupts are masked from 180 + S - 3000 us to 360 + 2S + 3000 us. The margin
/// counts BOTH clocks: the peer's stretch on its crystal, and this board's span on
/// its HSI (the suite's PLL source), whose data-sheet bound puts up to 1.6 ms on the
/// 91 ms to the masked span's far end (0.6 ms measured on the bench's board), and the
/// peer's own loop turns, microseconds; 3 ms on each side covers both events.
/// So some 41.8 ms of the hold are left when the vector runs, against the poll's
/// bound: 100 000 turns of end_behind()'s STOP poll, five instructions with one APB
/// load of CTLR1 in the release listing of both series - under the 28 cycles letter
/// t measures for its longer STK-timed poll, so the bound runs out within 2.8 M
/// cycles, 29 ms at 96 MHz, with the clock still held. That poll is spent INSIDE the
/// channel's vector, the documented cost of a completion found behind a held clock
/// (i2c.hpp, end_behind()): TIM4, free-running at 1 MHz, times the span from the
/// unmask to the answer (host_done), printed. The masked span is served
/// by delay_us() in half-millisecond pieces, each timed on the STK's own counter,
/// which the mask does not stop; the tick's entries it holds off are lost to the
/// kernel's count, which no wait of this row reads across the mask.
constexpr uint16_t stretch_us = 45'000;
constexpr uint32_t stretched_margin_us = 3'000;
constexpr uint32_t stretched_mask_from_us = 180u + stretch_us - stretched_margin_us;
constexpr uint32_t stretched_mask_us = (360u + 2u * stretch_us + stretched_margin_us) - stretched_mask_from_us;

struct Stretched {
    uint8_t status = 0;
    uint16_t took = 0;   ///< the far end's count: the three bytes
    bool freed = false;  ///< STOP out and BUSY down once the hold ended
    uint16_t vector_us = 0;   ///< the vectors' span from the unmask, on TIM4 at 1 MHz
};

Stretched stretched_end() {
    Stretched out{};
    twilink::Params a{};
    a.count = 0;
    a.ms = 400;   // three stretches of 45 ms and the tenure, with room
    a.addr = twilink::dut_addr;
    a.hold_us = stretch_us;
    (void)peer_act(Op::serve, a);
    dma_host_live = true;
    (void)DmaHost::init(clock);
    for (uint8_t i = 0; i < 3u; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0x30u + i);
    }
    DmaHost::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.tx_len = 3;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.speed = link_speed;
    r.engine = I2cEngine::dma;
    host_done = false;
    host_isr_entries = 0;
    host_stormed = false;
    console_drain();
    const bool at_once = DmaHost::start(r);
    Meter::init();
    (void)Meter::configure(
        {.prescaler = static_cast<uint16_t>(SysClock::timclk1_hz / 1'000'000u - 1u), .period = 0xFFFF});
    Meter::enable(true);
    brio::spin_us<Ruler>(stretched_mask_from_us);
    uint16_t unmask_at = 0;
    {
        InterruptGuard guard;
        for (uint32_t t = 0; t < stretched_mask_us; t += 500u) {
            (void)delay_us(clock, 500);
        }
        unmask_at = static_cast<uint16_t>(Meter::count());
    }
    // The pending entry is taken a few cycles after the unmask, so one read right
    // behind it can come first: the span is read when the answer is in (host_done,
    // the completion's last act), bounded at 60 ms of TIM4's 1 MHz count.
    uint16_t span = 0;
    while (!host_done && span < 60'000u) {
        span = static_cast<uint16_t>(static_cast<uint16_t>(Meter::count()) - unmask_at);
    }
    out.vector_us = static_cast<uint16_t>(static_cast<uint16_t>(Meter::count()) - unmask_at);
    meter_off();
    (void)brio::wait_until<Ruler>([] { return host_done; }, 30'000u);   // judged through the status
    out.status = at_once || host_done ? DmaHost::status() : no_answer;
    settle_ms(stretch_us / 1000u + 2u);   // what is left of the hold
    out.freed = !H::stopping() && !H::busy();
    dma_host_down();
    settle_ms(a.ms + 20u);   // past the serve's deadline: the report is whole
    twilink::Report rep{};
    out.took = peer_report(rep) ? rep.count : uint16_t{0xFFFF};
    return out;
}

/// Every byte, answered i2c_ok behind the load, nothing more off the far end than asked, the
/// read behind it clean, the event vector within `entries`.
bool exact(const Row& r, uint16_t asked, uint32_t entries) {
    return r.rows != 0u && r.ok == r.rows && r.early == 0u && r.stormed == 0u && r.next_bad == 0u &&
           r.entries <= entries && r.took_min == asked && r.took_max == asked;
}
}  // namespace ly

void ty_starved() {
    if (!need_peer()) {
        return;
    }
    using ly::next_n;
    using ly::third_byte_us;
    ly::Row plain_w{}, plain_r{}, plain_r2{}, wr2{}, wr8{}, late_w{}, late_wn{}, late_wr{}, held_w{}, held_wn{}, held_wrn{}, rd1{}, rd2{}, rd8{}, late_r{},
        window{};
    for (uint8_t k = 0; k < 8u; ++k) {
        ly::row(8, 0, 0, false, plain_w);
        ly::row(0, 8, 0, false, plain_r);
        ly::row(0, 2, 0, false, plain_r2);
        ly::row(2, 0, 0, true, wr2);
        ly::row(8, 0, 0, true, wr8);
        ly::row(8, 0, third_byte_us, true, late_w);
        ly::row(8, 0, third_byte_us, true, late_wn, 8);
        ly::row(8, 2, third_byte_us, true, late_wr);
        ly::row(8, 0, 0, false, held_w, 0, true);
        ly::row(8, 0, 0, false, held_wn, 8, true);
        ly::row(8, 2, 0, false, held_wrn, 8, true);
        ly::row(0, 1, 0, true, rd1);
        ly::row(0, 2, 0, true, rd2);
        ly::row(0, 8, 0, true, rd8);
        ly::row(0, 8, third_byte_us, true, late_r);
        ly::row(0, 8, ly::window_us, true, window);
    }
    ly::print_row("no load, a write of 8", plain_w);
    ly::print_row("no load, a read of 8", plain_r);
    ly::print_row("no load, a read of 2", plain_r2);
    ly::print_row("the load from the start, a write of 2", wr2);
    ly::print_row("the load from the start, a write of 8", wr8);
    ly::print_row("the load from the third byte, a write of 8", late_w);
    ly::print_row("the same, its last byte refused", late_wn);
    ly::print_row("the load from the third byte, a write of 8 then a read of 2", late_wr);
    ly::print_row("no load, the interrupts masked across a write of 8's end", held_w);
    ly::print_row("the same, its last byte refused", held_wn);
    ly::print_row("the same with a read of 2 behind it, its last written byte refused", held_wrn);
    ly::print_row("the load from the start, a read of 1", rd1);
    ly::print_row("the load from the start, a read of 2", rd2);
    ly::print_row("the load from the start, a read of 8", rd8);
    ly::print_row("the load from the third byte, a read of 8", late_r);
    ly::print_row("the load from the seventh byte, a read of 8", window);
    bench.verdict("with no load every tenure is whole, the far end counting what was asked",
                  ly::exact(plain_w, 8u + next_n, 3u) && ly::exact(plain_r, 8u + next_n, 2u) &&
                      ly::exact(plain_r2, 2u + next_n, 2u));
    bench.verdict("A WRITE STARVED FROM ITS THIRD BYTE answers i2c_ok behind the load, every byte at the far end, no "
                  "fault, the event vector at most 4 entries",
                  ly::exact(late_w, 8u + next_n, 4u) && late_w.fault == 0u);
    bench.verdict("THE SAME WRITE WITH ITS LAST BYTE REFUSED answers i2c_nack_data in every row, never i2c_ok",
                  late_wn.rows != 0u && late_wn.ok == 0u && late_wn.short_ok == 0u && late_wn.nack == late_wn.rows);
    bench.verdict("A WRITE STARVED FROM ITS START: the same", ly::exact(wr2, 2u + next_n, 4u) &&
                                                                  ly::exact(wr8, 8u + next_n, 4u));
    bench.verdict("A WRITE THEN A READ OF TWO, starved from the third byte: every byte both ways, at most 6 entries",
                  ly::exact(late_wr, 8u + 2u + next_n, 6u));
    bench.verdict("A WRITE'S COMPLETION SERVED BEHIND ITS LAST BYTE: every byte, i2c_ok; the last byte refused, "
                  "i2c_nack_data in every row",
                  ly::exact(held_w, 8u + next_n, 3u) && held_wn.rows != 0u && held_wn.nack == held_wn.rows);
    // The refused byte of a write-then-read served behind its end: end_behind() finds
    // TxE and requests the repeated START, SB comes, and the refusal the error vector
    // takes then is the byte's (the pump's `restart` path). JUDGED: the status in
    // every row, no storm, the event vector within the write-then-read's five entries
    // and one re-entry (the section's bound), and the far end's count exactly the
    // eight written - the refused one counted, the read never served. NOT JUDGED: the
    // read behind it. A target that refused a byte sees no STOP it was addressed in
    // (19.12.6, letter o's refusal_ms), so the peer's serve waits out its deadline and
    // does not serve that read - every refused row of this letter shows it, the plain
    // writes' included - which is the staging's, not the driver's.
    print(serial, "  the refused write-then-read served behind its end, each term: i2c_nack_data in ", held_wrn.nack,
          " of ", held_wrn.rows, ", i2c_ok in ", held_wrn.ok + held_wrn.short_ok, ", stormed in ", held_wrn.stormed,
          ", event entries at most ", held_wrn.entries, " (6 allowed), the far end counted ", held_wrn.took_min, " to ",
          held_wrn.took_max, " (8: the written bytes); not judged, the read behind it off in ", held_wrn.next_bad,
          ", the last answered ", held_wrn.next_last, " (the peer's serve after a refusal)", crlf);
    bench.verdict("A WRITE-THEN-READ'S COMPLETION SERVED BEHIND ITS REFUSED LAST BYTE: i2c_nack_data in every row, "
                  "never i2c_ok, no storm, the event vector within six entries, the far end holding the eight "
                  "written bytes",
                  held_wrn.rows != 0u && held_wrn.nack == held_wrn.rows && held_wrn.ok == 0u &&
                      held_wrn.short_ok == 0u && held_wrn.stormed == 0u && held_wrn.entries <= 6u &&
                      held_wrn.took_min == 8u && held_wrn.took_max == 8u);
    constexpr uint8_t stretched_rows = 3;
    uint8_t faults = 0;
    uint8_t freed = 0;
    uint16_t took_lo = 0xFFFFu;
    uint16_t took_hi = 0;
    uint16_t vec_lo = 0xFFFFu;
    uint16_t vec_hi = 0;
    for (uint8_t k = 0; k < stretched_rows; ++k) {
        const ly::Stretched st = ly::stretched_end();
        vec_lo = st.vector_us < vec_lo ? st.vector_us : vec_lo;
        vec_hi = st.vector_us > vec_hi ? st.vector_us : vec_hi;
        faults = static_cast<uint8_t>(faults + (st.status == i2c_dma_fault ? 1u : 0u));
        freed = static_cast<uint8_t>(freed + (st.freed ? 1u : 0u));
        took_lo = st.took < took_lo ? st.took : took_lo;
        took_hi = st.took > took_hi ? st.took : took_hi;
    }
    print(serial, "  a write of 3, every byte stretched ", ly::stretch_us / 1000u,
          " ms, its completion served behind its last byte: i2c_dma_fault in ", faults, " of ", stretched_rows,
          ", the STOP out after the hold in ", freed, ", the far end counted ", took_lo, " to ", took_hi,
          "; the vectors held the core ", vec_lo, " to ", vec_hi, " us from the unmask", crlf);
    bench.verdict("A WRITE'S COMPLETION BEHIND A CLOCK HELD PAST THE POLL'S BOUND answers i2c_dma_fault, the verdict "
                  "unknown, in every row; its STOP goes out when the hold ends; the far end has the three bytes",
                  faults == stretched_rows && freed == stretched_rows && took_lo == 3u && took_hi == 3u);
    bench.verdict("A READ OF TWO STARVED FROM ITS START: the reply exact and THE FAR END GIVES TWO, the next read "
                  "taking the next byte",
                  ly::exact(rd2, 2u + next_n, 3u));
    bench.verdict("A READ OF ONE OR EIGHT STARVED, from its start or its third byte: exact, the far end giving what "
                  "was asked",
                  ly::exact(rd1, 1u + next_n, 3u) && ly::exact(rd8, 8u + next_n, 3u) &&
                      ly::exact(late_r, 8u + next_n, 3u));
    print(serial, "  a load starting on the second-last byte of a read of 8: one more byte off the far end in ",
          window.more, " of ", window.rows, " rows", crlf);
    // AT MOST ONE OVER, from the driver's arithmetic (i2c.hpp, LAST): LAST's NACK lands on the byte after
    // the one the channel moved next to last (19.9's EOT_1). Held off with byte 7 in DATAR, the controller
    // still takes byte 8 into the shifter, acknowledged, and then stands at BTF with SCL low: it clocks
    // nothing more until DATAR is read. The channel back, its read of byte 7 is EOT_1, byte 8 moves to
    // DATAR and the controller clocks byte 9 with the NACK, then the STOP - one byte the far end loaded
    // past the eight, never two. Caught anywhere else, EOT_1 comes before byte 8 is acknowledged: none.
    bench.verdict("A READ OF EIGHT CAUGHT ON ITS SEVENTH BYTE: the reply exact, the far end at most one byte over",
                  window.rows != 0u && window.ok == window.rows && window.took_min >= 8u + next_n &&
                      window.took_max <= 8u + next_n + 1u);
    bench.verdict("and the command channel is back", command(Op::ping));
}


// ---------------------------------------------------------------------------
// q - a channel that does not serve
// ---------------------------------------------------------------------------

/// I2C1's two channels, read by letter q. Channel 7 is also where table
/// 11-5 wires USART2's transmit request, channel 6 TIM3's first compare:
/// letter q stages a request of each by register, with no channel given
/// to it - the image gives both channels to I2C1 alone (docs/design/dma.md,
/// "The ownership rule"; test/family_ch32vx03/neg/ refuses USART2's
/// transport with its transmit engine beside the I2C host's engines).
static_assert(DmaRequestOf<DmaRequest::usart2_tx>::channel == DmaRequestOf<DmaRequest::i2c1_rx>::channel,
              "table 11-5: USART2's transmit request and I2C1's receive request share a "
              "channel");
using Ch7 = DmaChannel<1, DmaRequestOf<DmaRequest::i2c1_rx>::channel>;
using Ch6 = DmaChannel<1, DmaRequestOf<DmaRequest::i2c1_tx>::channel>;

/// A REQUEST HELD ON A CHANNEL BY A PERIPHERAL WHOSE CLOCK IS GATED - the
/// state a release that does not pulse its block's reset leaves
/// (docs/ch32vx03/dma.md, "A released requester") - made here at the
/// register level, on purpose, to stage a channel that does not serve.
/// Channel 7: USART2 with DMAT and an idle transmitter, its TXE request
/// raised at once, then the gate closed. Channel 6: TIM3's channel 1
/// compare with CC1DE (table 11-5's TIM3_CH1 row), one match, the counter
/// stopped and the gate closed. Neither touches a pad, and each is let go
/// by its block's reset line, which acts with the clock gated.
void hold_channel7() {
    using U = Usart<2>;
    U::bus_clock(true);
    U::reset();
    U::dma_transmit(true);
    U::transmitter(true);
    U::enable(true);
    (void)delay_us(clock, 20);
    U::bus_clock(false);
}
void free_channel7() { Usart<2>::reset(); }

using Holder6 = Tim<3>;
static_assert(DmaRequestOf<DmaRequest::tim3_ch1>::channel ==
                  DmaRequestOf<DmaRequest::i2c1_tx>::channel,
              "table 11-5: TIM3's channel 1 request and I2C1's transmit request share a "
              "channel");
void hold_channel6() {
    Holder6::init();
    (void)Holder6::configure(TimConfig{.prescaler = 0, .period = 0xFFFF});
    (void)Holder6::set_compare(0, 16);
    Holder6::interrupts(Holder6::compare_dma(0), true);
    Holder6::enable(true);
    (void)delay_us(clock, 20);
    Holder6::enable(false);
    Holder6::bus_clock(false);
}
void free_channel6() { Holder6::reset(); }

/// One DMA read of `n` from the far target, waited out.
uint8_t engined_read(uint8_t n, I2cSpeed speed, uint32_t& cycles) {
    for (uint8_t i = 0; i < n; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint32_t c0 = Ticker::cycles();
    const uint8_t st = dma_tenure(twilink::dut_addr, nullptr, 0, rx_buf, n, speed);
    cycles = Ticker::cycles() - c0;
    return st;
}

void tq_dead_channel() {
    if (!need_peer()) {
        return;
    }

    // A WRITE OVER A TRANSMIT CHANNEL THAT DOES NOT SERVE: TIM3's request
    // held on channel 6, the gate closed under it. The channel moves one
    // item on its enable and waits for that request to fall, which it never
    // does: BTF stands with the event vector down, and nothing answers but
    // the caller's bound (dma_tenure()'s, then recover()).
    for (uint8_t i = 0; i < 32u; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0x30u + i);
    }
    PeerServe w = arm_serve(0x00);
    hold_channel6();
    dma_host_up();
    host_stormed = false;
    const uint8_t wr = w.armed ? dma_tenure(twilink::dut_addr, tx_buf, 32, nullptr, 0,
                                            I2cSpeed::fast_400k)
                               : no_answer;
    const uint16_t left6 = Ch6::remaining();
    const uint32_t wr_entries = host_isr_entries;
    const bool wr_storm = host_stormed;
    free_channel6();
    dma_host_down();
    (void)collect_serve(w);
    print(serial, "  a DMA write of 32 over channel 6 held by TIM3: status ", wr,
          wr == no_answer ? " (no answer)" : "", ", the far target took ", w.received,
          ", the channel's count ", left6, ", event entries ", wr_entries, wr_storm ? ", STORMED" : "", crlf);
    // THE ENTRIES' BOUND, as letter y derives it: the event line is down for a DMA block, so the
    // vector hears the START's SB and the address's ADDR, two, and one more for a re-entry of a line
    // still high as the handler returns - three. A level re-entering without end would be a storm.
    constexpr uint32_t opening_entries = 2u + 1u;
    bench.verdict("A WRITE OVER A CHANNEL THAT DOES NOT SERVE never completes - no status claimed, never i2c_ok "
                  "with the bytes missing - its event vector entered for the START and the address alone (at "
                  "most 3 entries, a re-entry counted), not stormed",
                  wr == no_answer && wr_entries <= opening_entries && !wr_storm && w.received < 32u);
    PeerServe w2 = arm_serve(0x00);
    dma_host_up();
    const uint8_t wr2 = w2.armed ? dma_tenure(twilink::dut_addr, tx_buf, 32, nullptr, 0,
                                              I2cSpeed::fast_400k)
                                 : no_answer;
    dma_host_down();
    (void)collect_serve(w2);
    bench.verdict("... and with the held request let go by TIM3's reset line, the same "
                  "write lands whole",
                  wr2 == i2c_ok && w2.received == 32u);

    // A READ OVER A RECEIVE CHANNEL THAT DOES NOT SERVE: USART2's request
    // held on channel 7. RxNE and BTF stand with nothing to take them, and
    // the event vector must not be what hears them: the tenure is the
    // caller's bound to answer, and recover() - the verb the per-bus
    // timeout calls - puts the host back.
    PeerServe rs = arm_serve(0x63);
    hold_channel7();
    dma_host_up();
    host_stormed = false;
    uint8_t rd = no_answer;
    uint32_t entries = 0;
    if (rs.armed) {
        DmaHost::Request r{};
        r.addr = twilink::dut_addr;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
        r.tx_len = 0;
        r.rx = lend<Lease::reply>(rx_buf);
        r.rx_len = 16;
        r.speed = I2cSpeed::fast_400k;
        r.engine = I2cEngine::dma;
        host_done = false;
        host_isr_entries = 0;
        if (DmaHost::start(r)) {
            rd = DmaHost::status();
        } else {
            const uint32_t t0 = Ticker::millis();
            while (!host_done && Ticker::millis() - t0 < 50u) {
            }
            rd = host_done ? DmaHost::status() : no_answer;
        }
        entries = host_isr_entries;
        if (rd == no_answer) {
            (void)DmaHost::recover();
        }
    }
    const bool stormed = host_stormed;
    print(serial, "  a DMA read of 16 over channel 7 held by USART2: status ", rd,
          rd == no_answer ? " (no answer: the caller's 50 ms bound)" : "", ", the event vector ",
          entries, " entries", stormed ? " - STORMED, silenced by the suite" : "",
          ", the channel's count ", Ch7::remaining(), crlf);
    bench.verdict("A READ OVER A CHANNEL THAT DOES NOT SERVE leaves the thread running: the "
                  "event vector entered for the START and the address alone (at most 3 "
                  "entries, a re-entry counted, as for the write), no storm, and the tenure "
                  "answered by the caller's bound and recover()",
                  rd == no_answer && !stormed && entries <= opening_entries);

    // The far target, mid-byte when the host was reset, clocked free; the
    // channel freed; the same read again.
    (void)DmaHost::unstick();
    free_channel7();
    dma_host_down();
    (void)collect_serve(rs);
    PeerServe rs2 = arm_serve(0x63);
    dma_host_up();
    uint32_t cycles = 0;
    const uint8_t rd2 = rs2.armed ? engined_read(16, I2cSpeed::fast_400k, cycles) : no_answer;
    bool exact = rd2 == i2c_ok;
    for (uint8_t i = 0; i < 16u && exact; ++i) {
        exact = rx_buf[i] == twilink::pattern_value(twilink::pattern_counting, 0x63, i);
    }
    dma_host_down();
    (void)collect_serve(rs2);
    bench.verdict("... and with the held request let go by USART2's reset line, a read of "
                  "sixteen byte-exact",
                  exact);
    bench.verdict("the command channel is back", command(Op::ping));
}

// ---------------------------------------------------------------------------
// s - the same owner over the request its release left standing
// ---------------------------------------------------------------------------

/// docs/design/dma.md's release contract on this family: release() gates the
/// block and pulses no reset, so a request DMAEN raised over RxNE and no
/// channel took stays frozen on channel 7's OR behind the closed gate; the
/// channel being I2C1's receive request's alone for the whole image, the one
/// that can meet it is the same host initialized again, and its init()
/// starts from the block's reset. One serve of the far target's covers both
/// reads, so no other host type touches I2C1 between the release and the
/// read that judges it: the counting pattern goes on from tenure to tenure,
/// and the read is judged as sixteen consecutive values - a stray item from
/// the abandoned read would stand first, out of step.
void ts_same_owner() {
    if (!need_peer()) {
        return;
    }
    const PeerServe m = arm_serve(0x51);
    dma_host_up();
    DmaHost::Request r{};
    r.addr = twilink::dut_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    r.tx_len = 0;
    r.rx = lend<Lease::reply>(rx_buf);
    r.rx_len = 32;
    r.speed = I2cSpeed::standard_100k;
    r.engine = I2cEngine::dma;
    host_done = false;
    host_isr_entries = 0;
    if (m.armed) {
        (void)DmaHost::start(r);
    }
    // A millisecond into the block - some ten bytes at 100 kHz - the channel
    // is stopped under it: the next byte lands in DATAR and the one after it
    // in the shifter, BTF holding the clock, RxNE standing under DMAEN.
    settle_ms(1);
    DmaRxEngine<1, Ch7::number>::stop();
    settle_ms(3);
    const uint16_t star1 = H::status1();
    const uint16_t ctlr2 = H::regs().CTLR2;
    const bool standing = (star1 & i2c_rxne) != 0u && (ctlr2 & i2c_dmaen) != 0u;
    dma_host_live = false;
    DmaHost::release();
    settle_ms(1);

    // THE SAME HOST AGAIN: init() pulses the reset first; the far target,
    // left mid-byte, is clocked free; then a read of sixteen on the engines
    // from the same serve.
    dma_host_live = true;
    const bool again = DmaHost::init(clock);
    (void)DmaHost::unstick();
    for (uint8_t i = 0; i < 16u; ++i) {
        rx_buf[i] = 0xEE;
    }
    host_done = false;
    host_isr_entries = 0;
    host_stormed = false;
    const uint8_t rd = m.armed ? dma_tenure(twilink::dut_addr, nullptr, 0, rx_buf, 16, I2cSpeed::standard_100k)
                               : no_answer;
    const uint16_t left7 = Ch7::remaining();
    bool in_step = rd == i2c_ok;
    for (uint8_t i = 1; i < 16u && in_step; ++i) {
        in_step = rx_buf[i] == static_cast<uint8_t>(rx_buf[i - 1u] + 1u);
    }
    dma_host_down();
    PeerServe got = m;
    (void)collect_serve(got);
    print(serial, "  I2C1's read stopped under its block (STAR1 ", hex(star1), ", CTLR2 ", hex(ctlr2),
          "), the host released and initialized again; then a DMA read of 16: status ", rd,
          in_step ? ", sixteen consecutive values from " : ", OUT OF STEP from ", hex(rx_buf[0]),
          ", the channel's count ", left7, host_stormed ? ", the event vector STORMED" : "", crlf);
    bench.verdict("THE SAME OWNER OVER ITS OWN HELD REQUEST, I2C1's receive: a DMA read abandoned with RxNE "
                  "standing under DMAEN and the host released, the same host initialized again - its reset "
                  "first - reads sixteen bytes in step on channel 7, its count at zero",
                  m.armed && standing && again && in_step && left7 == 0u && !host_stormed);
    bench.verdict("the command channel is back", command(Op::ping));
}

// ===========================================================================
// u - the bus error, staged on this board's own SDA pad
// ===========================================================================

/// What one staged bus error left.
struct BusErrorRun {
    bool staged = false;          ///< the nine rises seen and the misplaced STOP made inside the ninth's high
    uint8_t rises = 0;            ///< SCL rises counted before the STOP was made (nine when staged)
    uint8_t status = no_answer;   ///< the tenure's answer
    uint32_t er_entries = 0;      ///< the error vector's entries over the tenure
    uint16_t ctlr1 = 0;           ///< CTLR1 two milliseconds after the answer
    uint16_t star2 = 0;           ///< STAR2 then
    bool lines_high = false;      ///< SCL and SDA both high then
    uint8_t next = no_answer;     ///< the next tenure on the same host: a write to nobody
};

/// One SCL edge waited for, the level `high`, bounded: 100 us on the ruler
/// is ten periods at 100 kHz, so a missing edge is a stage that failed, not
/// a slow bus.
bool scl_reaches(bool high) {
    return brio::cycles_until<Ruler>([high] { return SclPin::read() == high; }, 100u).has_value();
}

/// The same with interrupts masked, where the ruler, built on the kernel
/// tick, may not be read (util/test_wait.hpp, "Who calls what"): bounded
/// in TURNS instead. A turn is one pad read through the GPIO port's input
/// register and a compare and a branch, two cycles at the least at 96 MHz,
/// so 4800 turns last 100 us at the least - ten SCL periods at 100 kHz, an
/// edge that does not come being a stage that failed - and, at the bus
/// read's few cycles a turn, well under a millisecond masked at the most.
bool scl_reaches_masked(bool high) {
    constexpr uint32_t turns = 4800u;   // 100 us x 96 cycles / 2 cycles a turn at the least
    for (uint32_t i = 0; i < turns; ++i) {
        if (SclPin::read() == high) {
            return true;
        }
    }
    return false;
}

/// A WRITE OF TWO BYTES TO AN ADDRESS NOBODY ANSWERS, at 100 kHz, through
/// the host `HostT` on the engine its requests name, and a STOP made where
/// none belongs (RM 19.5.1, BERR: "a START or STOP condition ... detected
/// in a non-valid position"). The ninth clock of the address is the
/// acknowledge: the controller lets SDA go for it, so nothing but this
/// board's pad drives SDA there and no arbitration is judged on it. The pad
/// pulls SDA low after the eighth clock falls (the address acknowledged:
/// no NACK) and lets it go once the ninth has risen and 1 us has passed -
/// SDA rising with SCL high, 4 us before SCL falls (CCR 240 at PB1 48 MHz:
/// 5 us high). The first rise is waited for with interrupts open (the
/// event vector writes the address at SB, before any clock); the eight
/// after it are counted with interrupts masked, some 80 us, so no handler
/// moves the pad's moment out of the ninth clock's high half.
template <typename HostT>
BusErrorRun bus_error_run() {
    BusErrorRun run{};
    tx_buf[0] = 0xA5;
    tx_buf[1] = 0x5A;
    typename HostT::Request r{};
    r.addr = nobody_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.tx_len = 2;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.rx_len = 0;
    r.speed = I2cSpeed::standard_100k;
    r.engine = engine_of<HostT>;
    host_done = false;
    host_isr_entries = 0;
    const uint32_t er0 = error_isr_entries;
    const bool at_once = HostT::start(r);
    if (!at_once && scl_reaches(false) && scl_reaches(true)) {
        run.rises = 1;
        InterruptGuard guard;
        bool edges = true;
        while (edges && run.rises < 8u) {
            edges = scl_reaches_masked(false) && scl_reaches_masked(true);
            run.rises = static_cast<uint8_t>(run.rises + (edges ? 1u : 0u));
        }
        if (edges && scl_reaches_masked(false)) {
            inject_start();   // SDA low through the eighth clock's low half: the address acknowledged
            if (scl_reaches_masked(true)) {
                run.rises = 9;
                (void)delay_us(clock, 1);   // the STK's own count: right with interrupts masked (qingke/delay.hpp)
                inject_stop();              // SDA rising with SCL high: the misplaced STOP
                // Staged only if SCL was still high once SDA had risen: a
                // release that slipped past the high half is a legal level
                // change under a low clock, no misplaced STOP.
                run.staged = SclPin::read();
            }
        }
        if (!run.staged) {
            inject_stop();
        }
    }
    const bool answered =
        at_once || brio::wait_ticks<P>([] { return host_done; }, tenure_bound_ms);   // judged as the status
    run.status = answered ? HostT::status() : no_answer;
    run.er_entries = error_isr_entries - er0;
    if (!answered) {
        (void)HostT::recover();
    }
    settle_ms(2);
    run.ctlr1 = H::regs().CTLR1;
    run.star2 = H::status2();
    run.lines_high = SclPin::read() && SdaPin::read();
    uint8_t w[2] = {0x11, 0x22};
    if constexpr (HostT::has_dma) {
        run.next = dma_tenure(nobody_addr, w, 2, nullptr, 0, I2cSpeed::standard_100k);
    } else {
        run.next = host_tenure(nobody_addr, w, 2, nullptr, 0, I2cSpeed::standard_100k);
    }
    return run;
}

void print_bus_error(const char* name, const BusErrorRun& run) {
    print(serial, "  ", name, ": ", run.staged ? "the misplaced STOP made" : "NOT STAGED", " (", run.rises,
          " SCL rises), status ", run.status, " (i2c_bus_error = ", i2c_bus_error, "), error vector entries ",
          run.er_entries, crlf);
    print(serial, "    2 ms on: CTLR1 ", hex(run.ctlr1), " STAR2 ", hex(run.star2), ", lines ",
          run.lines_high ? "high" : "NOT BOTH HIGH", "; the next write to nobody answered ", run.next,
          " (i2c_nack_addr = ", i2c_nack_addr, ")", crlf);
}

bool bus_error_whole(const BusErrorRun& run) {
    return run.staged && run.status == i2c_bus_error && run.er_entries >= 1u &&
           (run.ctlr1 & (i2c_start | i2c_stop)) == 0u && (run.star2 & (i2c_msl | i2c_busy)) == 0u &&
           run.lines_high && run.next == i2c_nack_addr;
}

void tu_bus_error() {
    host_ready();
    if (!wire_pulled_up()) {
        bench.verdict("the I2C wires are held up (the pair's pull-ups): the bus error wants a bus", false);
        return;
    }
    const BusErrorRun plain = bus_error_run<Host>();
    print_bus_error("the plain host, its event vector", plain);
    dma_host_up();
    const BusErrorRun engined = bus_error_run<DmaHost>();
    dma_host_down();
    print_bus_error("the DMA host, its engines named", engined);
    bench.verdict("the misplaced STOP was made inside the address's ninth clock, both hosts",
                  plain.staged && engined.staged);
    bench.verdict("THE BUS ERROR ENDS THE TENURE: i2c_bus_error through the error vector, the controller "
                  "out of master mode with no START or STOP left requested, both lines high two "
                  "milliseconds on, and the next tenure on the same host exact (i2c_nack_addr) - the "
                  "plain host",
                  bus_error_whole(plain));
    bench.verdict("and the same through the DMA host", bus_error_whole(engined));
}

// ===========================================================================
// the banner
// ===========================================================================

void banner() {
    print(serial, crlf, "test_vx03_i2c - the I2C of RM ch. 19 on I2C1 (PB6/PB7), on ",
          device::part_name, crlf,
          "  the bus goes to a peer board running `twi_peer` (command address ",
          hex(twilink::command_addr), ") - every letter but a, j and u needs it, and fails "
          "in words when it does not answer",
          crlf, "  PB1 runs at ", SysClock::pclk1_hz / 1'000'000u,
          " MHz: CTLR2.FREQ cannot state more than 60 (19.12.2)", crlf,
          "  the wire now: SCL ", SclPin::read() ? "high" : "LOW", ", SDA ",
          SdaPin::read() ? "high" : "LOW", crlf);
    bench.menu();
}

// ===========================================================================
// t - the two bounds of start() against their names
// ===========================================================================
//
// THE INSTRUMENT. Ticker::cycles() around start(), a count being one cycle of HCLK;
// the read's own cost is inside the figure (a read of it is some 60 cycles), so a figure reads high by
// it, never low. The row with the STK stopped times on TIM3 at 1 us a count, the
// instrument's resolution there.
//
// What is judged: the name, bus_free_us or stop_drain_us in cycles, is the floor,
// since the wait counts it on the STK from its first read and ends no earlier
// (i2c.hpp, poll_for_us()); with the STK stopped the floor is the budget's, a poll
// being more than poll_min_cycles = 8 (the loop over an idle wire is 23
// instructions in the release listing). THE CEILINGS ARE PRINTED, NOT JUDGED: what
// start() costs around the wait, one poll and a tick landing in the last one are
// cycles of peripheral loads (STAR2 on PB1, the pads' INDR on PB2, the STK's
// counter) whose cost no written source states - that poll's 23 instructions, 4
// loads and 3 taken branches count 30 cycles at one an instruction and one more
// for each load and each taken branch, and the stopped row measures 40 on the
// CH32V203C8T6 - so each figure is printed beside its name.
constexpr uint32_t bound_per_us = SysClock::hz / 1'000'000u;
constexpr uint32_t bus_free_named = 100;
constexpr uint32_t stop_drain_named = 5'000;
/// With the STK stopped: the budget is the bound over 8 cycles a poll.
constexpr uint32_t budget_of(uint32_t us) { return us * bound_per_us / 8u; }

Host::Request nobody_probe() {
    Host::Request r{};
    r.addr = nobody_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.speed = link_speed;
    return r;
}

/// What the last start_cycles() returned: true when start() answered the request itself.
bool start_answered = false;

uint32_t start_cycles(const Host::Request& r) {
    host_done = false;
    host_isr_entries = 0;
    console_drain();
    const uint32_t c0 = Ticker::cycles();
    start_answered = Host::start(r);
    return Ticker::cycles() - c0;
}

/// A write of two bytes the client holds, its reply waited for: behind it the
/// client still holds SCL with the host's STOP standing. The hold is 45 ms, over
/// either bound with the counter running or stopped.
bool stand_stop(I2cSpeed speed) {
    host_ready();
    settle_ms(5);
    twilink::Params held{};
    held.count = 16;
    held.ms = 200;
    held.addr = twilink::dut_addr;
    held.hold_us = 45'000;
    if (!peer_act(Op::serve, held)) {
        return false;
    }
    host_ready();
    return host_tenure(twilink::dut_addr, tx_buf, 2, nullptr, 0, speed) == i2c_ok && H::stopping();
}

/// A probe of the peer's command channel: an address phase and nothing else, the
/// peer's serve keeping its client elsewhere until its deadline.
Host::Request command_probe(I2cSpeed speed) {
    Host::Request r = kl::request(twilink::command_addr, kl::out_a);
    r.tx_len = 0;
    r.speed = speed;
    return r;
}

/// One request through an arbiter: its one reply and the time to it, post to reply.
struct ArbAnswer {
    uint8_t replies;
    uint8_t status;
    uint32_t us;
};

ArbAnswer ask_arbiter(const Host::Request& r) {
    kl::Probe::clear_tally();
    const uint32_t c0 = Ticker::cycles();
    post<kl::I2cArb>(r);
    kl::pump_until(1, 100);
    const uint32_t us = (Ticker::cycles() - c0) / bound_per_us;
    return {kl::Probe::n, kl::Probe::replies[0], us};
}

ArbAnswer ask_untimed(const Host::Request& r, uint32_t ms) {
    kl::Probe::clear_tally();
    const uint32_t c0 = Ticker::cycles();
    post<kl::I2cArbUntimed>(r);
    kl::pump_until(1, ms);
    const uint32_t us = (Ticker::cycles() - c0) / bound_per_us;
    return {kl::Probe::n, kl::Probe::replies[0], us};
}

/// A request through whichever arbiter the round names.
ArbAnswer ask_of(bool timed, const Host::Request& r, uint32_t ms) {
    return timed ? ask_arbiter(r) : ask_untimed(r, ms);
}

/// THE RUN-OUT THROUGH THE ARBITER, one row: a write of two the client holds, its
/// reply taken, and a request posted right behind it, under that hold's second half
/// with the host's STOP standing. It is answered by start() itself: i2c_timeout, one
/// reply, CTLR1's STOP still up and no START, BUSY up, no reset and no vector. The
/// hold over, the STOP is out and BUSY down with nothing done, and the next request
/// is on the wire. Under the 20 ms per-bus timeout the client holds 15 ms, or the
/// write itself would meet the timeout; with none it holds 45.
///
/// Judged: post to reply no shorter than stop_drain_us. Printed: how much longer,
/// beside the kernel's turn read on a request refused with nothing on the wire (the
/// same post, dispatch and reply with no wait in them), and the next request's time
/// on the wire - the ceilings rest on the cycles letter t's comment says no written
/// source states.
bool run_out_row(I2cSpeed speed, bool timed) {
    const uint16_t hold_us = timed ? 15'000 : 45'000;
    constexpr uint8_t stands = 3;
    uint32_t lo = 0xFFFFFFFFu;
    uint32_t hi = 0;
    uint32_t turn_hi = 0;
    uint32_t next_hi = 0;
    uint8_t clean = 0;
    for (uint8_t k = 0; k < stands; ++k) {
        host_ready();
        settle_ms(5);
        twilink::Params held{};
        held.count = 16;
        held.ms = 200;
        held.addr = twilink::dut_addr;
        held.hold_us = hold_us;
        const bool accepted = peer_act(Op::serve, held);
        kl::BusKernel::init_all();
        bus_ao_live = true;
        bus_ao_untimed = !timed;
        Host::Request refused = command_probe(speed);
        refused.addr = 0x00;
        const ArbAnswer turn = ask_of(timed, refused, 10);
        Host::Request w = kl::request(twilink::dut_addr, kl::out_a);
        w.tx_len = 2;
        w.speed = speed;
        const ArbAnswer through = ask_of(timed, w, 150);
        const bool stood = H::stopping();
        const uint16_t resets0 = Host::unwedges();
        host_isr_entries = 0;
        console_drain();
        const ArbAnswer a = ask_of(timed, command_probe(speed), 30);
        const uint16_t c1 = H::regs().CTLR1;
        const bool untouched = (c1 & i2c_stop) != 0u && (c1 & i2c_start) == 0u && H::busy() && host_isr_entries == 0u;
        kl::drain(hold_us / 1000u + 2u);
        const bool freed = !H::stopping() && !H::busy();
        const ArbAnswer next = ask_of(timed, command_probe(speed), 30);
        kl::drain(2);
        bus_ao_untimed = false;
        bus_ao_live = false;
        lo = a.us < lo ? a.us : lo;
        hi = a.us > hi ? a.us : hi;
        turn_hi = turn.us > turn_hi ? turn.us : turn_hi;
        next_hi = next.us > next_hi ? next.us : next_hi;
        if (accepted && turn.replies == 1u && turn.status == i2c_rejected && through.replies == 1u && through.status == i2c_ok &&
            stood && a.replies == 1u && a.status == i2c_timeout && a.us >= stop_drain_named && untouched &&
            freed && next.replies == 1u && (next.status == i2c_ok || next.status == i2c_nack_addr) &&
            Host::unwedges() == resets0) {
            ++clean;
        }
        host_ready();
        settle_ms(220);
    }
    print(serial, "  a run-out through the arbiter, ", timed ? "a 20 ms timeout" : "no timeout", ", ", i2c_speed_hz(speed) / 1000u,
          " kHz: i2c_timeout in ", lo, " to ", hi, " us, the kernel's turn ", turn_hi, " us, the next on the wire in ", next_hi,
          " us at most, sound ", clean, " of ", stands, crlf);
    return clean == stands;
}

/// Requests waiting behind the tenure when its reply comes: each spends the bound in
/// one dispatch of the arbiter (begin_waiting()), and each is answered. A write of two
/// under a 15 ms hold and two probes queued behind it: 15 ms, then 5 and 5 - the
/// floor judged, what it took printed (the ceiling as run_out_row()'s).
bool run_out_queue() {
    constexpr uint32_t hold_us = 15'000;
    host_ready();
    settle_ms(5);
    twilink::Params held{};
    held.count = 16;
    held.ms = 200;
    held.addr = twilink::dut_addr;
    held.hold_us = hold_us;
    const bool accepted = peer_act(Op::serve, held);
    kl::BusKernel::init_all();
    bus_ao_live = true;
    Host::Request w = kl::request(twilink::dut_addr, kl::out_a);
    w.tx_len = 2;
    w.speed = link_speed;
    kl::Probe::clear_tally();
    const uint32_t c0 = Ticker::cycles();
    post<kl::I2cArb>(w);
    post<kl::I2cArb>(command_probe(link_speed));
    post<kl::I2cArb>(command_probe(link_speed));
    kl::pump_until(3, 60);
    const uint32_t us = (Ticker::cycles() - c0) / bound_per_us;
    const uint8_t n = kl::Probe::n;
    kl::drain(hold_us / 1000u + 2u);
    const bool freed = !H::stopping() && !H::busy();
    bus_ao_live = false;
    print(serial, "  two requests waiting behind a 15 ms hold: replies ", n, ", status ", kl::Probe::replies[0], " ",
          kl::Probe::replies[1], " ", kl::Probe::replies[2], ", all in ", us, " us", crlf);
    const bool ok = accepted && n == 3u && kl::Probe::replies[0] == i2c_ok && kl::Probe::replies[1] == i2c_timeout &&
                    kl::Probe::replies[2] == i2c_timeout && us >= hold_us + 2u * stop_drain_named && freed;
    host_ready();
    settle_ms(220);
    return ok;
}

/// A BUSY left standing by hand: a START, SDA let go under a low SCL, SCL let go.
bool stand_busy() {
    host_ready();
    (void)delay_us(clock, 50);
    inject_start();
    (void)delay_us(clock, 20);
    SclPin::output(false, PinDrive::open_drain);
    (void)delay_us(clock, 20);
    inject_stop();
    (void)delay_us(clock, 20);
    SclPin::function(PinDrive::open_drain);
    (void)delay_us(clock, 50);
    return SclPin::read() && SdaPin::read() && H::busy();
}

void tt_bounds() {
    if (!need_peer()) {
        return;
    }
    // ---- the free bus: what start() costs around the wait ----
    constexpr uint8_t tries = 8;
    uint32_t free_lo = 0xFFFFFFFFu;
    uint32_t free_hi = 0;
    host_ready();
    for (uint8_t k = 0; k < tries; ++k) {
        settle_ms(2);
        const uint32_t c = start_cycles(nobody_probe());
        free_lo = c < free_lo ? c : free_lo;
        free_hi = c > free_hi ? c : free_hi;
        settle_ms(2);
    }
    print(serial, "  free bus: start() ", free_lo, " to ", free_hi, " cycles, the ruler's two reads inside", crlf);
    // ---- bus_free_us, BUSY held by SCL low: the bound alone ----
    uint32_t held_lo = 0xFFFFFFFFu;
    uint32_t held_hi = 0;
    bool held_kept = true;
    for (uint8_t k = 0; k < tries; ++k) {
        host_ready();
        const uint16_t resets0 = Host::unwedges();
        SclPin::output(false, PinDrive::open_drain);
        (void)delay_us(clock, 20);
        const uint32_t c = start_cycles(nobody_probe());
        held_lo = c < held_lo ? c : held_lo;
        held_hi = c > held_hi ? c : held_hi;
        held_kept = held_kept && Host::unwedges() == resets0;
        SclPin::function(PinDrive::open_drain);
        (void)delay_us(clock, 20);
        (void)Host::recover();
        settle_ms(1);
    }
    print(serial, "  bus_free_us ", bus_free_named, " with SCL held low: start() ", held_lo, " to ", held_hi, " cycles, ",
          (held_hi - free_lo) / bound_per_us, " us at most over the free bus's", crlf);
    bench.verdict("bus_free_us means what it says: with SCL held low start() spends at least its 100 us (what it "
                  "spends over them printed), no reset taken",
                  held_lo >= bus_free_named * bound_per_us && held_kept);
    // ---- bus_free_us, BUSY standing over an idle wire: the bound and the reset ----
    uint32_t stand_lo = 0xFFFFFFFFu;
    uint32_t stand_hi = 0;
    bool stand_kept = true;
    for (uint8_t k = 0; k < tries; ++k) {
        const bool staged = stand_busy();
        const uint16_t resets0 = Host::unwedges();
        const uint32_t c = start_cycles(nobody_probe());
        stand_lo = c < stand_lo ? c : stand_lo;
        stand_hi = c > stand_hi ? c : stand_hi;
        stand_kept = stand_kept && staged && Host::unwedges() == resets0 + 1u;
        settle_ms(1);
    }
    print(serial, "  bus_free_us ", bus_free_named, " over an idle wire: start() ", stand_lo, " to ", stand_hi,
          " cycles, the reset inside", crlf);
    bench.verdict("over an idle wire the same 100 us at least, the reset's stores on top (printed), one reset "
                  "counted each time",
                  stand_lo >= bus_free_named * bound_per_us && stand_kept);
    // ---- and the request goes out behind that reset, at both speeds ----
    bool out_behind = true;
    for (const I2cSpeed speed : {link_speed, I2cSpeed::fast_400k}) {
        for (uint8_t k = 0; k < tries; ++k) {
            const bool staged = stand_busy();
            const uint16_t resets0 = Host::unwedges();
            const uint8_t st = host_tenure(twilink::command_addr, nullptr, 0, nullptr, 0, speed);
            const bool one_reset = Host::unwedges() == resets0 + 1u;
            settle_ms(2);
            out_behind = out_behind && staged && st == i2c_ok && one_reset && !H::busy();
        }
    }
    host_ready();
    bench.verdict("OVER A REAL BUSY the request goes out, at both speeds: one reset counted, the probe of the peer i2c_ok, BUSY "
                  "down behind it",
                  out_behind);
    // ---- stop_drain_us, run out by a client holding the clock ----
    for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
        uint32_t lo = 0xFFFFFFFFu;
        uint32_t hi = 0;
        bool answered = true;
        constexpr uint8_t stands = 3;
        for (uint8_t k = 0; k < stands; ++k) {
            answered = answered && stand_stop(speed);
            const uint32_t c = start_cycles(nobody_probe());
            lo = c < lo ? c : lo;
            hi = c > hi ? c : hi;
            const uint16_t c1 = H::regs().CTLR1;
            answered = answered && start_answered && Host::status() == i2c_timeout && (c1 & i2c_stop) != 0u &&
                       (c1 & i2c_start) == 0u && host_isr_entries == 0u;
            settle_ms(60);   // the hold over, the STOP out
            (void)Host::recover();
            settle_ms(200);  // the peer's deadline
        }
        print(serial, "  stop_drain_us ", stop_drain_named, ", a client holding the clock at ", i2c_speed_hz(speed) / 1000u,
              " kHz: start() ", lo, " to ", hi, " cycles, ", hi / bound_per_us, " us at most, answered ", answered ? "yes" : "NO", crlf);
        bench.verdict("stop_drain_us means what it says: a client holding the clock runs it out, never before its 5 ms "
                      "(what it spends over them printed), and start() answers: true, i2c_timeout, no START, no vector",
                      answered && lo >= stop_drain_named * bound_per_us);
    }
    // ---- the same through the arbiter: what a requester gets ----
    bool timed_sound = true;
    bool untimed_sound = true;
    for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
        timed_sound = run_out_row(speed, true) && timed_sound;
        untimed_sound = run_out_row(speed, false) && untimed_sound;
    }
    bench.verdict("A RUN-OUT WITH A PER-BUS TIMEOUT is answered i2c_timeout no earlier than 5 ms (the time printed), by "
                  "start(), under the hold: no reset, no recover(), and the next request is on the wire behind it",
                  timed_sound);
    bench.verdict("A RUN-OUT WITH NO PER-BUS TIMEOUT is answered the same, and the next request is on the wire behind it",
                  untimed_sound);
    bench.verdict("two requests waiting behind the hold are each answered i2c_timeout, one bound each",
                  run_out_queue());
    // ---- both with the STK stopped: the poll budget, on TIM3 at 1 us a count ----
    using UsTimer = Tim<3>;
    UsTimer::init();
    (void)UsTimer::configure({.prescaler = static_cast<uint16_t>(SysClock::timclk1_hz / 1'000'000u - 1u), .period = 0xFFFF});
    UsTimer::enable(true);
    const auto stopped_us = [] {
        console_drain();
        stk()->CTLR = stk()->CTLR & ~stk_ste;
        const uint16_t t0 = static_cast<uint16_t>(UsTimer::count());
        host_done = false;
        host_isr_entries = 0;
        (void)Host::start(nobody_probe());
        const uint16_t t1 = static_cast<uint16_t>(UsTimer::count());
        stk()->CTLR = stk()->CTLR | stk_ste;
        return static_cast<uint32_t>(static_cast<uint16_t>(t1 - t0));
    };
    host_ready();
    SclPin::output(false, PinDrive::open_drain);
    (void)delay_us(clock, 20);
    const uint32_t free_budget_us = stopped_us();
    SclPin::function(PinDrive::open_drain);
    (void)delay_us(clock, 20);
    (void)Host::recover();
    const bool wire_idle = stand_busy();
    const uint32_t watch_budget_us = stopped_us();
    settle_ms(1);
    (void)Host::recover();
    const bool stood = stand_stop(link_speed);
    const uint32_t drain_budget_us = stopped_us();
    settle_ms(60);
    (void)Host::recover();
    settle_ms(200);
    UsTimer::enable(false);
    const uint32_t free_polls = budget_of(bus_free_named);
    const uint32_t drain_polls = budget_of(stop_drain_named);
    print(serial, "  the STK stopped: bus_free_us ends after ", free_polls, " polls in ", free_budget_us, " us, ",
          free_budget_us * bound_per_us / free_polls, " cycles a poll with SCL low, ", watch_budget_us, " us and ",
          watch_budget_us * bound_per_us / free_polls, " over an idle wire (BUSY up ", wire_idle ? 1 : 0,
          ", the reset inside); stop_drain_us after ", drain_polls, " polls in ", drain_budget_us, " us, ",
          drain_budget_us * bound_per_us / drain_polls, " cycles a poll", crlf);
    bench.verdict("with the STK stopped each wait still ends, on its count of polls: never under the time named (the "
                  "cycles a poll printed)",
                  stood && wire_idle && free_budget_us >= bus_free_named && watch_budget_us >= bus_free_named &&
                      drain_budget_us >= stop_drain_named);
    host_ready();
    bench.verdict("and the command channel is back", command(Op::ping));
}

// ===========================================================================
// w - a request into a tenure another controller is clocking
// ===========================================================================
//
// start() waits bus_free_us for BUSY with both lines watched, and takes SWRST only
// when BUSY stood for all of it and no read found a line low (wait_bus_free()). One
// read could not tell: on a tenure another controller is clocking both lines read
// high in SCL's high phase on a 1, which the fraction below prints. The verdict is a
// count of zero, and what makes it mean something is that the bound ran out in every
// round, judged too; what a poll can miss is the page's arithmetic. The letter stages
// that two ways, this board's request a probe of nobody posted into a tenure of
// the peer's controller, the moment swept by 7 us behind the STOP that opens its
// START:
//  - AT 100 AND 400 kHz, 24 BYTES of 0x55. A tenure past nine clocks needs an
//    acknowledge and no third chip is on the wire, so this board's own client half
//    gives it from the event vector and takes every byte, the host's idle isr()
//    kept off its entries while the host has no request in hand (live_host, busy()) - that
//    isr() puts the enables down, and a client half silenced after its first entry
//    stretches SCL behind the next byte, a clock standing still that start()
//    rightly reads as held. start() answers the request from the wire, some 100 us
//    into the tenure, and writes neither CTLR1 nor CTLR2, so the client half goes
//    on; the letter keeps it up past that answer, to the last byte, and judges the
//    peer's tenure whole: the 24 bytes taken here, i2c_ok there. 7 is prime to the
//    10 us bit and lands on five phases of the 2.5 us one, 18 to 235 us behind, the
//    peer's START being on the wire by the first; the 225 bits are 2250 us and
//    562 us, so the bound ends inside them.
//  - AT 20 kHz, ITS PROBE OF NOBODY: nine clocks of 50 us, 450 us, this board not
//    addressed, its block a bystander as it would be beside a third chip, the moment
//    40 to 257 us behind. What the peer's tenure ends with is then the reset's doing.
// Each kind twice: this board's request at 100 kHz in 64 rounds behind the hand-made
// window, then at 400 kHz in 32 behind a window that is a completed 400 kHz probe,
// so that the block holds the fast timing when the request is posted - the client
// half re-armed behind the probe, whose start() dropped its ACK, and the moment
// counted from the peer's START seen on BUSY.
// Counted: the resets taken, what the peer's tenure ended with and what this request
// was answered, the tables apart by whether the round took a reset. Beside it, the
// fraction of a tenure both lines stand high: the thread reading both lines through
// one whole tenure of the same bits, no request posted.

struct LiveTally {
    uint8_t rounds = 0;
    uint8_t ran_out = 0;
    uint8_t resets = 0;
    uint8_t stalls = 0;
    uint8_t stall_standing = 0;
    uint16_t taken = 0;
    uint8_t peer_reports = 0;   ///< rounds whose far end answered the report query
    uint8_t busy = 0;           ///< rounds this request was answered i2c_bus_busy by start()
    uint8_t fast_held = 0;      ///< fast rounds whose window left the block at 400 kHz (F/S in CKCFGR)
    uint8_t peer_seen = 0;      ///< fast rounds whose peer START this block's BUSY showed
    uint16_t lat_min = 0xFFFF;  ///< the peer's START after the window's end, us, least
    uint16_t lat_max = 0;       ///< and most
    char where[33] = {};        ///< per fast round: i the request inside the tenure, o not, ? no START seen
    char answer[33] = {};       ///< per fast round: b i2c_bus_busy, h i2c_line_held, t i2c_timeout, x else
    char lines[33] = {};        ///< per fast round: s SCL low and both lines as they were across start(), m moved
    uint8_t held_still = 0;     ///< fast rounds answered i2c_line_held over a clock low and still across start()
    uint8_t status[2][9] = {};  ///< this request's, by round without and with a reset
    uint8_t peer[2][9] = {};    ///< the peer's tenure's, the same
};

/// A status as a row of the tables above: i2c_ok, nack_addr, nack_data, arb_lost,
/// bus_error, bus_busy, line_held, timeout, anything else.
uint8_t status_row(uint8_t st) {
    return st == i2c_ok          ? 0u
           : st == i2c_nack_addr ? 1u
           : st == i2c_nack_data ? 2u
           : st == i2c_arb_lost  ? 3u
           : st == i2c_bus_error ? 4u
           : st == i2c_bus_busy  ? 5u
           : st == i2c_line_held ? 6u
           : st == i2c_timeout   ? 7u
                                 : 8u;
}

void print_row(const char* name, const uint8_t (&row)[9]) {
    print(serial, name, ": ok ", row[0], ", nack_addr ", row[1], ", nack_data ", row[2], ", arb_lost ", row[3], ", bus_error ", row[4],
          ", bus_busy ", row[5], ", line_held ", row[6], ", timeout ", row[7], ", other ", row[8]);
}

/// The foreign tenures: `arb`'s aux8 at the peer (its header): 0, 1 and 2 as the
/// names say, 3 a probe at 50 kHz, and 100 kHz under any other value.
enum class Foreign : uint8_t { bytes_100k = 0, bytes_400k = 1, probe_20k = 2, probe_50k = 3, probe_100k = 4 };
constexpr uint8_t foreign_bytes = 24;   ///< what it writes at 100 and 400 kHz
constexpr bool writes_bytes(Foreign kind) { return kind == Foreign::bytes_100k || kind == Foreign::bytes_400k; }

/// The peer's tenure armed, and for its bytes the client half up; its START follows
/// the STOP of the window made here.
bool live_arm(Foreign kind) {
    twilink::Params a{};
    a.ms = 200;
    a.addr = twilink::dut_addr;
    a.aux16 = 120;
    a.aux8 = static_cast<uint8_t>(kind);
    a.pattern = twilink::pattern_fixed;
    if (kind != Foreign::bytes_100k && kind != Foreign::bytes_400k) {
        a.target = nobody_addr;
    } else {
        a.target = twilink::dut_addr;
        a.count = foreign_bytes;
        a.seed = 0x55;
    }
    if (!peer_act(Op::arb, a)) {
        return false;
    }
    host_ready();
    live_count = 0;
    live_sum = 0;
    error_isr_entries = 0;
    if (kind == Foreign::bytes_100k || kind == Foreign::bytes_400k) {
        H::regs().OADDR1 = static_cast<uint16_t>(twilink::dut_addr << 1);
        H::ack(true);
        live_client = true;
        H::event_interrupt(true);
        H::buffer_interrupt(true);
    }
    host_done = false;
    host_isr_entries = 0;
    host_stormed = false;
    return true;
}

void live_round(LiveTally& t, Foreign kind, uint32_t delay, I2cSpeed speed = link_speed) {
    if (!live_arm(kind)) {
        return;
    }
    const uint16_t resets0 = Host::unwedges();
    Host::Request q = nobody_probe();
    q.speed = speed;
    bool fast_inside = false;
    if (speed == I2cSpeed::fast_400k) {
        // THE WINDOW IS A COMPLETED 400 kHz TENURE of this host - a probe of
        // nobody, its address NACKed - so the block holds the fast timing when
        // the request below is posted: start() applies a request's speed only
        // after its watch of the wire, so a request refused on the wire never
        // would.
        host_done = false;
        live_host = true;
        const bool w_sync = Host::start(q);
        const bool w_done =
            w_sync || brio::wait_until<Ruler>([] { return host_done; }, 2'000u);   // 25 us of wire
        live_host = false;
        const bool fast = w_done && Host::status() == i2c_nack_addr && (H::regs().CKCFGR & i2c_fs) != 0u;
        t.fast_held = static_cast<uint8_t>(t.fast_held + (fast ? 1u : 0u));
        host_done = false;
        // THE CLIENT HALF BACK: start()'s store of CTLR1 dropped ACK and the
        // completion put the event and buffer lines down, so without this the
        // peer's address is NACKed and its 24 bytes end in some 25 us - long
        // before the request.
        if (kind == Foreign::bytes_100k || kind == Foreign::bytes_400k) {
            H::ack(true);
            H::event_interrupt(true);
            H::buffer_interrupt(true);
        }
        // THE SWEEP COUNTED FROM THE PEER'S START, seen on this block's BUSY: the
        // probe's own STOP left first (BUSY down, a 400 kHz STOP within 100 us),
        // then BUSY up at the peer's START, which opens some 120 us after the
        // probe's (its aux16 hold, both lines high) - 1 ms bounds it. The delay is
        // then the same 18 to 235 us behind the foreign START as the hand-made
        // window's rounds put it, whatever the window's own length and the
        // peer's turn added.
        (void)brio::wait_until<Ruler>([] { return !H::busy(); }, 100u);   // the next wait says whether the START came
        const uint32_t p0 = Ticker::cycles();
        const bool seen = brio::wait_until<Ruler>([] { return H::busy(); }, 1'000u);
        const uint16_t lat = static_cast<uint16_t>((Ticker::cycles() - p0) / bound_per_us);
        if (seen) {
            t.peer_seen = static_cast<uint8_t>(t.peer_seen + 1u);
            t.lat_min = lat < t.lat_min ? lat : t.lat_min;
            t.lat_max = lat > t.lat_max ? lat : t.lat_max;
        }
        fast_inside = seen;   // refined at the request below
    } else {
        inject_start();
        brio::spin_us<Ruler>(350);
        inject_stop();
    }
    // One wait of the sum, the delay swept: delay_us() to the cycle, not a
    // loop of short waits whose turns would each add their own overhead.
    (void)delay_us(clock, delay);
    if (speed == I2cSpeed::fast_400k && t.rounds < 32u) {
        // Where the request fell: the foreign tenure still on the wire (BUSY up)
        // the instant before start(), or not; '?' when its START was never seen.
        t.where[t.rounds] = !fast_inside ? '?' : (H::busy() ? 'i' : 'o');
    }
    // The two lines in the instants around start(): SCL and SDA as bits, read just
    // before the call and as it returns - what the watch had in front of it.
    const uint8_t entry_lines = static_cast<uint8_t>((SclPin::read() ? 2u : 0u) | (SdaPin::read() ? 1u : 0u));
    live_host = true;
    const uint32_t c0 = Ticker::cycles();
    const bool sync = Host::start(q);
    const uint32_t c1 = Ticker::cycles();
    const uint8_t exit_lines = static_cast<uint8_t>((SclPin::read() ? 2u : 0u) | (SdaPin::read() ? 1u : 0u));
    if (sync) {
        live_host = false;   // answered in start(): the client half's again
    }
    while (!sync && !host_done && Ticker::cycles() - c1 < 10'000u * bound_per_us) {
    }
    const uint8_t st = sync || host_done ? Host::status() : no_answer;
    live_host = false;
    if (writes_bytes(kind)) {
        // 5 ms: twice the tenure's 2.25 ms at 100 kHz.
        (void)brio::wait_until<Ruler>([] { return live_count >= foreign_bytes; }, 5'000u);
    }
    live_client = false;
    if (!sync && !host_done) {
        // Unanswered in 10 ms, over 20 tenures of the peer's. What stands then is
        // the state a per-bus timeout would answer: START in CTLR1, BUSY over both
        // lines high.
        t.stall_standing = static_cast<uint8_t>(t.stall_standing + ((H::regs().CTLR1 & i2c_start) != 0u && H::busy() && SclPin::read() && SdaPin::read() ? 1u : 0u));
        ++t.stalls;
        (void)Host::recover();
    }
    const uint8_t reset = Host::unwedges() != resets0 ? 1u : 0u;
    t.resets = static_cast<uint8_t>(t.resets + reset);
    t.ran_out = static_cast<uint8_t>(t.ran_out + (c1 - c0 >= bus_free_named * bound_per_us ? 1u : 0u));
    t.taken = static_cast<uint16_t>(t.taken + live_count);
    ++t.rounds;
    const uint8_t row = status_row(st);
    t.status[reset][row] = static_cast<uint8_t>(t.status[reset][row] + 1u);
    if (st == i2c_bus_busy) {
        t.busy = static_cast<uint8_t>(t.busy + 1u);
    }
    if (speed == I2cSpeed::fast_400k && t.rounds <= 32u && t.rounds != 0u) {
        const uint8_t k = static_cast<uint8_t>(t.rounds - 1u);   // ++t.rounds came above
        const bool still = (entry_lines & 2u) == 0u && entry_lines == exit_lines;
        t.answer[k] = st == i2c_bus_busy ? 'b' : st == i2c_line_held ? 'h' : st == i2c_timeout ? 't' : 'x';
        t.lines[k] = still ? 's' : 'm';
        if (st == i2c_line_held && still && (c1 - c0) >= bus_free_named * bound_per_us) {
            t.held_still = static_cast<uint8_t>(t.held_still + 1u);
        }
    }
    H::regs().OADDR1 = 0;
    settle_ms(3);
    host_ready();
    twilink::Report r{};
    const bool reported = peer_report(r);
    t.peer_reports = static_cast<uint8_t>(t.peer_reports + (reported ? 1u : 0u));
    // A tenure the peer gave up on leaves mstatus at zero, i2c_ok's value: an ok is
    // one only with the report's own flag beside it. Row 8 is "other".
    const bool ended = reported && (r.mstatus != i2c_ok || (r.flags & twilink::report_host_ok) != 0u);
    const uint8_t peer_row = ended ? status_row(r.mstatus) : uint8_t{8};
    t.peer[reset][peer_row] = static_cast<uint8_t>(t.peer[reset][peer_row] + 1u);
}

/// Every tenure of bytes whole: its 24 taken here, row 0 (i2c_ok) there.
bool tenures_whole(const LiveTally& t, uint8_t rounds) {
    return t.peer[0][0] == rounds && t.taken == uint16_t{rounds} * foreign_bytes;
}

/// One whole tenure read by the thread, no request posted: how many reads found
/// both lines high.
void live_fraction(Foreign kind, uint32_t& reads, uint32_t& both) {
    reads = 0;
    both = 0;
    if (!live_arm(kind)) {
        return;
    }
    inject_start();
    brio::spin_us<Ruler>(350);
    inject_stop();
    brio::spin_us<Ruler>(4);
    // The tenure alone: from the first low SCL to 200 us of both lines high, which
    // no tenure here shows (a clock's high phase is at most 25 us), those reads off.
    const uint32_t c0 = Ticker::cycles();
    while (SclPin::read() && Ticker::cycles() - c0 < 100u * bound_per_us) {
    }
    uint32_t c_low = Ticker::cycles();
    uint32_t run = 0;
    while (Ticker::cycles() - c_low < 200u * bound_per_us && Ticker::cycles() - c0 < 5'000u * bound_per_us) {
        const bool scl = SclPin::read();
        const bool sda = SdaPin::read();
        ++reads;
        if (scl && sda) {
            ++both;
            ++run;
        } else {
            c_low = Ticker::cycles();
            run = 0;
        }
    }
    reads -= run;
    both -= run;
    live_client = false;
    H::regs().OADDR1 = 0;
    settle_ms(3);
    host_ready();
}

/// THE RAW QUESTION UNDER A STALL: START stored by hand, the vectors dark, into the
/// peer's probe of nobody, this block a bystander: the lines read just before the
/// store, then what becomes of it inside 3 ms, over a whole tenure: SB, or nothing
/// with BUSY standing over both lines high. The moment swept inside the tenure.
void live_raw_row(Foreign kind, uint32_t base, uint32_t step) {
    uint8_t sb[4] = {};
    uint8_t stuck[4] = {};
    uint8_t other[4] = {};
    for (uint8_t k = 0; k < 64u; ++k) {
        if (!live_arm(kind)) {
            continue;
        }
        Pfic::disable(H::event_irq());
        Pfic::disable(H::error_irq());
        inject_start();
        brio::spin_us<Ruler>(350);
        inject_stop();
        (void)delay_us(clock, base + step * (k % 32u));
        const uint8_t where = static_cast<uint8_t>((SclPin::read() ? 2u : 0u) + (SdaPin::read() ? 1u : 0u));
        H::start();
        const uint32_t c0 = Ticker::cycles();
        bool got = false;
        while (!got && Ticker::cycles() - c0 < 3000u * bound_per_us) {
            got = (H::status1() & i2c_sb) != 0u;
        }
        if (got) {
            ++sb[where];
        } else if (H::busy() && SclPin::read() && SdaPin::read()) {
            ++stuck[where];
        } else {
            ++other[where];
        }
        (void)Host::recover();
        settle_ms(3);
        host_ready();
    }
    for (uint8_t w = 0; w < 4u; ++w) {
        print(serial, "    raw START stored at SCL ", w >> 1, " SDA ", w & 1u, ": SB ", sb[w], ", BUSY standing over both high ", stuck[w], ", else ", other[w], crlf);
    }
}

void tw_live_tenure() {
    if (!need_peer()) {
        return;
    }
    print(serial, "  a raw START into the peer's probe of nobody at 100 kHz, 20 to 51 us behind its START", crlf);
    live_raw_row(Foreign::probe_100k, 20, 1);
    print(serial, "  at 50 kHz, 30 to 123 us behind", crlf);
    live_raw_row(Foreign::probe_50k, 30, 3);
    print(serial, "  at 20 kHz, 30 to 247 us behind", crlf);
    live_raw_row(Foreign::probe_20k, 30, 7);
    bool answered = true;
    bool ran_out = true;
    bool no_reset = true;
    bool all_busy = true;
    bool bystander_clean = true;
    bool whole = true;
    bool fast_windows = true;
    bool fast_refused = true;
    for (const Foreign kind : {Foreign::bytes_100k, Foreign::bytes_400k, Foreign::probe_20k}) {
        LiveTally t;
        constexpr uint8_t rounds = 64;
        for (uint8_t k = 0; k < rounds; ++k) {
            live_round(t, kind, (kind == Foreign::probe_20k ? 40u : 18u) + 7u * (k % 32u));
        }
        uint32_t reads = 0;
        uint32_t both = 0;
        live_fraction(kind, reads, both);
        print(serial, "  into the peer's ", kind == Foreign::probe_20k ? "probe of nobody at 20" : kind == Foreign::bytes_400k ? "24 bytes at 400" : "24 bytes at 100",
              " kHz: ", t.rounds, " posted, the bound ran out in ",
              t.ran_out, ", RESETS TAKEN ", t.resets, ", unanswered in 10 ms ", t.stalls, " (START and BUSY standing over both lines high in ",
              t.stall_standing, "), bytes taken ", t.taken, ", the peer reporting in ",
              t.peer_reports, crlf);
        print(serial, "    both lines high in ", both, " of ", reads, " reads through one tenure", crlf);
        print_row("    this request, no reset", t.status[0]);
        print(serial, crlf);
        print_row("    this request, a reset", t.status[1]);
        print(serial, crlf);
        print_row("    the peer's tenure, no reset", t.peer[0]);
        print(serial, crlf);
        print_row("    the peer's tenure, a reset", t.peer[1]);
        print(serial, crlf);
        answered = answered && t.rounds == rounds && t.peer_reports == rounds;
        ran_out = ran_out && t.ran_out == t.rounds;
        no_reset = no_reset && t.resets == 0u;
        all_busy = all_busy && t.busy == t.rounds;
        if (kind == Foreign::probe_20k) {
            bystander_clean = t.peer[0][4] == 0u && t.peer[1][4] == 0u;
        } else {
            whole = whole && tenures_whole(t, rounds);
        }
    }
    // THIS PERIPHERAL AT 400 kHz: the round's window a completed 400 kHz probe of
    // nobody (live_round()), so the block holds CCR 40 with F/S when the same
    // request, asked at fast mode, is posted into the peer's 24 bytes at both
    // rates and its probe at 20 kHz, the moment swept once over the same 32
    // phases, counted from the peer's START as this block's BUSY shows it. The
    // watch is the same 100 us against a half bit of 1.25, 5 or 25 us, so the same
    // verdicts hold, counted into the same four flags; every window is judged to
    // have left the block at fast mode with the peer's START seen behind it, and
    // where each request fell against the foreign tenure is printed per round.
    for (const Foreign kind : {Foreign::bytes_400k, Foreign::bytes_100k, Foreign::probe_20k}) {
        LiveTally t;
        constexpr uint8_t rounds = 32;
        for (uint8_t k = 0; k < rounds; ++k) {
            live_round(t, kind, (kind == Foreign::probe_20k ? 40u : 18u) + 7u * k, I2cSpeed::fast_400k);
        }
        print(serial, "  THIS REQUEST AT 400 kHz, the block at 400 kHz from its window, into the peer's ",
              kind == Foreign::probe_20k ? "probe of nobody at 20" : kind == Foreign::bytes_400k ? "24 bytes at 400" : "24 bytes at 100",
              " kHz: ", t.rounds, " posted, the bound ran out in ", t.ran_out, ", RESETS TAKEN ", t.resets,
              ", unanswered in 10 ms ", t.stalls, ", i2c_bus_busy ", t.busy, ", bytes taken ", t.taken, ", the peer reporting in ", t.peer_reports, crlf);
        print_row("    the peer's tenure, no reset", t.peer[0]);
        print(serial, crlf);
        print(serial, "    the peer's START ", t.lat_min, " to ", t.lat_max, " us after the window, seen in ", t.peer_seen,
              " of ", t.rounds, "; per round, the request (18 + 7k us behind it, 40 + 7k at 20 kHz) inside the tenure (i) or not (o): ",
              static_cast<const char*>(t.where), crlf);
        print_row("    this request", t.status[0]);
        print(serial, crlf, "    per round, the answer (b bus_busy, h line_held, t timeout, x else): ",
              static_cast<const char*>(t.answer), crlf, "    and the lines across start() (s SCL low and both as they were, m moved): ",
              static_cast<const char*>(t.lines), "; line_held over a still low clock in ", t.held_still, crlf);
        answered = answered && t.rounds == rounds && t.peer_reports == rounds;
        ran_out = ran_out && t.ran_out == t.rounds;
        no_reset = no_reset && t.resets == 0u;
        // THE CONTRACT (docs/design/i2c-bus.md, "A wire that is not free"): a foreign
        // tenure whose clock moves within the watch is i2c_bus_busy; i2c_line_held is
        // the answer only for a clock standing still past the watch. The foreign tenure
        // here is clocked by the peer and acknowledged by this board's client half,
        // which serves every byte from the event vector (live_host keeps the host's
        // idle isr() off it), so no clock stands still and every round is busy. A 'h'
        // over an 's' below would be a stalled tenure - the staging's to explain -
        // and a 'h' over an 'm' start() reading a moving clock as held.
        fast_refused = fast_refused && t.busy == t.rounds;
        fast_windows = fast_windows && t.fast_held == t.rounds && t.peer_seen == t.rounds;
        if (kind == Foreign::probe_20k) {
            bystander_clean = bystander_clean && t.peer[0][4] == 0u && t.peer[1][4] == 0u;
        } else {
            whole = whole && tenures_whole(t, rounds);
        }
    }
    host_ready();
    bench.verdict("the 400 kHz rounds ran at 400 kHz: every window a probe answered i2c_nack_addr that left F/S "
                  "set in CKCFGR, the block's fast timing in force under the request, and the peer's START seen "
                  "behind it",
                  fast_windows);
    bench.verdict("every round accounted for: answered (start()'s i2c_bus_busy among the other codes, nothing on "
                  "the wire) or unanswered, recover() freeing the block, the peer reporting",
                  answered);
    bench.verdict("the request ran its whole bound into the tenure, in every round of the three kinds, asked at 100 "
                  "and at 400 kHz",
                  ran_out);
    bench.verdict("INTO A LIVE TENURE NO RESET IS TAKEN: the watch found a line low, in every round of the three kinds, "
                  "asked at 100 and at 400 kHz",
                  no_reset);
    // THE ANSWER (util/i2c_bus.hpp): BUSY standing through bus_free_us with the
    // clock moving - a half bit is 1.25 us at 400 kHz, 5 at 100 and 25 at 20,
    // against 100 us - is another controller's tenure, answered i2c_bus_busy by
    // start() with no START set, in every round.
    bench.verdict("AND start() ANSWERS EVERY REQUEST INTO A LIVE TENURE i2c_bus_busy, no START set, in every round "
                  "of the three kinds at 100 kHz",
                  all_busy);
    bench.verdict("... and at 400 kHz, into a tenure whose every byte this board's client half takes, i2c_bus_busy "
                  "in every round, no START set (the answer and the lines across start() printed per round)",
                  fast_refused);
    bench.verdict("and at 20 kHz, this block a bystander, the other controller's tenure is not ended in i2c_bus_error",
                  bystander_clean);
    bench.verdict("and at 100 and 400 kHz its tenure is whole: the 24 bytes of every round taken here, i2c_ok there",
                  whole);
    bench.verdict("and the command channel is back", command(Op::ping));
}

// ===========================================================================
// v - the remedies under a held clock: unstick() and release()
// ===========================================================================
//
// letter t's staging (stand_stop()): a write of two the peer's target holds,
// its reply taken, and behind it the target still holding SCL low for 45 ms with
// this host's STOP standing in CTLR1. Into that hold, two calls whose documented
// answer to a held clock no other letter stages:
//  - unstick() (util/i2c_bus.hpp): it reads SCL low after its half bit and answers
//    i2c_unstick_clock_held, pulsing nothing - judged by the call's time, its one
//    half bit and no whole one, TIM4's count of SCL edges printed beside it - and
//    gives the pads back; the hold over, the STOP still standing goes out and the
//    wire is free.
//  - release(): it waits stop_drain_us for that STOP, the bound runs out under the
//    hold, and it disables the block anyway. Judged: the call took the bound, no
//    less and at most 20 us more - a poll turn of the STK wait (under a
//    microsecond at 96 MHz), a tick entry landing past the bound (about one), the
//    rest of release() (two PFIC stores, the disable, the gate, two pad writes:
//    under a microsecond) and the ruler's two reads, under 10 us in all, doubled;
//    SCL still low at its return, the hold measured rather than assumed; PE clear
//    when the gate is opened again to look; and the STOP NEVER GOES OUT - the
//    thread reads both lines from the return to 1 ms of both high, and counts SDA
//    rising while SCL stays high, zero, because the pads it gave back let SDA rise
//    under the held clock. Then the peer's serve runs out its 200 ms deadline, and
//    the host initialized again reaches the command channel.

/// The lines after a call, read by the thread: the STOP conditions seen (SDA
/// rising while SCL is high in both reads) and whether both lines stood high
/// for 1 ms before 60 ms ran out - 45 ms of hold less what the call took.
struct HeldWatch {
    uint16_t stops = 0;
    bool freed = false;
};

HeldWatch watch_hold_end() {
    HeldWatch w{};
    bool scl0 = SclPin::read();
    bool sda0 = SdaPin::read();
    const uint32_t c0 = Ticker::cycles();
    uint32_t c_high = c0;
    bool high = false;
    while (Ticker::cycles() - c0 < 60'000u * bound_per_us) {
        const bool scl = SclPin::read();
        const bool sda = SdaPin::read();
        if (scl0 && scl && !sda0 && sda) {
            ++w.stops;
        }
        const uint32_t now = Ticker::cycles();
        if (scl && sda) {
            if (!high) {
                high = true;
                c_high = now;
            } else if (now - c_high >= 1'000u * bound_per_us) {
                w.freed = true;
                break;
            }
        } else {
            high = false;
        }
        scl0 = scl;
        sda0 = sda;
    }
    return w;
}

void tv_held_remedies() {
    if (!need_peer()) {
        return;
    }
    // ---- unstick() into the hold ----
    const bool staged_u = stand_stop(link_speed);
    const bool armed = edges_arm();
    Meter::set_count(0);
    console_drain();
    const uint32_t cu0 = Ticker::cycles();
    const uint8_t u = Host::unstick();
    const uint32_t u_us = (Ticker::cycles() - cu0) / bound_per_us;
    const uint32_t u_edges = Meter::count();
    meter_off();
    const bool u_scl_low = !SclPin::read();
    settle_ms(47);
    const bool u_freed = !H::stopping() && !H::busy() && SclPin::read() && SdaPin::read();
    print(serial, "  unstick() into the 45 ms hold: answered ", u, " (i2c_unstick_clock_held = ", i2c_unstick_clock_held,
          ") in ", u_us, " us, ", u_edges, " SCL rising edges on the pad, SCL ", u_scl_low ? "still low" : "HIGH",
          " at its return; the hold over, the standing STOP ", u_freed ? "out and the wire free" : "NOT OUT", crlf);
    bench.verdict("the staging: the peer's target holds SCL behind a write of two, this host's STOP standing", staged_u);
    // THE TIME IS THE MEASURE (the edge count cannot move under a held clock): the
    // call is its one half bit, 5 us by delay_us(), judged first (one call of the same
    // wait, no time spent), plus its pad and PFIC stores, a read and the ruler's
    // two reads - under a microsecond at 96 MHz - and at most one
    // tick entry, about one more: under 8 us. One pulse would add a whole bit, 10 us,
    // so 12 us tells "read the clock and stopped" from "pulsed".
    bench.verdict("unstick() under a held clock answers i2c_unstick_clock_held after its one half bit, pulsing "
                  "nothing: 5 to 12 us in the call (the letter's arithmetic), SCL still held at its return",
                  armed && u == i2c_unstick_clock_held && u_us >= 5u && u_us <= 12u && u_scl_low);
    bench.verdict("and with the pads given back the STOP still standing goes out at the hold's end: STOP and BUSY "
                  "down, both lines high",
                  u_freed);
    host_ready();
    settle_ms(220);   // past the serve's 200 ms deadline: the peer is back

    // ---- release() into the hold ----
    const bool staged_r = stand_stop(link_speed);
    console_drain();
    const uint32_t cr0 = Ticker::cycles();
    Host::release();
    const uint32_t r_us = (Ticker::cycles() - cr0) / bound_per_us;
    const bool r_scl_low = !SclPin::read();
    const HeldWatch w = watch_hold_end();
    H::bus_clock(true);
    const uint16_t c1 = H::regs().CTLR1;
    H::bus_clock(false);
    print(serial, "  release() into the hold: returned in ", r_us, " us (stop_drain_us ", stop_drain_named, "), SCL ",
          r_scl_low ? "still low" : "HIGH", " at its return, CTLR1 ", hex(c1), " after; STOP conditions on the wire ",
          w.stops, ", both lines high after the hold ", w.freed ? "yes" : "NO", crlf);
    bench.verdict("the staging again: the target holds SCL with the STOP standing", staged_r);
    bench.verdict("release() waits stop_drain_us for the STOP and no longer: the bound, at most 20 us more (the "
                  "letter's arithmetic), SCL still held at its return",
                  r_us >= stop_drain_named && r_us <= stop_drain_named + 20u && r_scl_low);
    bench.verdict("THE BLOCK DISABLED ANYWAY, AND THAT STOP NEVER GOES OUT: PE clear, no STOP condition on the wire "
                  "while the hold ends, both lines high after it",
                  (c1 & i2c_pe) == 0u && w.stops == 0u && w.freed);
    settle_ms(220);   // the peer's serve, never STOPped, runs out its deadline
    host_ready();
    bench.verdict("and the host initialized again reaches the command channel", command(Op::ping));
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

/// The completion to the arbiter that owns the host (letter t has two).
[[gnu::always_inline]] inline void post_done() {
    if constexpr (brio::selection_carries(brio::test_letters, 't')) {
        if (bus_ao_untimed) {
            brio::post<kl::I2cArbUntimed>(brio::TransferDone{Host::status()});
            return;
        }
    }
    brio::post<kl::I2cArb>(brio::TransferDone{Host::status()});
}

BRIO_CH32_VECTOR(i2c1_ev_handler) {
    if (live_client) {
        // Letter w's client half, for the peer's long tenure: ADDR cleared, a byte
        // taken. The host's own body runs behind it: only its SB is for it.
        const uint16_t s1 = H::status1();
        if ((s1 & i2c_addr) != 0u) {
            (void)H::status2();
        }
        if ((s1 & i2c_rxne) != 0u) {
            const uint8_t v = H::data();
            live_count = live_count + 1u;
            live_sum = live_sum + v;
        }
        if (!live_host || !Host::busy()) {
            // The foreign tenure's STOP, the client half's flag: its sequence (STAR1
            // read above, then a CTLR1 write), or the level re-enters for ever.
            if ((s1 & i2c_stopf) != 0u) {
                H::clear_stopf();
            }
            return;
        }
    }
    host_isr_entries = host_isr_entries + 1u;
    if (host_isr_entries > host_isr_budget) {
        host_stormed = true;
        storms = storms + 1u;
        storm_s1 = H::status1();
        storm_s2 = H::status2();
        H::event_interrupt(false);
        H::buffer_interrupt(false);
        return;
    }
    if (client_live) {
        return;   // the client half is POLLED here: its enables are down
    }
    if (dma_host_live) {
        if (DmaHost::isr()) {
            host_done = true;
        }
        return;
    }
    // One body for the arbiter's tenures and the letters' own.
    if (Host::isr()) {
        if (bus_ao_live) {
            post_done();
        } else {
            host_done = true;
        }
    }
}

BRIO_CH32_VECTOR(i2c1_er_handler) {
    error_isr_entries = error_isr_entries + 1u;
    if (client_live) {
        return;
    }
    if (dma_host_live) {
        if (DmaHost::error_isr()) {
            host_done = true;
        }
        return;
    }
    // One body for the arbiter's tenures and the letters' own.
    if (Host::error_isr()) {
        if (bus_ao_live) {
            post_done();
        } else {
            host_done = true;
        }
    }
}


BRIO_CH32_VECTOR(dma1_channel6_handler) {
    ch6_entries = ch6_entries + 1u;
    if (dma_host_live && DmaHost::dma_isr()) {
        host_done = true;
    }
}
BRIO_CH32_VECTOR(dma1_channel7_handler) {
    ch7_entries = ch7_entries + 1u;
    if (dma_host_live && DmaHost::dma_isr()) {
        host_done = true;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    if constexpr (brio::test_letters_carry_any("bcdefghiklnopyqstvw1")) {
        bench.peer_proof(link_peer, peer_wire);
    }

    bench.letter('a', "the block: the reset values, the three timing registers, the enable "
                      "protection, the wire's rise time and SCL measured on its own pad",
                 ta_block);
    bench.second_letter('b', "the host with no answer, and the STUCK BUS with unstick()'s clocks "
                      "counted",
                 tb_no_answer);
    bench.second_letter('c', "THE PEER: the twi_link command channel, ident, ten round trips",
                 tc_peer_link);
    bench.second_letter('d', "the tenure shapes against the peer, the four receive procedures, the "
                      "reserved addresses refused",
                 td_shapes);
    bench.second_letter('e', "the vocabulary on the wire, and commanded stretching priced",
                 te_vocabulary);
    bench.second_letter('f', "the two speeds and both duty shapes against a second chip, each "
                      "timed on the wire",
                 tf_speeds);
    bench.second_letter('g', "THE DMA ENGINES on channels 6 and 7 against the peer", tg_dma);
    bench.second_letter('h', "THE KERNEL: I2cBus over I2cHost, the rejection, the votes, a held "
                      "clock answered by the per-bus timeout",
                 th_kernel);
    bench.second_letter('i', "ARBITRATION both ways, and THIS BOARD AS THE CLIENT of the peer's "
                      "controller",
                 ti_arbitration);
    bench.letter('j', "the flags, both vectors, the client's addresses and the PE cycle",
                 tj_flags);
    bench.second_letter('k', "a ten-second stress at fast mode with the counters at both ends",
                 tk_stress);
    bench.second_letter('l', "THIS BOARD'S TARGET under the peer's controller: the second address, a "
                      "general call refused at the far host, and the target as a TRANSMITTER",
                 tl_target);
    bench.second_letter('n', "a far target stuck mid-byte by a host taken off the bus, and unstick()'s "
                      "clocks counted",
                 tn_unstick);
    bench.second_letter('o', "THE REFUSED LAST BYTE from the peer's target, the core at 96, 48 and 8 MHz",
                 to_refusal);
    bench.second_letter('p', "COMMIT(): the host carried by a clock round, 96 to 48 to 8 MHz and back, no init() "
                             "between", tp_commit);
    bench.second_letter('m', "THIS BOARD'S TARGET ACROSS A CLOCK ROUND: re-timed at 8 MHz, ACK as the program set "
                             "it, an unread event left standing, the far side's judgement",
                        tm_target_round);
    bench.second_letter('1', "FLUSH() KEEPS THE ACK THE PROGRAM SET: ACK lowered in a read, the flush at its NACK, "
                             "the next address refused; raised again, answered", t1_ack_kept);
    bench.second_letter('y', "THE ENGINES' CHANNELS STARVED: a memory copy above them, the entries counted", ty_starved);
    bench.second_letter('q', "a channel that does not serve: a DMA write unanswered, a "
                      "DMA read with the event vector quiet",
                 tq_dead_channel);
    bench.second_letter('s', "the same owner over the request its release left standing: I2C1's DMA read "
                      "abandoned, the host released and initialized again",
                 ts_same_owner);
    bench.second_letter('t', "THE TWO BOUNDS OF start() against their names, and with the STK stopped", tt_bounds);
    bench.second_letter('w', "A REQUEST INTO A TENURE ANOTHER CONTROLLER IS CLOCKING: the resets taken, what each side saw",
                 tw_live_tenure);
    bench.second_letter('v', "THE REMEDIES UNDER A HELD CLOCK: unstick() and release() into the target's 45 ms hold",
                 tv_held_remedies);
    bench.letter('u', "THE BUS ERROR staged on this board's SDA pad: the status, the controller, the next "
                      "tenure, both hosts", tu_bus_error);
    bench.letter('r', "THE LATE REPEATED START against the peer: the START after BTF by hand, "
                      "the target's tally printed and nothing judged",
                 tr_late_start, false);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL96" : "FAILED",
              " tick=", tick_ok ? "STK" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        print(serial, "  stack: ", brio::stack_untouched(), " B never touched", crlf);
        bench.prompt();
    }
}

namespace {
void restore_suite_rate() {
    (void)brio::wait_ticks<P>([] { return Serial::tx_idle(); }, 200u);   // a stuck console shows as lost lines
    (void)SysClock::init();
    Serial::commit(SysClock::hz);
    brio::Ticker::commit(SysClock::hz);
}
}  // namespace
