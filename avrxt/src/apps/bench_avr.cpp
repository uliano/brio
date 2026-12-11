// bench_avr - the benchmark skeleton on the AVR DA/DB/EA (docs/design/
// benchmark.md, util/bench.hpp): letters that print NUMBERS, one
// `bench` line per operation and size, in the grammar every family
// prints. NOT A TEST: a letter's one verdict is "ran", except letter r,
// whose verdicts judge the ruler every other line is read with, and
// letters e and i, whose one verdict judges the engine each times.
//
// NOTHING TO WIRE BUT LETTER I's BUS: one open-drain node with 1.5k
// pull-ups to +5 V joining PA2 to PC2 (SDA) and PA3 to PC3 (SCL) - the
// dual loop of test_avr_twi, VDDIO2 powered at VDD for PORTC. The console is USART2 on its ALT1 pins PF4 (TX) / PF5
// (RX) through the board's USB bridge - the binding of console.cpp and
// of test_avr_platform.cpp, the same Uart<2, Route::alt1> with its 64/256
// rings and its three vectors - at 115200 8N1, the rate every other
// family's bench console runs at (the console app and the platform suite
// run this port at 460800; a print at 460800 is this file's console_baud
// changed and nothing else). The TestBench frame and the polled prompt
// loop are test_avr_meter's. No kernel and no AO: the letters are plain
// functions and the idle path is called by hand, so what is measured is
// the transport, the runtime and the idle path, never a dispatch.
//
// THE CLOCK: CLK_PER at 24 MHz, the rate test_avr_platform runs at - the
// DB's crystal on PA0/PA1, or on a DA (no crystal oscillator) an external
// 24 MHz clock on PA0, with OSCHF at the same rate as the fallback either
// way (avrxt/clock.hpp); the banner says which one runs. On the AVR EA
// board CLK_PER is its 20 MHz quartz, and three things move with the part
// (each a constant below): letter m's runs stop at a third of the SRAM
// (2048 bytes on its 6 KB), letter u's loop is USART1 on its DEFAULT
// route (TXD PC0, where TCA0's PORTC route puts WO0; the EA has no USART4)
// and its top rate CLK_PER/8 (2.5 Mbaud), and letter e's select and D/C
// are PD2/PD3 (that board's PA2/PA3 are the I2C bus its partner shares).
//
// THE RULER is `Ruler` below: TCB1 and TCB2 cascaded into one 32-bit
// counter of CLK_PER cycles (avrxt/tcb.hpp's CascadedCounter, the
// instrument test_avr_platform takes its timings with), wrapping at 2^32
// - 178 s at 24 MHz. TCB1 counts CLK_PER; its overflow event on channel
// 2 clocks TCB2; a software event on channel 5 latches both halves into
// their CCMP registers (TCB2 through CASCADE, one CLK_PER behind), and
// read() waits for both CAPT flags, bounded, then reads the two
// captures. The console takes USART2 and the timebase the RTC's PIT at
// 1024 Hz (avrxt/ticker.hpp), nothing else, so the two TCBs and the two
// channels are free. The carry is on channel 2 and not 4 because a PORTE
// pin's event reaches channels 4 and 5 alone (16.5) and letter u takes
// one of them. now() is always_inline AND
// flatten, so the whole read lands inline in every vector and in every
// loop that stamps, with no call; and it takes the platform's
// CriticalSection around read(), because the read is a sequence and not
// a load - a 16-bit CCMP is read through the TCB's one TEMP register,
// and a handler that latches a new snapshot between the thread's two
// half reads would hand it the high half of another instant. Inside a
// vector the mask is already down (no interrupt nests on this core), and
// the guard costs its IN, CLI and OUT. hz() is SysClock::hz.
//
// The tick vector's meter takes the same ruler. The SysTick families need
// a second one there, because their ruler IS the ticker's count composed
// with its counter and reads one period low inside the tick handler;
// this ruler is two timers the PIT never touches, so a stamp in the PIT
// vector reads what a stamp anywhere else reads.
//
// THE PLATFORM the idle path runs on is brio::BenchIdle<AvrPlatform,
// Ruler> (`Idle`): every idle turn is cli() then Idle::idle(), which
// stamps the window around AvrPlatform::idle()'s SLEEP in IDLE mode.
//
// THE METERS: one IsrMeter per bound vector - USART2_RXC (`rxc_meter`),
// USART2_DRE (`dre_meter`), RTC_PIT (`tick_meter`), letter u's two
// USART4 vectors in their metered binding (`u4_meter`), and letter i's
// two TWI0 vectors in theirs (`twim_meter`, `twis_meter`) - all on Ruler, the
// enter() stamp the handler's first statement and leave() its last, the
// driver's always_inline body between them. The counters are read under
// AvrPlatform::CriticalSection: on an 8-bit core a 32-bit sum is four
// loads, and a handler may write it between two of them.
//
// What each letter prints:
//
//   r  THE RULER'S SELF-CHECK. delay_us(clock, 999) read on the ruler,
//      interrupts on: verdicts "at least the due cycles" (999 x 24) and
//      "under the due cycles + 5 per cent". The PIT's nominal period (32
//      cycles of a 32.768 kHz clock, 976.6 us) is shorter than the wait,
//      so a tick lands inside it unless the internal 32 kHz oscillator
//      runs more than 2.3 per cent slow, and the line printed says what
//      the handlers took; this delay refuses nothing, 999 is the figure
//      every family's letter r reads. Then the instrument's cost, four
//      bench lines with n=0 and wire=0. Three are the AVERAGE of the run
//      named,
//      every field divided by the units and rounded to the nearest (the
//      raw totals printed on the line above):
//        ruler     one Ruler::now(), over 1000 reads in a loop (the
//                  loop's 16-bit count and branch and a volatile 32-bit
//                  store of the value - four STS - are in it);
//        stamp     one enter()+leave() pair of a namespace-scope IsrMeter
//                  with nothing between, over 1000 pairs, a compiler
//                  barrier between pairs so each pair loads and stores the
//                  meter's sums as a handler does: irq=1, isr = what the
//                  meter charges an EMPTY body, the floor under every
//                  vector's isr (both runs are functions of their own,
//                  so the loop holds nothing else live and the code is
//                  the code a vector carries);
//        window    one idle turn (cli, the window's two stamps, the
//                  SLEEP, the tick that ends it, the loop's test on the
//                  Stopwatch) over the turns of 100 ms: wall is one PIT
//                  period, irq=1, isr is the TICK HANDLER's cycles - it
//                  ran inside the window, so busy holds it - and busy -
//                  isr is the turn's own cost;
//      and one is the BEST of 8, as letter m's lines are:
//        stopwatch an empty Stopwatch interval, start() then elapsed()
//                  with nothing between: the floor every Stopwatch wall
//                  of letters m, p and t holds beyond its operation, the
//                  tail of one ruler read and the head of the next.
//   m  memcpy and memset of 1, 16, 256 and 4096 bytes between two static
//      buffers in SRAM, each the BEST of 8 runs on a Stopwatch, the length
//      read from a volatile so the call is the library's and not an
//      inlined copy. The routines are avr-libc's: the 32-bit runtime
//      (design/runtime.md) is not linked into an AVR image, and on this
//      core there is no word path to take - every load and store moves
//      one byte, so the buffers' alignment changes nothing. No idle and
//      no interrupt expected but the tick: busy = wall, irq and isr
//      whatever tick landed in the best run (the 4096-byte memcpy outlasts
//      a PIT period, so every one of its runs holds one).
//   p  a print of 1, 16, 256 and 4096 bytes - print(serial, s) with s a
//      static string in flash of that length (rows of 62 digits and a
//      CRLF; the 1-byte one is the final LF), then the DRAIN: tx_idle(),
//      which is the wire's - the ring empty and the last stop bit out,
//      TXCIF cleared by the transport behind the run's last byte (27.5.5).
//      Counters before the print and after the
//      drain. busy = wall (the print and the drain spin); irq and isr are
//      the transport's shape - one DRE interrupt per byte, the silicon's
//      (TXDATA is one byte deep beside the shifter) - plus the ticks that
//      landed, the split printed on the line above.
//   t  the tick's floor: one second (hz cycles on the ruler) of cli()
//      then Idle::idle() turns with the console drained - not a kernel
//      loop: no kernel runs here. wall = the second, irq = the ticks
//      (1024 on the 32 kHz oscillator's nominal rate), isr = the tick
//      handler's cycles, busy = the floor. n=0, wire=0.
//   e  THE SPI HOST (avrxt/spi.hpp, docs/avrxt/spi.md): SpiHost<0> on
//      ALT1 - PE0 (MOSI), PE2 (SCK) and PE1 (MISO: the bytes are not
//      judged, the time is the wire's; nothing drives it on the AVR DA/DB
//      boards, and on the AVR EA board it is one net with PC5 and runs on
//      to the partner board, board.hpp's board::pc_pe_jumpers) - the pins
//      test_avr_spi runs on. Every request is polled, the one way this host runs one
//      (no DMA on these parts): no SPI vector is bound. Every line is
//      the BEST of 8 by wall. n counts BYTES (the frame is a byte here).
//        spi.poll    a polled full-duplex data phase (tx and rx both
//                    set) of 16 and 256 bytes at CLK_PER/2, /4, /16 and
//                    /32: no command, no select, no D/C;
//        spi.poll.tx the same, write-only (rx null) - the display's
//                    shape, the one A1 of the retrospective counted;
//        spi.req     THE PRICE OF A DCS COMMAND: a polled request with a
//                    one-byte command phase and a data phase of 0, 2 and
//                    15 bytes (n = 1, 3, 16) at CLK_PER/16, the select on
//                    PA2 and the D/C on PA3 - two real pads, driven by
//                    the engine as a panel's would be (free on both bench
//                    boards: TWI0's default pins, a GPIO while no TWI
//                    runs; the DB's PF0/PF1 carry the DA's 32 kHz
//                    crystal) - and the line after prints wall minus the
//                    wire's cycles, the fixed cost of the request.
//      The letter's verdict judges the engine's refusal: a request
//      naming SpiEngine::dma answers start() at once with spi_rejected, and
//      SCK, counted on its event, never moves.
//      The vendor's column (`spi.vendor` in benchmark.md's protocol) is
//      not in this image: the AVR has no vendor library, and the data
//      sheet's own sequence (28.3.2.1.1 and 28.3.2.1.2) runs as a bare
//      loop in a scratch program beside this one, the number in
//      docs/avrxt/spi.md.
//   u  THE UART TRANSPORT (avrxt/usart.hpp's Uart, docs/avrxt/usart.md):
//      `Loop` = Uart<4, Route::def, 256, 256> on USART4's default route
//      in internal loop-back (LBME: the receiver listens to the TXD pad
//      PE0, RXD PE1 is not read) - test_avr_serial's single-board loop,
//      nothing to wire. Four rates: 115200 and 1 000 000 in normal mode
//      (BAUD 833 and 96), 2 000 000 and 3 000 000 in double speed (RXMODE
//      CLK2X, BAUD 96 and 64 - CLK_PER / 8, the register's floor and the
//      loop's top rate). The
//      console, USART2, is never touched. The two USART4 vectors are bound
//      FOUR WAYS at once, chosen per run by GPR0 (the general purpose
//      register at I/O 0x1C, which SBIS/SBIC read without touching SREG):
//      the vector is naked, a chain of skips and JMPs, and each binding is
//      a handler gcc compiles whole with its own prologue -
//        plain    (GPR0 = 0) the driver's body alone, the binding an app
//                 writes, behind the dispatch's first exit (SBIS and JMP,
//                 four cycles): the line the wire sees, isr=0;
//        metered  (0x81) the IsrMeter around the body, as every other
//                 vector here: irq and isr exact, but the stamps cost
//                 about 220 cycles an entry - nearly a frame at 1 Mbaud
//                 (240) and nearly three at 3 Mbaud (80);
//        counted  (0x84) the body and a 16-bit entry count, twelve cycles:
//                 how many entries the bytes took, printed as a note;
//        stamped  (0x82, RXC only) the body, then TCB0's count stored as
//                 the moment the entry left the body (uart.edge).
//      Every op runs metered, counted and plain, ONE run each (the loop is
//      deterministic); n counts bytes.
//        uart.tx       256 and 4096 bytes queued by write_bulk() as the
//                      ring takes them, the thread spinning on a full ring
//                      (print's policy: busy = wall), the wall closed by
//                      tx_idle(), the wire's (the last stop bit out) - the
//                      receiver OFF, so the line is the transmitter's
//                      alone; the plain run is `uart.tx.bare`;
//        uart.rx       bursts of 16 and 256 bytes through the interrupt
//                      receiver, SENT BY NO CPU: the transmitter off, PE0
//                      is PORT's and TCA0's WO0 drives it (single slope,
//                      PER one frame, the start bit from the compare match
//                      to TOP), a stream of 0xFF frames back to back at
//                      the generator's rate, so the receiver alone is
//                      measured - on a loop the same core fed by the thread
//                      at 3 Mbaud would measure the thread; the thread
//                      drains the ring by read_span()/consume() as it goes
//                      and sums the bytes; the wall runs from the timer's
//                      enable to the n-th byte consumed; the line after
//                      says what arrived and the three counters that can
//                      move; the plain run is `uart.rx.bare`;
//        uart.edge     the receive edge's latency, the stamped binding:
//                      TCB0 free-running at CLK_PER in capture mode, its
//                      capture fed by the TXD pad's rising edges (EVSYS
//                      channel 4), so the last frame's stop bit begins at
//                      the capture and ends one bit time later (S x BAUD /
//                      64 CLK_PER, exact); the burst is sent by the
//                      resource's polled send() and its last byte is 0x00,
//                      whose stop bit is the only rising edge in it. n=1:
//                      wall = TCB0 where rxc() returned true (the edge the
//                      glue posts on) minus the stop bit's end - negative
//                      when the edge comes first, RXCIF rising in the
//                      middle of the stop bit (usart.md); n=16: the same
//                      for the burst's LAST byte (the edge itself came with
//                      the first). The pin event and the capture's
//                      synchronizer add two or three cycles.
//      The vendor's column (`uart.vendor`): no vendor library on this
//      family; the data sheet's sequence (27.3.2.4: RXDATAH, then RXDATAL)
//      as a bare RXC handler into a ring of its own runs in a scratch
//      program beside this one, the number in docs/avrxt/usart.md.
//   i  THE I2C HOST (avrxt/twi.hpp's I2cHost, docs/avrxt/twi.md):
//      I2cHost<0> on TWI0's DEFAULT pair PA2 (SDA) / PA3 (SCL) against
//      the SAME instance's client on the route's DUAL pair PC2 / PC3
//      (address 0x42), the desk's bus node closing the circuit - the
//      dual loop test_avr_twi runs, 1.5k pull-ups to +5 V. The client is
//      served from its own vector (TWI0_TWIS) in Smart mode, so every
//      byte costs the bus TWO handler latencies on this one core: the
//      client's before the acknowledge and the host's after it. Both
//      vectors are bound twice, chosen per run by GPR0's bit 7 as in
//      letter u: metered (the IsrMeter around the body; irq and isr
//      exact, the stamps stretching SCL) and plain (the body alone).
//      Per speed (100 kHz, 400 kHz, 1 MHz with FMPEN on both pairs, the
//      default timing Options - the specification's edges charged), the
//      SCL period is MEASURED first: TCB0 in frequency mode on PA3's pin
//      event (channel 0), the shortest period over four 16-byte writes.
//      Then every op, the best of 8 by wall, metered (the thread idles
//      between the vector's edges: busy is the core's) and plain (the
//      thread SPINS on the completion edge, so nothing but the drivers'
//      bodies runs: the wall the wire sees, `.bare`); n counts data
//      bytes:
//        i2c.write       n = 1, 2, 16, 255 bytes after the address;
//        i2c.read        n = 1, 2, 16, 255, Smart mode off, and
//        i2c.read.smart  the same with the engine's Smart mode on;
//        i2c.wr          one byte written, a repeated START, n - 1 = 1,
//                        2, 16 read (both modes, as the reads);
//        i2c.probe       the address alone, ACKed (n=0), and
//        i2c.probe.nack  to 0x77, nobody's: i2c_nack_addr;
//        i2c.read.nack   a one-byte READ to 0x77: its address NACK is
//                        i2c_nack_addr as a write's is.
//      The line after each prints the wire's cycles, wall minus them
//      (the tenure's fixed cost plus every frame's stretch), the client's
//      entries, and on the metered line the split per run between the
//      host's vector and the client's. The letter's verdict: every
//      tenure completed with its status and every read is byte-exact
//      (the client serves 0, 1, 2, ...).
//      The vendor's column (`i2c.vendor`): no vendor library; the data
//      sheet's own polled host sequence (29.3.2.2.3 - 29.3.2.2.5) runs in
//      a scratch program beside this one against the same client, the
//      numbers in docs/avrxt/twi.md.
//
// THE WIRES (the `wire` field, bytes per second, and why it is the
// limit):
//   print   115200 baud over the ten bits of an 8N1 frame (a start bit,
//           eight data bits, a stop bit): 11 520 B/s. The fractional
//           generator makes the rate exact to the tick at 24 MHz
//           (BAUD = 64 x 24e6 / (16 x 115200) = 833.33, 833 written:
//           115 246 baud, 0.04 per cent over); the configured rate is the
//           figure.
//   memcpy  one byte per three cycles x hz = 8 000 000 B/s: a byte copied
//           is one LD from SRAM and one ST to it, 2 and 1 cycles on this
//           core (AVR Instruction Set Manual DS40002198B, table 5-4, the
//           AVRxt column, note 2: internal SRAM). The loop's count and
//           branch are the implementation's.
//   memset  one byte a cycle x hz = 24 000 000 B/s: one ST per byte
//           (the same table), nothing loaded.
//   spi.*   SCK / 8 bytes a second: one frame of eight bits a byte, the
//           division exact at every rate (docs/avrxt/spi.md).
//   i2c.*   the tenure's own time on the bus: its SCL rising edges -
//           nine a frame (the address and every data byte with its
//           acknowledge), one for a repeated START, one for the STOP -
//           times the SCL period measured on PA3, as n data bytes over
//           that time. The engine's completion edge is the STOP's
//           COMMAND, a period before the STOP's own edge, so wall minus
//           wire reads one SCL period low on every tenure.
//   uart.*  the rate the generator really produces (the BAUD register
//           read back, usart_actual_baud) over the ten bits of an 8N1
//           frame: 11 524, 100 000, 200 000 and 300 000 B/s.
//   r and t wire=0: an instrument's cost and an idle second carry no
//           bytes.
//
// THE INSTRUMENT'S COST, and how a reader subtracts it: every line is
// RAW. A Stopwatch wall holds the `stopwatch` line's wall beyond the
// operation; a vector's isr holds the `stamp` line's isr per interrupt
// (what an empty body is charged); an idle turn's busy holds the
// `window` line's busy - isr. What a metered vector costs OUTSIDE its
// two snapshots is not in isr at all, and on this core it is the larger
// part: the hardware entry, a prologue that pushes the registers the
// ruler's read and the meter's 32-bit sums occupy, the head of enter()'s
// read before its snapshot, the tail of leave()'s read after its
// snapshot with the three sums, the epilogue and RETI - counted as thread
// time when the handler preempted the thread and as IDLE when it ran in
// a window. Letter r's delay line measures that whole for the tick
// vector: when it names one handler, the delay's excess over the due
// count, less the `stopwatch` floor, is one tick handler all told. Two seams util/bench.hpp states
// are left open: the entry and exit latency (six cycles in, 15.3.2.3 and
// table 15-1 of DS40002247B, five more from sleep, four for RETI) count
// as idle, and a handler landing between the SLEEP's wake and the
// window's close counts in both.
//
// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 115200

#include <avr/interrupt.h>
#include <stdint.h>
#include <string.h>

#include <array>
#include <string_view>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/spi.hpp"
#include "avrxt/tca.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "kernel/time.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "board.hpp"

// The board's HF clock: its source and rate are the board file's.
using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using P = AvrPlatform;
using Serial = Uart<2, Route::alt1>;  // rings 64/256 (defaults)
constexpr Serial serial;
using Usart2 = Serial::Resource;

constexpr uint32_t console_baud = 115200;
constexpr uint32_t frame_bits = 10;  // 8N1

// ---- the ruler ---------------------------------------------------------------

using WatchLo = Tcb<1>;
using WatchHi = Tcb<2>;
using Watch = CascadedCounter<WatchLo, WatchHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<5>;

/// TCB1 + TCB2 cascaded: CLK_PER cycles, 32 bits (the file header).
struct Ruler {
    [[gnu::always_inline, gnu::flatten]] static uint32_t now() {
        P::CriticalSection cs;
        return Watch::read();
    }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

using Idle = BenchIdle<P, Ruler>;
static_assert(Platform<Idle>);

// One meter per bound vector, and the bare one letter r times.
IsrMeter<Ruler, Idle> rxc_meter;
IsrMeter<Ruler, Idle> dre_meter;
IsrMeter<Ruler, Idle> tick_meter;
IsrMeter<Ruler, Idle> u4_meter;
IsrMeter<Ruler, Idle> twim_meter;
IsrMeter<Ruler, Idle> twis_meter;
IsrMeter<Ruler, Idle> empty_meter;

/// The counters, read quiescent and under the mask (the file header).
BenchCounters counters() {
    P::CriticalSection cs;
    return bench_counters<Idle>(rxc_meter, dre_meter, tick_meter, u4_meter, twim_meter,
                                twis_meter);
}

TestBench<Serial> bench;

// ---- the wires (the file header) ---------------------------------------------

constexpr uint32_t print_wire_bps = console_baud / frame_bits;
constexpr uint32_t memcpy_wire_bps = SysClock::hz / 3u;
constexpr uint32_t memset_wire_bps = SysClock::hz;

/// The largest run letter m copies and letter p prints: the largest power
/// of two under a third of the part's SRAM, 4096 at most - letter m holds
/// two buffers of it - so 4096 on the AVR DA/DB's 16 KB and 2048 on the
/// AVR EA's 6 KB, the split tier's (docs/avrxt/README.md, "The group axis").
constexpr uint16_t max_size = [] {
    uint16_t n = 4096u;
    while (n > static_cast<uint32_t>(INTERNAL_SRAM_SIZE) / 3u) n = static_cast<uint16_t>(n / 2u);
    return n;
}();
constexpr std::array<uint16_t, 4> sizes{1u, 16u, 256u, max_size};

// ---- the console's drain ------------------------------------------------------

/// Every queued console byte off the wire - the ring empty, the last stop
/// bit out (tx_idle() is the wire's, avrxt/usart.hpp) - bounded on the
/// kernel tick (the cascade is the letters' ruler): false on a wedged
/// console.
bool console_drain() {
    return wait_ticks<P>([] { return Serial::tx_idle(); }, ticks_from_ms<P>(200));
}

/// The drains of this letter that ran out of their budget: a measured run
/// that follows one carries the console's interrupt, and the letter's
/// closing verdict (drained_verdict()) says so.
uint8_t drain_misses = 0;

/// Let the console fall silent so its interrupt lands in nothing measured
/// next; a drain that runs out is counted, the run still printed.
void drain() {
    if (!console_drain() && drain_misses != 0xFFu) {
        ++drain_misses;
    }
}

/// Every letter's closing verdict: no measured run followed a drain that
/// ran out. Clears the count for the next letter.
void drained_verdict() {
    bench.verdict("the console fell silent before every measured run", drain_misses == 0u);
    drain_misses = 0;
}

// ---- helpers --------------------------------------------------------------------

/// A run's numbers divided by its units, rounded to the nearest.
BenchSample per_unit(const BenchSample& s, uint32_t units) {
    const auto avg = [units](uint32_t v) { return (v + units / 2u) / units; };
    return {avg(s.wall), avg(s.busy), avg(s.irq), avg(s.isr)};
}

void print_totals(uint32_t units, const char* what, const BenchSample& s) {
    print(serial, "  over ", units, ' ', what, ": wall=", s.wall, " busy=", s.busy, " irq=", s.irq,
          " isr=", s.isr, crlf);
}

/// The best (shortest wall) of 8 runs of `op` on a Stopwatch; the barrier
/// after each run keeps what op wrote alive.
template <typename Op>
BenchSample best_of_8(Op op) {
    BenchSample best{};
    Stopwatch<Ruler> sw;
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters c0 = counters();
        sw.start();
        op();
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        asm volatile("" ::: "memory");
        if (run == 0u || s.wall < best.wall) {
            best = s;
        }
    }
    return best;
}

// =============================================================================
// r - the ruler's self-check and the instrument's cost
// =============================================================================
constexpr uint32_t probe_us = 999u;
constexpr uint32_t probe_due = SysClock::hz / 1'000'000u * probe_us;
constexpr uint16_t reps = 1000u;

/// What the meters and the ruler print beside letter r's runs.
BenchCounters counters_with_empty() {
    P::CriticalSection cs;
    return bench_counters<Idle>(rxc_meter, dre_meter, tick_meter, u4_meter, empty_meter);
}

volatile uint32_t ruler_sink = 0;

// The two runs below are functions of their own, out of line: inside the
// letter's body the loop would share the registers of everything else
// live there, and the compiler would compose each read through the stack
// frame - a cost of that body, not of the read a vector carries.

/// 1000 reads of the ruler, each stored to a volatile word.
[[gnu::noinline]] BenchSample run_reads() {
    const BenchCounters c0 = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    for (uint16_t i = 0; i < reps; ++i) {
        ruler_sink = Ruler::now();
    }
    const uint32_t wall = sw.elapsed();
    return bench_sample(wall, c0, counters());
}

/// 1000 stamp pairs of the bare meter with nothing between, a compiler
/// barrier between pairs so each pair loads and stores the meter's sums
/// as a handler does.
[[gnu::noinline]] BenchSample run_pairs() {
    const BenchCounters c0 = counters_with_empty();
    Stopwatch<Ruler> sw;
    sw.start();
    for (uint16_t i = 0; i < reps; ++i) {
        empty_meter.enter();
        empty_meter.leave();
        asm volatile("" ::: "memory");
    }
    const uint32_t wall = sw.elapsed();
    return bench_sample(wall, c0, counters_with_empty());
}

void tr_ruler() {
    drain();
    Stopwatch<Ruler> sw;
    {
        const BenchCounters c0 = counters();
        sw.start();
        delay_us(clock, probe_us);
        const uint32_t took = sw.elapsed();
        const BenchSample s = bench_sample(took, c0, counters());
        print(serial, "  delay_us(clock, ", probe_us, "): ", took, " cycles on the ruler (due ",
              probe_due, "), ", s.irq, " handler(s) inside it, ", s.isr, " cycles between their stamps",
              crlf);
        bench.verdict("the ruler reads delay_us(999) at least the due cycles", took >= probe_due);
        // The folded delay is exact; over it, the ruler's start and read
        // (under a hundred cycles) and the ticks that land inside: at most
        // two in 999 us (1024 Hz within OSC32K's 10 %), each handler under
        // two hundred cycles (the line above prints them) - 500 cycles,
        // inside 5 per cent of the due (999 at 20 MHz, 1199 at 24).
        bench.verdict("and under the due cycles + 5 per cent", took <= probe_due + probe_due / 20u);
    }

    // ruler: one read
    drain();
    {
        const BenchSample s = run_reads();
        print_totals(reps, "reads", s);
        bench_line(serial, "ruler", 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // stamp: one enter()+leave() pair, nothing between
    drain();
    {
        const BenchSample s = run_pairs();
        print_totals(reps, "pairs", s);
        bench_line(serial, "stamp", 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // stopwatch: an empty interval, best of 8
    drain();
    bench_line(serial, "stopwatch", 0u, best_of_8([] {}), Ruler::hz(), 0u);

    // window: one idle turn with nothing pending but the tick
    {
        drain();
        const uint32_t turns0 = Idle::idle_turns();
        const BenchCounters c0 = counters();
        sw.start();
        while (sw.elapsed() < Ruler::hz() / 10u) {
            cli();
            Idle::idle();
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        const uint32_t turns = Idle::idle_turns() - turns0;
        print_totals(turns, "turns", s);
        bench_line(serial, "window", 0u, per_unit(s, turns), Ruler::hz(), 0u);
    }
    drained_verdict();
}

// =============================================================================
// m - memcpy and memset
// =============================================================================
uint8_t mem_src[max_size];
uint8_t mem_dst[max_size];
volatile uint16_t mem_len = 0;

void tm_memory() {
    for (uint16_t i = 0; i < max_size; ++i) {
        mem_src[i] = static_cast<uint8_t>(i);
    }
    for (const uint16_t n : sizes) {
        mem_len = n;
        const uint16_t len = mem_len;
        drain();
        const BenchSample s = best_of_8([len] { memcpy(mem_dst, mem_src, len); });
        bench_line(serial, "memcpy", n, s, Ruler::hz(), memcpy_wire_bps);
    }
    for (const uint16_t n : sizes) {
        mem_len = n;
        const uint16_t len = mem_len;
        drain();
        const BenchSample s = best_of_8([len] { memset(mem_dst, 0x5A, len); });
        bench_line(serial, "memset", n, s, Ruler::hz(), memset_wire_bps);
    }
    drained_verdict();
}

// =============================================================================
// p - a print through the console
// =============================================================================
/// The payload: rows of 62 digits and a CRLF, NUL-terminated; the string
/// of length n is its last n bytes.
constexpr std::array<char, max_size + 1u> payload = [] {
    std::array<char, max_size + 1u> t{};
    for (uint16_t i = 0; i < max_size; ++i) {
        const uint16_t col = i % 64u;
        t[i] = col == 62u ? '\r' : col == 63u ? '\n' : static_cast<char>('0' + (i / 64u + col) % 10u);
    }
    t[max_size] = '\0';
    return t;
}();

/// One meter's count and cycles at an instant, for the per-vector split.
struct Share {
    uint32_t irq;
    uint32_t cycles;
};

template <typename M>
Share share(const M& m) {
    P::CriticalSection cs;
    return {m.count(), m.cycles()};
}

void tp_print() {
    Stopwatch<Ruler> sw;
    for (const uint16_t n : sizes) {
        drain();
        const char* text = payload.data() + (max_size - n);
        const Share dre0 = share(dre_meter);
        const Share tick0 = share(tick_meter);
        const BenchCounters c0 = counters();
        // The drain is the measured thing here: the masked tick read in
        // its poll costs the DRE handler a few cycles of a 2083-cycle
        // frame at 115200.
        sw.start();
        print(serial, text);
        const bool idle = console_drain();
        const uint32_t wall = sw.elapsed();
        if (!idle && drain_misses != 0xFFu) {
            ++drain_misses;
        }
        const BenchSample s = bench_sample(wall, c0, counters());
        const Share dre1 = share(dre_meter);
        const Share tick1 = share(tick_meter);
        print(serial, crlf, "  dre: irq=", dre1.irq - dre0.irq, " isr=", dre1.cycles - dre0.cycles,
              "  tick: irq=", tick1.irq - tick0.irq, " isr=", tick1.cycles - tick0.cycles, crlf);
        bench_line(serial, "print", n, s, Ruler::hz(), print_wire_bps);
    }
    drained_verdict();
}

// =============================================================================
// t - the tick's floor
// =============================================================================
void tt_tick() {
    drain();
    // The idle turns below end only on an interrupt, the tick the one left:
    // a tick that does not run ends the letter here, an edge waited for at
    // most 10 ms (ten periods) on the ruler.
    const uint32_t k0 = P::now();
    if (!wait_until<Ruler>([k0] { return P::now() != k0; }, 10'000u)) {
        bench.verdict("the 1024 Hz tick runs (an edge within 10 ms)", false);
        return;
    }
    Stopwatch<Ruler> sw;
    const BenchCounters c0 = counters();
    sw.start();
    while (sw.elapsed() < Ruler::hz()) {
        cli();
        Idle::idle();
    }
    const uint32_t wall = sw.elapsed();
    const BenchSample s = bench_sample(wall, c0, counters());
    bench_line(serial, "tick", 0u, s, Ruler::hz(), 0u);
    drained_verdict();
}

// =============================================================================
// e - the SPI host: spi.poll, spi.poll.tx, spi.req
// =============================================================================
namespace de {

using SpiHw = SpiHost<0, SpiRoute::alt1>;   // PE0 MOSI, PE1 MISO, PE2 SCK
// The select and the D/C, two real pads: PA2/PA3 where they are free;
// on the AVR EA board (PC4..PC7 jumpered to the partner's wires,
// board.hpp's board::pc_pe_jumpers) PA2/PA3 are the I2C bus the
// partner board shares, so PD2/PD3 there.
using Cs = std::conditional_t<board::pc_pe_jumpers, Pin<'D', 2>, Pin<'A', 2>>;
using Dc = std::conditional_t<board::pc_pe_jumpers, Pin<'D', 3>, Pin<'A', 3>>;
using S0 = SpiHw::Resource;
/// The refusal's witness: the SPI's SCK event counted by TCB0.
using ChSck = EventChannel<0>;
using SckCount = PulseCounter<Tcb<0>>;

/// The rates letter e runs at: the family's fastest (CLK_PER/2, where the
/// polled loop is counted at about 1.3 times the wire full duplex and
/// within a cycle of it write-only), the second fastest, the one the DCS
/// link reads at, and CLK_PER/32, where the loop is counted wire-bound.
constexpr SpiClock rates[] = {SpiClock::div2, SpiClock::div4, SpiClock::div16, SpiClock::div32};
constexpr uint16_t lengths[] = {16u, 256u};

constexpr uint32_t sck_hz(SpiClock c) { return spi_sck_hz(SysClock::hz, c); }
constexpr uint32_t wire_bps(SpiClock c) { return sck_hz(c) / 8u; }
/// CLK_PER cycles the wire takes for n bytes at a rate.
constexpr uint32_t wire_cycles(SpiClock c, uint32_t n) {
    return n * 8u * static_cast<uint32_t>(spi_division(c));
}

/// A data-phase request over the two static buffers: tx always lent,
/// rx lent or null, no command, no select, no D/C.
SpiHw::Request data_request(SpiClock c, uint16_t n, bool duplex, bool polled) {
    SpiHw::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(mem_src));
    if (duplex) {
        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(mem_dst));
    }
    r.len = n;
    r.clock = c;
    r.mode = SpiMode::mode0;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    return r;
}

/// spi.poll and spi.poll.tx: the polled loop, both shapes.
void poll() {
    for (const bool duplex : {true, false}) {
        for (const SpiClock c : rates) {
            for (const uint16_t n : lengths) {
                drain();
                const SpiHw::Request r = data_request(c, n, duplex, true);
                const BenchSample s = best_of_8([&r] { (void)SpiHw::start(r); });
                bench_line(serial, duplex ? "spi.poll" : "spi.poll.tx", n, s, Ruler::hz(),
                           wire_bps(c));
                print(serial, "  CLK_PER/", spi_division(c), ", wire ", wire_cycles(c, n),
                      " cycles: above the wire ", s.wall - wire_cycles(c, n), crlf);
            }
        }
    }
}

/// The refusal: a request naming SpiEngine::dma (asynchronous is DMA, and
/// these parts have none) answers start() true at once with
/// spi_rejected, and SCK - its event counted by TCB0 - never moves; the
/// same request polled, the control, counts its 16 x 8 edges.
bool refusal() {
    drain();
    ChSck::source(S0::SckEvent{});
    SckCount::init(ChSck{});
    SckCount::reset();
    SpiHw::Request r = data_request(SpiClock::div16, 16u, true, false);
    const bool sync = SpiHw::start(r);
    const uint8_t status = SpiHw::status();
    const uint16_t edges = SckCount::count();
    r.engine = SpiEngine::polled;
    const bool ran = bus_ended_with<SpiHw>(r, spi_ok);
    const uint16_t control = SckCount::count();
    Tcb<0>::disable();
    ChSck::off();
    print(serial, "  a request not marked polled: start() ", sync ? "true" : "false",
          ", status ", status, " (spi_rejected ", spi_rejected, "), SCK edges ", edges,
          "; the same request polled: ", control - edges, " edges (128)", crlf);
    return sync && status == spi_rejected && edges == 0u && ran && control == 128u;
}

/// spi.req: the price of a DCS command - one command byte, a data
/// phase of 0, 2 and 15 bytes, the select and the D/C on real pads.
void req() {
    static const uint8_t command = 0x2C;   // RAMWR, the panel's memory write
    constexpr uint16_t data_lengths[] = {0u, 2u, 15u};
    for (const uint16_t len : data_lengths) {
        drain();
        SpiHw::Request r{};
        r.cs = Cs::ref();
        r.dc = Dc::ref();
        r.cmd = lend<Lease::reply>(&command);
        r.cmd_len = 1;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(mem_src));
        r.len = len;
        r.clock = SpiClock::div16;
        r.mode = SpiMode::mode0;
        r.engine = SpiEngine::polled;
        const uint16_t n = static_cast<uint16_t>(1u + len);
        const BenchSample s = best_of_8([&r] { (void)SpiHw::start(r); });
        bench_line(serial, "spi.req", n, s, Ruler::hz(), wire_bps(SpiClock::div16));
        print(serial, "  wire ", wire_cycles(SpiClock::div16, n), " cycles: fixed cost ",
              s.wall - wire_cycles(SpiClock::div16, n), " cycles", crlf);
    }
}

}  // namespace de

/// Whether nothing else holds the host's driven pads (MOSI PE0, SCK PE2)
/// low: on a board whose PE pads are one net with PC4..PC7 and run on to
/// the partner board (board::pc_pe_jumpers), each read with its pull-up
/// on after 100 us (a pull-up of tens of kilohms charges a pad, a jumper
/// and a wire within microseconds), then handed back with no pull. A pad
/// read low is driven from the other side, and a high driven from here
/// would fight it; a partner driving high reads as the pull-up does,
/// which this check cannot tell apart.
bool spi_pads_free() {
    if constexpr (!board::pc_pe_jumpers) {
        return true;
    } else {
        using Pads = PinSet<Pin<'E', 0>, Pin<'E', 2>>;
        Pads::input(PinPull::up);
        delay_us(clock, 100);
        const bool high = Pads::read() == Pads::mask;
        Pads::input();
        return high;
    }
}

void te_spi() {
    using namespace de;
    if (!spi_pads_free()) {
        bench.skip("PE0 or PE2 is held low from the partner's side: the SPI host's legs");
        drain_misses = 0;
        return;
    }
    for (uint16_t i = 0; i < 256u; ++i) {
        mem_src[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    Cs::set();
    Cs::output();
    Dc::output();
    if (!SpiHw::init(clock)) {
        print(serial, "  the SPI host did not come up", crlf);
        bench.verdict("the SPI host came up", false);
        drain_misses = 0;
        return;
    }
    de::poll();
    de::req();
    const bool refused = de::refusal();
    SpiHw::release();
    Cs::input();
    Dc::input();
    bench.verdict("a request not marked polled is refused, the wire untouched", refused);
    drained_verdict();
}

// =============================================================================
// u - the UART transport: uart.tx, uart.rx, uart.edge
// =============================================================================
namespace du {

/// The loop's USART: USART4 at its default route (TXD PE0) on the AVR
/// DA/DB; on the AVR EA, which has none, USART1 at its default route (TXD
/// PC0) - where TCA0's WO0 reaches the TXD pad too, on its PORTC route.
constexpr bool loop_on_porte = usart_count >= 5;
constexpr uint8_t loop_n = loop_on_porte ? 4 : 1;
constexpr char loop_port = loop_on_porte ? 'E' : 'C';
using Loop = Uart<loop_n, Route::def, 256u, 256u>;   // TXD PE0 / PC0, RXD unused (LBME)
using U4 = Loop::Resource;
using Stamp = Tcb<0>;                           // CLK_PER, capture on the pad's rising edge
using ChPad = EventChannel<4>;
using Pad = Pin<loop_port, 0>;
using Gen = Tca<0>;                             // uart.rx's sender: WO0 on the TXD pad

/// The binding GPR0 selects (the file header): bit 7 marks an
/// instrumented binding, so the plain one is the dispatch's first exit.
constexpr uint8_t plain = 0x00;
constexpr uint8_t metered = 0x81;
constexpr uint8_t stamped = 0x82;
constexpr uint8_t counted = 0x84;

volatile uint16_t rxc_entries = 0;
volatile uint16_t dre_entries = 0;
volatile uint16_t edge_at = 0;       ///< TCB0 where rxc() returned true
volatile uint16_t last_at = 0;       ///< TCB0 at the last stamped entry
volatile bool edge_seen = false;

struct LoopRate {
    uint32_t baud;
    bool clk2x;
};
constexpr LoopRate loop_rates[] = {
    {115'200u, false}, {1'000'000u, false}, {2'000'000u, true}, {SysClock::hz / 8u, true}};

/// The loop at a rate: the task's init (normal speed), loop-back, and in
/// double speed RXMODE and the divisor rewritten under it.
void loop_at(const LoopRate& r) {
    Loop::init(clock, r.clk2x ? 115'200u : r.baud);
    U4::loop_back(true);
    if (r.clk2x) {
        U4::rx_mode(UsartRxMode::clk2x);
        U4::baud_reg(usart_baud_reg(SysClock::hz, r.baud, 8u));
    }
}

uint32_t actual_baud() { return U4::actual_baud(SysClock::hz); }
uint32_t wire_bps() { return actual_baud() / frame_bits; }
/// One bit in CLK_PER cycles, in 1/64ths: S x BAUD (27.3.2.2.1).
uint32_t bit64() { return static_cast<uint32_t>(U4::samples()) * U4::baud_reg(); }

/// The receive ring emptied (nothing pending is this run's).
void drain_rx() {
    for (;;) {
        const auto run = Loop::read_span();
        if (run.empty()) {
            return;
        }
        Loop::consume(static_cast<uint32_t>(run.size()));
    }
}

/// The transmit runs of this letter that did not leave the wire within
/// their bound (tx_lines()).
uint8_t tx_timeouts = 0;

constexpr uint16_t tx_sizes[] = {256u, 4096u};
constexpr uint16_t rx_sizes[] = {16u, 256u};
constexpr uint8_t modes[] = {metered, counted, plain};

/// The line, or the counted run's note: the binding decides.
/// `moved` is the bytes the run carried (a receive run may take a few
/// more than n before the thread sees n): the per-byte figures divide by it.
void print_run(const char* op, const char* bare_op, uint8_t mode, uint16_t n, uint16_t moved,
               const BenchSample& s, const Share& m0, const Share& m1, uint16_t entries) {
    if (mode == metered) {
        bench_line(serial, op, n, s, Ruler::hz(), wire_bps());
        if (moved == 0u) {   // nothing arrived: no per-byte figure to divide out
            print(serial, "  ", actual_baud(), " baud, metered: per byte irq=- isr=-");
            return;
        }
        print(serial, "  ", actual_baud(), " baud, metered: per byte irq=",
              (m1.irq - m0.irq + moved / 2u) / moved, " isr=",
              (m1.cycles - m0.cycles + moved / 2u) / moved);
    } else if (mode == counted) {
        print(serial, "  ", actual_baud(), " baud, counted: ", entries, " entries for ", moved,
              " bytes, wall ", s.wall);
    } else {
        bench_line(serial, bare_op, n, s, Ruler::hz(), wire_bps());
        print(serial, "  ", actual_baud(), " baud, plain");
    }
}

void tx_lines() {
    U4::enable_rx(false);   // the line is the transmitter's alone
    Stopwatch<Ruler> sw;
    const uint32_t frame = bit64() * frame_bits / 64u;
    for (const uint16_t n : tx_sizes) {
        for (const uint8_t mode : modes) {
            drain();
            GPR.GPR0 = mode;
            const BenchCounters c0 = counters();
            const uint16_t e0 = dre_entries;
            const Share m0 = share(u4_meter);
            // The run's time-out is TIME on the running stopwatch, looked
            // at once every 256 turns as rx_lines() looks at it, so the
            // wall moves by at most one ruler read: a shared wait would
            // read a clock under a mask at every turn, inside the run it
            // times, and delay the DRE handler that paces it. The bound:
            // a frame and 1000 cycles a byte - the metered binding's
            // handler, about 220 cycles, is what paces a run above 1 Mbaud
            // - plus a millisecond.
            const uint32_t limit =
                static_cast<uint32_t>(n) * (frame + 1000u) + SysClock::hz / 1000u;
            uint32_t turns = 0;
            bool late = false;
            sw.start();
            uint16_t sent = static_cast<uint16_t>(Loop::write_bulk({mem_src, n}));
            while (sent < n) {
                if ((++turns & 0xFFu) == 0u && sw.elapsed() > limit) {
                    late = true;
                    break;
                }
                sent = static_cast<uint16_t>(
                    sent + Loop::write_bulk({mem_src + sent, static_cast<size_t>(n - sent)}));
            }
            while (!late && !Loop::tx_idle()) {
                if ((++turns & 0xFFu) == 0u && sw.elapsed() > limit) {
                    late = true;
                }
            }
            const uint32_t wall = sw.elapsed();
            const BenchSample s = bench_sample(wall, c0, counters());
            const Share m1 = share(u4_meter);
            const uint16_t e = static_cast<uint16_t>(dre_entries - e0);
            GPR.GPR0 = plain;
            print_run("uart.tx", "uart.tx.bare", mode, n, n, s, m0, m1, e);
            if (late) {
                print(serial, " - NOT DONE within ", limit, " cycles");
                if (tx_timeouts != 0xFFu) ++tx_timeouts;
            }
            print(serial, crlf);
        }
    }
    U4::enable_rx(true);
}

/// uart.rx: TCA0 sends, the interrupt receiver takes. The transmitter is
/// off, so PORT owns PE0 and TCA0's WO0 drives it: single slope, PER one
/// frame, CMP0 at nine bits - high from BOTTOM to the match (eight data
/// ones and the stop bit), low from the match to TOP (the start bit):
/// a stream of 0xFF frames back to back at the generator's own rate,
/// with no CPU in it. The count starts one cycle short of the match, so
/// the first start bit begins as the timer is enabled. At 115200 the
/// frame is 2082.5 CLK_PER and PER takes 2082: 0.02 per cent fast.
void rx_lines() {
    U4::enable_tx(false);
    Pad::set();
    Pad::output();
    const uint16_t bit = static_cast<uint16_t>(bit64() / 64u);
    const uint16_t frame = static_cast<uint16_t>(bit64() * frame_bits / 64u);
    for (const uint16_t n : rx_sizes) {
        for (const uint8_t mode : modes) {
            drain();
            drain_rx();
            Loop::clear_errors();
            (void)Gen::init({.mode = TcaMode::single_slope, .clock = TcaClock::div1,
                             .period = static_cast<uint16_t>(frame - 1u),
                             .compare0 = static_cast<uint16_t>(9u * bit), .route = loop_port});
            Gen::disable();
            Gen::output_value<0>(true);
            Gen::count(static_cast<uint16_t>(9u * bit - 1u));
            Gen::output<0>(true);
            GPR.GPR0 = mode;
            const BenchCounters c0 = counters();
            const uint16_t e0 = rxc_entries;
            const Share m0 = share(u4_meter);
            Stopwatch<Ruler> sw;
            uint16_t got = 0;
            uint16_t sum = 0;
            uint32_t turns = 0;
            // The run's time-out is TIME on the ruler, not a count of
            // turns: where a binding costs more than a frame (the metered
            // one, about 220 cycles an entry, above 1 Mbaud) the receive
            // vector runs back to back, the thread gets one instruction
            // between two entries, and a turn takes a hundred entries -
            // 100000 turns measured 132 s on the AVR64EA48 at 2 Mbaud,
            // with nothing delivered (each overrun makes the ring skip).
            // The stream lasts n frames; twice that, plus a millisecond for
            // the first start bit and the thread's last turn, ends a run
            // that will not deliver n. Looked at once every 256 turns, so
            // the wall of a run that does deliver moves by at most one
            // ruler read.
            const uint32_t limit = 2u * static_cast<uint32_t>(n) * frame + SysClock::hz / 1000u;
            sw.start();
            Gen::enable();
            while (got < n) {
                ++turns;
                if ((turns & 0xFFu) == 0u && sw.elapsed() > limit) {
                    break;
                }
                const auto run = Loop::read_span();
                if (!run.empty()) {
                    for (const uint8_t b : run) {
                        sum = static_cast<uint16_t>(sum + b);
                    }
                    got = static_cast<uint16_t>(got + run.size());
                    Loop::consume(static_cast<uint32_t>(run.size()));
                }
            }
            const uint32_t wall = sw.elapsed();
            Gen::disable();   // the stream stops here: nothing after the wall is counted
            const uint16_t e = static_cast<uint16_t>(rxc_entries - e0);
            const uint8_t fe = Loop::frame_errors();
            const uint8_t ring = Loop::rx_overruns();
            const uint8_t hw = Loop::hw_overruns();
            const BenchSample s = bench_sample(wall, c0, counters());
            const Share m1 = share(u4_meter);
            Gen::output_value<0>(true);   // the line parked high; a cut frame is drained below
            GPR.GPR0 = plain;
            print_run("uart.rx", "uart.rx.bare", mode, n, got, s, m0, m1, e);
            print(serial, ", delivered ", got, '/', n,
                  sum == static_cast<uint16_t>(0xFFu * got) ? " all 0xFF" : " NOT 0xFF",
                  ", errors fe=", fe, " ring=", ring, " hw=", hw, crlf);
            delay_us(clock, 200);
        }
    }
    Gen::output<0>(false);
    Gen::reset();
    Gen::route('A');
    drain_rx();
    U4::enable_tx(true);
}

/// uart.edge: the stamped binding, the pad's capture, a burst ending in 0x00.
void edge_lines() {
    for (const uint16_t n : {static_cast<uint16_t>(1u), static_cast<uint16_t>(16u)}) {
        drain();
        drain_rx();
        edge_seen = false;
        const uint16_t e0 = rxc_entries;
        GPR.GPR0 = stamped;
        for (uint16_t i = 0; i + 1u < n; ++i) {
            (void)U4::send(0x55u);
        }
        (void)U4::send(0x00u);
        // A fixed span, not a poll: the stamped handler's entry is the
        // measurement, and a poll would read a clock under a mask beside
        // it. 2 ms outlasts the sixteen frames at the slowest loop rate
        // (115200: 1389 us); the entries read after it say whether the
        // burst came in whole.
        delay_us(clock, 2000);
        GPR.GPR0 = plain;
        const uint16_t cap = Stamp::capture();
        const uint16_t entries = static_cast<uint16_t>(rxc_entries - e0);
        const uint16_t bit = static_cast<uint16_t>((bit64() + 32u) / 64u);
        const uint16_t at = n == 1u ? edge_at : last_at;
        const int32_t latency = static_cast<int32_t>(static_cast<int16_t>(at - cap)) - bit;
        print(serial, "bench uart.edge n=", n, " wall=", latency, " busy=0 irq=", entries,
              " isr=0 rate=- wire=", wire_bps(), " x=-", crlf);
        print(serial, "  ", actual_baud(), " baud: bit ", bit, " cycles, the stop bit began at ",
              cap, ", ", n == 1u ? "the edge" : "the last byte", " left the handler at ", at,
              edge_seen ? "" : " (NO EDGE)", crlf);
        drain_rx();
    }
}

}  // namespace du

void tu_uart() {
    using namespace du;
    for (uint16_t i = 0; i < max_size; ++i) {
        mem_src[i] = static_cast<uint8_t>(i * 13u + 7u);
    }
    GPR.GPR0 = plain;
    Stamp::init({.mode = TcbMode::capture, .clock = TcbClock::div1, .event_input = true});
    ChPad::source(EvPin<Pad>{});
    Stamp::capture_on(ChPad{});
    for (const LoopRate& r : loop_rates) {
        loop_at(r);
        tx_lines();
        rx_lines();
        edge_lines();
    }
    Loop::release();
    Stamp::disable();
    ChPad::off();
    bench.verdict("every transmit run left the wire within its bound", tx_timeouts == 0u);
    tx_timeouts = 0;
    drained_verdict();
}

// =============================================================================
// i - the I2C host: i2c.write, i2c.read, i2c.wr, i2c.probe
// =============================================================================
namespace di {

using Host = I2cHost<0, TwiRoute::def>;               // PA2 SDA, PA3 SCL
using Client = I2cClient<0, TwiRoute::def, true>;     // PC2 SDA, PC3 SCL (dual)
using Scl = Pin<'A', 3>;
using ChScl = EventChannel<0>;                        // PORTA pin events: channels 0 and 1
using SclMeter = FrequencyMeter<Tcb<0>>;

constexpr uint8_t client_addr = 0x42;
constexpr uint8_t absent_addr = 0x77;

/// The binding GPR0 selects for the two TWI0 vectors (the file header):
/// bit 7 marks the metered one, so the plain one is the first exit.
constexpr uint8_t plain = 0x00;
constexpr uint8_t metered = 0x81;

volatile bool done = false;
volatile uint8_t cl_tx = 0;            ///< the client's next byte to serve (its index)
volatile uint16_t cl_entries = 0;      ///< client entries, counted in both bindings
volatile uint16_t scl_min = 0xFFFFu;   ///< the shortest SCL period captured
volatile uint8_t scl_caps = 0;

/// The client, served from its own vector: Smart mode, so a received
/// byte is answered by the SDATA read and a served one continues by the
/// SDATA write. The host's closing NACK of a read is RXACK at a DIF
/// with something already served (a live bit: the first DIF of a read
/// still carries the previous tenure's).
[[gnu::always_inline]] inline void serve() {
    const auto s = Client::isr();
    cl_entries = static_cast<uint16_t>(cl_entries + 1u);
    if (s.address_or_stop()) {
        cl_tx = 0;
        Client::respond(TwiAck::ack);
        return;
    }
    if (!s.data()) {
        return;
    }
    if (s.host_reading()) {
        if (cl_tx != 0u && s.nack()) {
            Client::complete();
            return;
        }
        Client::transmit(cl_tx);
        cl_tx = static_cast<uint8_t>(cl_tx + 1u);
        return;
    }
    (void)Client::receive(TwiAck::ack);
}

struct Speed {
    I2cSpeed speed;
    const char* name;
};
constexpr Speed speeds[] = {{I2cSpeed::standard_100k, "100 kHz"},
                            {I2cSpeed::fast_400k, "400 kHz"},
                            {I2cSpeed::fast_plus_1m, "1 MHz (Fm+)"}};
constexpr uint8_t write_lengths[] = {1u, 2u, 16u, 255u};
constexpr uint8_t wr_lengths[] = {1u, 2u, 16u};

/// Both halves up at a speed: the host on the main pair, the client on
/// the dual pair (its own pads in Fm+ too), the client's vector on.
bool bring_up(I2cSpeed s, bool smart) {
    Host::release();
    if (!Host::init(clock, {.speed = s, .smart = smart})) {
        return false;
    }
    return Client::init(clock, {.address = client_addr,
                                .smart = true,
                                .stop_interrupt = false,
                                .data_interrupt = true,
                                .address_interrupt = true,
                                .fm_plus = s == I2cSpeed::fast_plus_1m});
}

/// SCL rising edges in a tenure: nine a frame (eight bits and the
/// acknowledge), one for the repeated START, one for the STOP (the 9N+1
/// docs/avrxt/twi.md counts on this bus).
constexpr uint32_t rises(uint8_t tx, uint8_t rx, bool probe) {
    if (probe) {
        return 10u;
    }
    uint32_t r = 1u;   // the STOP
    if (tx != 0u) {
        r += 9u * (1u + tx);
    }
    if (rx != 0u) {
        r += 9u * (1u + rx) + (tx != 0u ? 1u : 0u);
    }
    return r;
}

/// The SCL period on the wire, in CLK_PER cycles: the shortest period
/// TCB0 captures between rising edges of PA3 over sixteen-byte writes
/// (a stretched period is longer, never shorter); 0 when a write did not
/// complete.
uint16_t measure_period(I2cSpeed s) {
    ChScl::source(EvPin<Scl>{});
    SclMeter::init(clock, ChScl{});
    scl_min = 0xFFFFu;
    scl_caps = 0;
    Host::Request r{};
    r.addr = client_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(mem_src));
    r.tx_len = 16;
    r.reply = {};
    r.speed = s;
    // Each write waited for on the kernel tick, at most 20 ms: seventeen
    // frames of nine bits at 100 kHz are 1.53 ms. The periods are captured
    // in hardware, so the tick's masked read delays nothing measured.
    bool all_done = true;
    for (uint8_t k = 0; k < 4u; ++k) {
        done = false;
        if (!Host::start(r)) {
            all_done = wait_ticks<P>([] { return done; }, ticks_from_ms<P>(20)) && all_done;
        }
    }
    Tcb<0>::enable_capt_interrupt(false);
    Tcb<0>::disable();
    ChScl::off();
    return all_done ? scl_min : 0u;
}

/// One tenure, the best of 8 by wall. Metered, the thread idles until
/// the host vector's completion edge (busy is then the core's); plain,
/// it SPINS on that edge, so the wall ends within a few cycles of it and
/// no stamp runs anywhere (busy = wall: the line the wire sees). Bounded
/// at 100 ms. `ok` is false if any run timed out or ended with another
/// status than `expect`.
BenchSample best_tenure(const Host::Request& r, uint8_t expect, bool spin, bool& ok,
                        uint16_t& entries) {
    BenchSample best{};
    Stopwatch<Ruler> sw;
    ok = true;
    constexpr uint32_t bound = Ruler::hz() / 10u;
    for (uint8_t run = 0; run < 8u; ++run) {
        done = false;
        const uint16_t e0 = cl_entries;
        const BenchCounters c0 = counters();
        sw.start();
        bool finished = Host::start(r);
        if (spin) {
            uint16_t k = 0;
            while (!finished) {
                if (done) {
                    finished = true;
                } else if (++k == 0u && sw.elapsed() >= bound) {
                    break;
                }
            }
        }
        while (!finished) {
            cli();
            if (done) {
                sei();
                finished = true;
                break;
            }
            if (sw.elapsed() >= bound) {
                sei();
                break;
            }
            Idle::idle();
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample smp = bench_sample(wall, c0, counters());
        const uint16_t e = static_cast<uint16_t>(cl_entries - e0);
        ok = ok && finished && Host::status() == expect;
        if (run == 0u || smp.wall < best.wall) {
            best = smp;
            entries = e;
        }
        delay_us(clock, 50);   // the STOP on the wire before the next START
    }
    return best;
}

/// One op in both bindings: the metered line (irq and isr exact, the
/// stamps stretching SCL) and the plain one, `name` with ".bare" (the
/// wire's own wall). n counts the data bytes; the probe's is 0.
bool op(const char* name, const char* bare, I2cSpeed s, uint16_t period, uint8_t addr,
        uint8_t tx, uint8_t rx, bool probe, uint8_t expect) {
    Host::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(mem_src));
    r.tx_len = tx;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(mem_dst));
    r.rx_len = rx;
    r.reply = {};
    r.speed = s;
    const uint32_t wire = rises(tx, rx, probe) * period;
    const uint16_t n = probe ? 0u : static_cast<uint16_t>(tx + rx);
    const uint32_t wire_bps =
        n == 0u ? 0u : static_cast<uint32_t>((static_cast<uint64_t>(n) * Ruler::hz() + wire / 2u) / wire);
    bool all = true;
    for (const uint8_t mode : {metered, plain}) {
        drain();
        const Share h0 = share(twim_meter);
        const Share c0 = share(twis_meter);
        GPR.GPR0 = mode;
        bool ok = false;
        uint16_t entries = 0;
        const BenchSample smp = best_tenure(r, expect, mode == plain, ok, entries);
        GPR.GPR0 = plain;
        const Share h1 = share(twim_meter);
        const Share c1 = share(twis_meter);
        bench_line(serial, mode == plain ? bare : name, n, smp, Ruler::hz(), wire_bps);
        print(serial, "  wire ", wire, " cycles (", rises(tx, rx, probe), " SCL rises x ",
              period, "): above the wire ", static_cast<int32_t>(smp.wall - wire),
              ", client entries ", entries);
        if (mode == metered) {
            // the share counters span all 8 runs: per run is /8
            print(serial, "; per run host irq=", (h1.irq - h0.irq + 4u) / 8u, " isr=",
                  (h1.cycles - h0.cycles + 4u) / 8u, ", client irq=", (c1.irq - c0.irq + 4u) / 8u,
                  " isr=", (c1.cycles - c0.cycles + 4u) / 8u);
        }
        print(serial, ok ? "" : " - STATUS OR COMPLETION WRONG", crlf);
        all = all && ok;
    }
    return all;
}

bool rx_pattern_ok(uint8_t rx) {
    for (uint8_t k = 0; k < rx; ++k) {
        if (mem_dst[k] != k) {
            return false;
        }
    }
    return true;
}

}  // namespace di

void ti_i2c() {
    using namespace di;
    for (uint16_t i = 0; i < 256u; ++i) {
        mem_src[i] = static_cast<uint8_t>(i * 7u + 3u);
    }
    GPR.GPR0 = plain;
    bool all = true;
    for (const Speed& sp : speeds) {
        if (!bring_up(sp.speed, false)) {
            print(serial, "  ", sp.name, ": the host or the client did not come up", crlf);
            all = false;
            continue;
        }
        const uint16_t period = measure_period(sp.speed);
        if (period == 0u) {
            print(serial, "  ", sp.name, ": a write to the client did not complete within 20 ms: "
                  "the SCL period was not measured", crlf);
            all = false;
            continue;
        }
        print(serial, "-- ", sp.name, ": MBAUD=", Host::baud(), ", SCL period ", period,
              " cycles measured (register floor ", twi_period_ticks(SysClock::hz, Host::baud(), 0),
              "), ", SysClock::hz / period, " Hz", crlf);
        for (const uint8_t n : write_lengths) {
            all = op("i2c.write", "i2c.write.bare", sp.speed, period, client_addr, n, 0, false,
                     i2c_ok) && all;
        }
        for (const bool smart : {false, true}) {
            if (!bring_up(sp.speed, smart)) {
                all = false;
                continue;
            }
            for (const uint8_t n : write_lengths) {
                all = op(smart ? "i2c.read.smart" : "i2c.read",
                         smart ? "i2c.read.smart.bare" : "i2c.read.bare", sp.speed, period,
                         client_addr, 0, n, false, i2c_ok) && all;
                all = rx_pattern_ok(n) && all;
            }
            for (const uint8_t n : wr_lengths) {
                all = op(smart ? "i2c.wr.smart" : "i2c.wr", smart ? "i2c.wr.smart.bare" : "i2c.wr.bare",
                         sp.speed, period, client_addr, 1, n, false, i2c_ok) && all;
                all = rx_pattern_ok(n) && all;
            }
        }
        (void)bring_up(sp.speed, false);
        all = op("i2c.probe", "i2c.probe.bare", sp.speed, period, client_addr, 0, 0, true,
                 i2c_ok) && all;
        all = op("i2c.probe.nack", "i2c.probe.nack.bare", sp.speed, period, absent_addr, 0, 0,
                 true, i2c_nack_addr) && all;
        // A READ to nobody: its address NACK is i2c_nack_addr as a write's is.
        const bool read_nack = op("i2c.read.nack", "i2c.read.nack.bare", sp.speed, period,
                                  absent_addr, 0, 1, true, i2c_nack_addr);
        print(serial, "  a read addressed to nobody answers i2c_nack_addr: ",
              read_nack ? "yes" : "NO", crlf);
        all = read_nack && all;
    }
    Host::release();
    GPR.GPR0 = plain;
    bench.verdict("every tenure completed with its status, every read byte-exact", all);
    drained_verdict();
}

bool xtal = false;

void banner() {
    std::string_view board = board_id();
    if (board.empty()) {
        board = "?";
    }
    print(serial, crlf, "bench_avr - the benchmark skeleton (util/bench.hpp), board ", board,
          ", clk=", xtal ? (has_xoschf ? "XTAL " : "EXTCLK ") : "OSCHF ", SysClock::hz,
          " Hz, console USART2 ALT1 ", console_baud,
          " 8N1, ruler TCB1+TCB2 cascade at CLK_PER", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
ISR(USART2_RXC_vect) {
    rxc_meter.enter();
    (void)Serial::rxc();
    rxc_meter.leave();
}
ISR(USART2_DRE_vect) {
    dre_meter.enter();
    Serial::dre();
    dre_meter.leave();
}
ISR(RTC_PIT_vect) {
    tick_meter.enter();
    brio::Ticker::pit();
    tick_meter.leave();
}
// Letter u's USART4 bindings (the file header): three handlers compiled
// whole, the vector a naked jump on GPR0 - SBIC tests an I/O bit without
// touching SREG, so the dispatch needs no prologue of its own.
#pragma GCC diagnostic push
#if !defined(__clang__)   // the language server's parser knows no such group
#pragma GCC diagnostic ignored "-Wmisspelled-isr"
#endif
extern "C" {
[[gnu::signal, gnu::used]] void bench_u4_rxc_metered() {
    u4_meter.enter();
    (void)du::Loop::rxc();
    u4_meter.leave();
}
[[gnu::signal, gnu::used]] void bench_u4_rxc_stamped() {
    const bool edge = du::Loop::rxc();
    const uint16_t t = du::Stamp::count();
    if (edge) {
        du::edge_at = t;
        du::edge_seen = true;
    }
    du::last_at = t;
    du::rxc_entries = static_cast<uint16_t>(du::rxc_entries + 1u);
}
[[gnu::signal, gnu::used]] void bench_u4_rxc_counted() {
    du::rxc_entries = static_cast<uint16_t>(du::rxc_entries + 1u);
    (void)du::Loop::rxc();
}
[[gnu::signal, gnu::used]] void bench_u4_rxc_plain() { (void)du::Loop::rxc(); }
[[gnu::signal, gnu::used]] void bench_u4_dre_plain() { du::Loop::dre(); }
[[gnu::signal, gnu::used]] void bench_u4_dre_metered() {
    u4_meter.enter();
    du::Loop::dre();
    u4_meter.leave();
}
[[gnu::signal, gnu::used]] void bench_u4_dre_counted() {
    du::dre_entries = static_cast<uint16_t>(du::dre_entries + 1u);
    du::Loop::dre();
}
}
#pragma GCC diagnostic pop
#if defined(USART4)
#define BENCH_LOOP_RXC_vect USART4_RXC_vect
#define BENCH_LOOP_DRE_vect USART4_DRE_vect
#else
#define BENCH_LOOP_RXC_vect USART1_RXC_vect
#define BENCH_LOOP_DRE_vect USART1_DRE_vect
#endif
ISR(BENCH_LOOP_RXC_vect, ISR_NAKED) {
    asm volatile("sbis %[gpr], 7\n\t"
                 "jmp bench_u4_rxc_plain\n\t"
                 "sbic %[gpr], 0\n\t"
                 "jmp bench_u4_rxc_metered\n\t"
                 "sbic %[gpr], 1\n\t"
                 "jmp bench_u4_rxc_stamped\n\t"
                 "jmp bench_u4_rxc_counted\n\t" ::[gpr] "I"(_SFR_IO_ADDR(GPR_GPR0)));
}
ISR(BENCH_LOOP_DRE_vect, ISR_NAKED) {
    asm volatile("sbis %[gpr], 7\n\t"
                 "jmp bench_u4_dre_plain\n\t"
                 "sbic %[gpr], 0\n\t"
                 "jmp bench_u4_dre_metered\n\t"
                 "jmp bench_u4_dre_counted\n\t" ::[gpr] "I"(_SFR_IO_ADDR(GPR_GPR0)));
}
// Letter i's TWI0 bindings, the same naked dispatch on GPR0's bit 7:
// plain (the driver's body alone, the line the wire sees) or metered.
#pragma GCC diagnostic push
#if !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmisspelled-isr"
#endif
extern "C" {
[[gnu::signal, gnu::used]] void bench_twim_plain() {
    if (di::Host::isr()) {
        di::done = true;
    }
}
[[gnu::signal, gnu::used]] void bench_twim_metered() {
    twim_meter.enter();
    if (di::Host::isr()) {
        di::done = true;
    }
    twim_meter.leave();
}
[[gnu::signal, gnu::used]] void bench_twis_plain() { di::serve(); }
[[gnu::signal, gnu::used]] void bench_twis_metered() {
    twis_meter.enter();
    di::serve();
    twis_meter.leave();
}
}
#pragma GCC diagnostic pop
ISR(TWI0_TWIM_vect, ISR_NAKED) {
    asm volatile("sbis %[gpr], 7\n\t"
                 "jmp bench_twim_plain\n\t"
                 "jmp bench_twim_metered\n\t" ::[gpr] "I"(_SFR_IO_ADDR(GPR_GPR0)));
}
ISR(TWI0_TWIS_vect, ISR_NAKED) {
    asm volatile("sbis %[gpr], 7\n\t"
                 "jmp bench_twis_plain\n\t"
                 "jmp bench_twis_metered\n\t" ::[gpr] "I"(_SFR_IO_ADDR(GPR_GPR0)));
}
// TCB0 as letter i's SCL period meter: the shortest capture wins.
ISR(TCB0_INT_vect) {
    const uint16_t t = di::SclMeter::period_ticks();
    di::scl_caps = static_cast<uint8_t>(di::scl_caps + 1u);
    if (di::scl_caps > 2u && t < di::scl_min) {
        di::scl_min = t;
    }
}

int main() {
    xtal = SysClock::init();
    Serial::init(clock, console_baud);
    brio::Ticker::init();
    Watch::init(brio::TcbClock::div1, ChCarry{}, ChSnap{});
    Watch::reset();
    sei();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset, 1/16/256/4096 bytes", tm_memory);
    bench.letter('p', "a print of 1/16/256/4096 bytes through the console", tp_print);
    bench.letter('t', "the tick's floor: one second of idle", tt_tick);
    bench.letter('e', "the SPI host: spi.poll, spi.poll.tx, spi.req", te_spi);
    bench.letter('u', "the UART transport on USART4's loop: uart.tx, uart.rx, uart.edge", tu_uart);
    bench.letter('i', "the I2C host on TWI0's dual loop: i2c.write, i2c.read, i2c.wr, i2c.probe",
                 ti_i2c);

    banner();
    bench.prompt();

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
