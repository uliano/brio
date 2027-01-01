// bench_vx03 - the benchmark skeleton on the CH32V203 and the CH32V303
// (QingKe V4B and V4F, RV32IMAC and RV32IMAFC): the instrument's
// self-check and cost, the runtime's copy and fill against the core's
// floor, a print through the console transport against the wire, the
// tick's floor, and the DMA engines - one line per operation and size, in
// util/bench.hpp's grammar (docs/design/benchmark.md).
//
// NOT A TEST. TestBench frames it (the menu, the ALL: line bin/brio
// waits for); every letter ends with one verdict "ran", and letter r's
// two verdicts on the ruler are the only ones that judge anything. A
// letter whose premise the part or the desk does not give - u without the
// crossed pair, i without the far end - ends with a SKIP instead.
//
// THE BOARD AND THE RATES. The WeAct CH32V203C8T6 core board at 144 MHz
// (the HSI times eighteen through the PLL), the rate test_vx03_platform
// runs at. The console is USART1 on PA9/PA10 through the WCH-Link at
// 115200 8N1 (BRR = 1250 on the 144 MHz of PB2: the rate is exact), the
// interrupt-driven transport with no DMA engine, bound as that suite
// binds it. The same source builds for the CH32V203C6 (the 32 KB tier's
// link guard) and for the CH32V303CB and VC, whose V4F runs it under the
// ilp32f ABI with the console wired the same way on their boards.
//
// ON THE 32 KB TIER the app is three images (the groups line below): the
// skeleton's four letters in one, the engines in the second and the SPI
// host in the third. ON THE CH32V203C8 the whole is within a few hundred bytes of the
// part's 60 KB, so it is two images there too (the groups.v203c8 line):
// the skeleton with the engines, the SPI host and the serial transport,
// then the I2C host - two letters that could share no image anyway (the
// groups line's comment). Whole on the CH32V303, where letter u declines.
//
// NO KERNEL. The suite's shape: a prompt loop over the console, which
// here sleeps through BenchIdle<P, Ruler>::idle() when no byte is
// pending, as the kernel's loop would. That adapter is the platform every
// type below names, the transport's rings included. No bus master but
// the core works here, so the platform's idle() takes its sleep on every
// turn (ch32vx03/bus_activity.hpp).
//
// THE RULER. Ticker::cycles() on the STK (ch32vx03/ticker.hpp): the tick
// count and the counter's position in its period composed by
// util/cycle_count.hpp, in HCLK cycles (STCLK = 1) - so hz() is the
// clock's 144 MHz. A read is a CMPLR load, two loads each of the tick
// count and of SR, a CNTL load, a multiply and an add, retried when the
// pieces straddle the handler. Ruler::now() is always_inline and
// flatten, so the whole read is spelled inline wherever a stamp or a
// Stopwatch takes one, the vectors included: no call on the hot path.
//
// THE METERS. One IsrMeter a vector, enter() the handler's first
// statement and leave() its last, the body between them as the suite
// binds it - two for letters r, m, p and t:
//   systick_handler  the tick. Its meter reads the STK's POSITION alone
//                    (TickRuler: CNTL, one load). Ticker::cycles() would
//                    be right here too - CNTIF stands from the restart
//                    until tick() clears it, so the composition counts
//                    the period the handler has not counted yet - and the
//                    position is merely the cheaper read, taken because
//                    letter t measures the floor this vector makes: a
//                    pair of full reads would be most of what it
//                    measures. Two reads of one period are exact, and the
//                    handler runs right after the restart, a whole
//                    period away from the next.
//   usart1_handler   USART1's ISR body, on the full Ruler: this handler
//                    may straddle a restart, where the position alone
//                    would go back by a period.
// and letter d's four, each on the full Ruler: dma1_channel4_handler (the
// copy engine), dma1_channel5_handler (TIM1's update, the paced block),
// dma1_channel2_handler and dma1_channel3_handler (SPI1's receive and
// transmit engines - the second armed for a transfer error alone; SPI1's
// own vector, spi1_handler, carries the host's error line, a frame the
// engines lost, and no block here raises it). SPI1's
// pads are SCK PA5, MISO PA6 and MOSI PA7 - its NSS pad PA4 is left alone,
// the host framing nothing with it. On the WeAct boards (the CH32V203C8T6's,
// the CH32V303CBT6's) MOSI and MISO share a node through PA8 (the SPI
// suite's loopback strap, PA8 never driven here), so MISO reads MOSI's own
// frames; on the CH32V303 evaluation board PA6 carries the jumper to PA1,
// an input nothing here drives.
// The hardware prologue's entry and exit (16 and 25 HCLK cycles with HPE,
// docs/ch32vx03/platform.md) lie outside the stamps.
//
// What each letter prints:
//
//   r  THE RULER'S SELF-CHECK. delay_us(clock, 999) - the longest wait
//      this family serves, one tick period and above being refused
//      (ch32vx03/delay.hpp) - read on the ruler from the middle of a
//      period: at least the 143856 cycles due, and late by what
//      delay_us(clock, 1) is late to within one turn of its spin (the
//      bound derived beside the verdict).
//      Then the instrument's cost, five lines with n=0 and wire=0; in
//      the four averaged ones EVERY FIELD IS THE RUN'S TOTAL DIVIDED BY
//      ITS UNITS, and the note line before each states the units and the
//      run's interrupts:
//        ruler       one Ruler::now(): 1000 reads in ten batches of 100,
//                    each batch started on a fresh tick so that no
//                    interrupt lands in it; a batch's Stopwatch adds one
//                    read per hundred
//        stopwatch   an empty Stopwatch - start() then elapsed(), nothing
//                    between - the best of 8: not averaged, because it is
//                    exactly what every Stopwatch line of m, p and t holds
//                    of the instrument
//        stamp       one enter()+leave() pair with nothing between, on a
//                    Ruler meter bound to no vector: 1000 pairs, batched
//                    the same - what the USART vector's stamps add
//        stamp.tick  the same on a TickRuler meter: what the tick
//                    vector's stamps add
//        window      one BenchIdle::idle() turn with nothing pending but
//                    the tick, over the turns of 100 ms. wall is the turn
//                    and busy HOLDS THE TICK HANDLER, added back because it
//                    ran inside the window, beside the loop's own
//                    turnaround; isr is the handler alone, so busy - isr
//                    is what a turn costs besides it. A tick makes ONE
//                    turn: the platform's idle() consumes the event its
//                    wake left standing (ch32vx03/platform.hpp), so wall
//                    is a tick period, and the note line's two counts say
//                    so
//   m  memcpy and memset of the runtime (rt/rt.cpp), each the best of 8
//      runs on a Stopwatch, at 1, 16, 256 and 4096 bytes between two
//      static word-aligned buffers (the runtime's word path). Nothing
//      idles and nothing is expected to interrupt: busy is wall, and irq
//      and isr are whatever the tick took in the best run. At 1 and 16
//      bytes a line is mostly the call and the stopwatch, not the copy:
//      x is large there by construction.
//      Then the copy at 60 bytes (a printed line's run) and across
//      alignments - memcpy.d1s0, memcpy.d0s1 and memcpy.d1s2, the
//      destination and the source that many bytes past a word - at every
//      size and at 60, against the same floor; then strlen and memchr (the
//      NUL within 64 bytes, as print() asks, or within n + 1 past that)
//      over strings of 15, 50 and 4096 bytes starting on a word and one
//      past it (strlen.s1, memchr.s1), against a load a word, 4 bytes a
//      cycle.
//      Last, write_bulk()'s copy choice: the transport's byte loop against
//      memcpy over 1 to 128 bytes, both ends aligned and the destination
//      one past a word, cycles a copy (the crossover the USART takes).
//   p  print(serial, s) of a static string of 1, 16, 256 and 4096 bytes
//      (62 letters and a CR LF to a line of 64), then the DRAIN: the
//      transport's own tx_idle(), which on this family is the ring empty
//      AND the resource's TC flag (the last frame out of the shifter) in
//      one verb (ch32vx03/usart.hpp). The counters are read before the
//      print and after the drain. The print spins on a full ring, so busy
//      is close to wall; irq and isr are the transport's per-byte shape -
//      one TXE interrupt per byte, one more that disarms TXEIE - and the
//      ticks. The transmitter starts a frame on the edge of its own
//      free-running bit clock (measured on the CH32V203C8T6: up to one
//      bit between the first DATAR store and the shifter's load, then
//      exactly ten bits to TC), and a print begun just after a drain,
//      which ends on such an edge, waits nearly the whole bit: every line
//      carries about one bit time above the wire, whatever its length.
//   t  THE TICK'S FLOOR: one second of BenchIdle::idle() turns with
//      nothing to do (this loop, not the kernel's), counters before and
//      after: wall = the second in cycles, irq = the ticks, isr = the tick
//      handler's cycles, busy = the floor.
//   d  THE DMA ENGINES (ch32vx03/dma.hpp), four operations, each the best
//      of 4 from a fresh tick, the counters those of the four DMA vectors
//      and SPI1's (not the tick's). NOTHING IDLES IN THIS LETTER: a running
//      channel keeps the core awake on this family (bus_activity.hpp), so
//      the core spins on the completion and busy is wall by construction;
//      what the operation costs the CPU is the launch and the isr, printed
//      on the note line before each bench line.
//        copy, fill  DmaCopyEngine on DMA1's channel 4, 16, 256 and 4096
//                    bytes handed over as words, from start() to the
//                    completion's interrupt; the note line gives the
//                    launch alone (copy() called to copy() returned - at
//                    16 bytes the block completes inside it, so the
//                    completion's handler is in it too) and the fixed
//                    cost: wall less the DMA's own time, measured as the
//                    difference of the two larger sizes over their words.
//                    Then the data judged, and a word copy, a byte copy and
//                    a half-word fill back to back judged byte for byte -
//                    each block starting with a width the last had not.
//        paced       256 words from a table into ONE cell on TIM1's update
//                    request (DMA1's channel 5), one every 1440 cycles
//                    (100 kHz), the completion's interrupt the edge; then
//                    the same run WATCHED under the mask, the core stamping
//                    each fall of the count on the STK's position (one
//                    load) - the spread of the intervals is the jitter as
//                    the core sees it, the watching loop's own turn
//                    included.
//        spi.dma     SPI1's host on its two engines, a write of 16 and 256
//                    frames of 8 and of 16 bits at SCK /4 (36 MHz) and /16
//                    (9 MHz), MISO not judged - the WeAct boards' loopback
//                    node carries MOSI back - so the time is the wire's and
//                    the received data is not
//                    judged here (test_vx03_spi's letters c and d judge it
//                    on the strap and against the peer; the transmitted is,
//                    below). Each point warmed by a ONE-frame
//                    request first. The note line: the launch (start()
//                    called to start() returned) and the fixed cost, wall
//                    less the frames' own wire time.
//      Then the TRANSMIT DATA JUDGED WITH NO WIRE: 256 frames of 8 and of
//      16 bits sent with SPI1's CRC unit on, its TCRCR - the CRC of every
//      frame the shift register sent - against a bitwise loop over the
//      same buffer: the beat and the byte order inside a 16-bit frame are
//      what that judges. The last line: the bus masters still counted
//      after the SPI requests - zero when every engine stopped its channel.
//   e  THE SPI HOST ABOVE THE WIRE (ch32vx03/spi.hpp's SpiHost with NO
//      engines, on SPI1's same pads, MISO floating; the counters are
//      SPI1's two DMA vectors', which a polled request never enters, each
//      run from a fresh tick), in two SHAPES the host tells apart - a
//      WRITE (no in buffer: the display's pixel path, every command phase)
//      and a RECEIVE (an in buffer) - and two widths:
//        spi.poll       a POLLED WRITE of 16 and 256 8-bit frames at SCK /4
//                       (36 MHz) and /16 (9 MHz): wall against the frames'
//                       wire time, the note line giving the fixed cost
//                       (wall less the wire) and the cycles a frame; the
//                       overrun flag read after every run. Nothing
//                       interrupts but the tick: busy is wall.
//        spi.poll16     the same in 16-bit frames
//        spi.poll.rx    the polled RECEIVE, 8-bit, the frames landing in
//        spi.poll16.rx  a buffer; and in 16-bit frames
//        spi.req        THE PRICE OF A DCS COMMAND: a polled request of 1, 3
//                       and 16 bytes (cmd_len 1, len 0, 2 and 15 - the D/C
//                       scripted low then high, no in buffer) at /16, the
//                       select on PB0 and the D/C on PB1 - on the WeAct
//                       boards strapped to USART2's two pads, inputs here,
//                       and on the CH32V303VC the pair's serial wires to
//                       the far board, which runs its dark console
//                       meanwhile (it must not drive them); the note line: wall less the
//                       wire's cycles = the fixed cost of the round, the
//                       best of 4.
//        spi.frame      THE RECEIVE LOOP'S FRAME AGAINST THE WIRE, the table
//                       the driver's document quotes: /2 to /256, 8 and 16
//                       bits, all four modes, on SPI1 (PB2 = HCLK) and on SPI2
//                       (PB1 = HCLK / 2) where the part has it, SCK and MOSI
//                       at the medium slew class, MISO not judged. The wall
//                       of 16 and of 256 frames, the frame their difference
//                       over 240, the least of five runs, the table
//                       MEASURED FIRST WITH INTERRUPTS MASKED AND PRINTED
//                       AFTER, in two passes of two modes each (one pass's
//                       table fits a 10 KB part): no handler in the figure,
//                       a polled request
//                       needing no vector. The ruler is the STK's position
//                       with its restart off for the table, because a wall at
//                       the slow codes outlasts the tick's period; the tick
//                       is put back after it.
//        spi.rxne       WHERE RXNE RISES against the frame's end, on the
//                       resource in the same masked window: one frame at
//                       /256 on SPI1, all four modes, STATR polled from the
//                       write, the distance to RXNE and to BSY falling.
//        spi.ahead      WHAT THE TRANSMIT BUFFER'S WRITE-AHEAD DOES TO A
//                       RECEIVE, the silicon on the RESOURCE, no host: the
//                       vendor's two-frames-in-flight loop (the EVT's
//                       2Lines_FullDuplex shape - the transmit buffer kept
//                       full on TXE, the receive buffer drained on RXNE) at
//                       every BR code and both widths, 1024 frames a run,
//                       eight runs a point, each run under a console print
//                       in flight (the USART's interrupts, some 200 cycles a
//                       trip in this image with the stamps) and the tick:
//                       the runs whose OVR stood afterwards, or that came up
//                       a frame short, are counted. The host's receive loop
//                       declines the write-ahead; this is the figure it
//                       declines it on.
//        spi.live       the HOST under the same load: both shapes of the
//                       polled loop, every code and width, 1024 frames a
//                       run, eight runs: the overruns and the statuses
//                       other than spi_ok counted (a write leaves the answers
//                       unread and finishes; a receive must never see one).
//        spi2.ahead,    THE SAME ORACLE AND THE SAME HOST ON SPI2, a PB1
//        spi2.live      instance (72 MHz at 144 of HCLK): SCK PB13 and MOSI
//                       PB15 driven - on the CH32V203C8T6 board the desk
//                       pair's SPI wires, the far board dark on its console;
//                       on the CH32V303VCT6's the jumpers to SPI3's default
//                       column - MISO floating: a frame in core cycles follows
//                       the bus's share.
//
//   i  (by name only: it needs the far board, and fails on "no peer
//      answered" without it) THE I2C HOST ABOVE THE WIRE against a second
//      chip (the 32 KB tier's images leave it out, as they leave u): I2C1
//      the host on PB6/PB7,
//      the target the far board's - a board running `twi_peer` on the
//      same two wires, its pull-ups the wire's - commanded in band over
//      twi_link.hpp to SERVE at its device address 0x2C for the run, a
//      byte of 0x5A for every byte asked (pattern_fixed); polled by its
//      own core, it stretches what that core's loop takes. A far end that
//      does not answer the command declines the letter by name. AT 120 MHz,
//      NOT 144: CTLR2.FREQ cannot state the 72 MHz PB1 reaches at 144
//      (RM 19.12.2), and 120 is the fastest HCLK whose PB1 it takes - the
//      letter moves the core there, the console and the tick with it, and
//      back at its end, every cycle it prints a 120 MHz one. Through the
//      engineless host (the pump) and the host with DMA1 channels 6 and 7
//      (the engines, every request naming I2cEngine::dma), ISR-style, the
//      thread idling until the completion, each line the best of 8 at 100
//      and 400 kHz (DUTY 2):
//        i2c.write      1, 2, 16 and 255 bytes (and 3, last)
//        i2c.read       1, 2, 16 and 255 bytes, checked against the pattern
//        i2c.wr         one byte written, a repeated START, 1, 2 and 16 read
//        i2c.probe      the address alone, 0x3A (ACK) and 0x42 (NACK)
//      irq and isr are the host's vectors' alone (I2C1's two, the two
//      channels), and so is busy, the target being another chip. With an
//      engine running the core may not sleep (this family's
//      bus matrix serves the core alone in a sleep): busy then reads the
//      idle loop's spin. THE WIRE is the tenure's own time at the SCL
//      period MEASURED on the pad: TIM4's channel 1 is SCL's pad PB6, and
//      in external clock mode 1 its count is SCL's rising edges, read
//      twice inside a 255-byte read over 240 bytes. A START and each
//      repeated START count a period, the address and each byte nine; the
//      STOP is not counted (the engine completes when it REQUESTS it). The
//      line after each says wall minus that wire - THE FIXED COST - and
//      what start() took on a quiet bus. Then, per speed:
//        per byte       the pump's handler cycles and entries per byte
//        a half         the core's handler cycles for a written and a read
//                       half: the pump's fixed F and per-byte b, the
//                       engines' E, and the length from which E <= F + b n
//        i2c.stop       start() called the moment a write, a read and a
//                       register read completed, as an arbiter's dispatch
//                       calls the next tenure: the last STOP's drain
//        the timeline   a write of one byte and a register read of two,
//                       every entry of the host's vectors (H, E) stamped
//                       from the start() call with STAR1 as it found it -
//                       where the fixed cost goes
//      and the longest single entry of each host vector, watched in a
//      pass of its own - the event vector's for each operation, and whose
//      it is. FIRST, at the letter's rate, THE PRICE OF EACH
//      CLASS OF INSTRUCTION the pump's path is made of, a loop of 1024
//      turns the best of four: a load and a store of SRAM, of PB2 and of
//      PB1, a load of the STK's count, an add and a multiply on an SRAM
//      word, eight loads back to back of SRAM, the STK and PB1, a turn of
//      32-bit instructions aligned and straddling a word, and a forward
//      branch taken and not, and taken to an aligned and to a straddling
//      32-bit instruction - what tells the two dies' handlers apart.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// On the CH32V203C8 letters u and i sit in different images: USART2's
// engines and I2C1's ride DMA1's channels 6 and 7 both, and a channel has
// one owner in an image (docs/design/dma.md, "The ownership rule").
// build: groups = rmpt,d,e
// build: groups.v203c8 = rmptdeu,i
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <cstddef>
#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/i2c.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/spi.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/borrowed.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// Letter i's far end speaks the TWI suites' protocol: shared, not copied.
#include "../../../avrxt/src/apps/twi_link.hpp"
// The desk pair's links as the part's facts place them (letter u's crossed
// pair is retired where it would land on the SPI link).
#include "vx03_pair.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 144'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

/// The STK's cycle count as the bench's ruler. flatten pulls the ticker's
/// read into this function and always_inline pulls this function into
/// every stamp: a vector carries the read itself, not a call to it.
struct Ruler {
    [[gnu::always_inline, gnu::flatten]] static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The STK's position in its period: the tick vector's ruler (the header
/// says why). Exact between two reads of one period.
struct TickRuler {
    [[gnu::always_inline, gnu::flatten]] static uint32_t now() { return stk()->CNTL; }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<TickRuler>);

/// The ruler of the time-outs (util/test_wait.hpp): the same count, read
/// through one out-of-line function. A time-out needs no precision, and
/// Ruler's forced inlining would spell the whole read twice into every
/// wait the compiler forms.
struct WaitRuler {
    [[gnu::noinline]] static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

using Plat = BenchIdle<Ch32vx03Platform<>, Ruler>;
using Meter = IsrMeter<Ruler, Plat>;
using TickMeter = IsrMeter<TickRuler, Plat>;

using Serial = Uart<1, Plat>;   // USART1 on PA9/PA10, rings 64/64
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;

TestBench<Serial> bench;

TickMeter tick_meter;          // the STK's vector
Meter usart_meter;             // USART1's vector
Meter probe_meter;             // bound to nothing: letter r's stamp line
TickMeter probe_tick_meter;    // bound to nothing: letter r's stamp.tick line

/// The counters of the bound meters and the idle adapter. Read
/// quiescent, before an operation starts and after it has completed;
/// this core moves an aligned word in one access (atomic_width 4), so no
/// guard is wanted.
BenchCounters counters() { return bench_counters<Plat>(tick_meter, usart_meter); }

/// The console silent: the transport's own verb, the ring empty and the
/// last frame out of the shifter (TC) in one, bounded. The answer is not
/// acted on: every line's counters hold USART1's vector, so a console
/// still talking inside a measurement shows in that line's irq.
void console_drain() {
    (void)brio::console_drain<WaitRuler, Serial>();   // a wedged console shows as missing lines
}

/// Spin to the start of a tick period: a whole millisecond of quiet
/// follows, in which no interrupt is pending.
void fresh_tick() {
    const uint32_t t = Ticker::ticks();
    while (Ticker::ticks() == t) {
    }
}

/// Every field over `units`: letter r's averaged lines.
BenchSample per_unit(const BenchSample& s, uint32_t units) {
    return {s.wall / units, s.busy / units, s.irq / units, s.isr / units};
}

BenchSample add(const BenchSample& a, const BenchSample& b) {
    return {a.wall + b.wall, a.busy + b.busy, a.irq + b.irq, a.isr + b.isr};
}

// ---------------------------------------------------------------------------
// The strings letter p prints: 62 letters and a CR LF to a line of 64,
// NUL-terminated, word-aligned.
// ---------------------------------------------------------------------------
template <uint16_t N>
struct Filler {
    alignas(4) char text[N + 1u];
};

template <uint16_t N>
constexpr Filler<N> make_filler() {
    Filler<N> f{};
    for (uint16_t i = 0; i < N; ++i) {
        const uint16_t col = static_cast<uint16_t>(i % 64u);
        f.text[i] = col == 62u ? '\r' : col == 63u ? '\n' : static_cast<char>('a' + col % 26u);
    }
    f.text[N] = '\0';
    return f;
}

template <uint16_t N>
constexpr Filler<N> filler = make_filler<N>();

// ---------------------------------------------------------------------------
// r - the ruler's self-check and the instrument's cost
// ---------------------------------------------------------------------------
volatile uint32_t ruler_sink = 0;

/// `n` ruler reads spelled out, each stored so that none is dropped.
template <uint8_t n>
[[gnu::always_inline]] inline void ruler_reads() {
    if constexpr (n > 0u) {
        ruler_sink = Ruler::now();
        ruler_reads<n - 1u>();
    }
}

/// `n` stamp pairs with nothing between, as a vector would take them:
/// the barrier keeps the compiler from folding one pair's stores into
/// the next.
template <uint8_t n, typename M>
[[gnu::always_inline]] inline void stamp_pairs(M& meter) {
    if constexpr (n > 0u) {
        meter.enter();
        meter.leave();
        __asm__ volatile("" ::: "memory");
        stamp_pairs<n - 1u>(meter);
    }
}

/// Ten batches of 100 units, each from a fresh tick: the run's total.
template <typename Unit>
BenchSample quiet_batches(Unit ten_units) {
    BenchSample total{0, 0, 0, 0};
    for (uint8_t batch = 0; batch < 10u; ++batch) {
        fresh_tick();
        const BenchCounters before = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        for (uint8_t i = 0; i < 10u; ++i) {
            ten_units();
        }
        const uint32_t wall = sw.elapsed();
        total = add(total, bench_sample(wall, before, counters()));
    }
    return total;
}

/// Spin to the middle of a tick period: a fresh tick, then the STK's
/// position past half its period - so a wait shorter than a period that
/// starts here ends at least a quarter period away from the next tick.
void mid_period() {
    fresh_tick();
    const uint32_t half = (stk()->CMPLR + 1u) / 2u;
    // Not acted on: the ruler of the wait is this same counter, so a counter
    // that did not run would have hung fresh_tick() first.
    (void)wait_until<WaitRuler>([half] { return stk()->CNTL >= half; }, 1'000u);
}

/// One delay_us() of `us` timed on the ruler from the middle of a period,
/// with the counters around it. Out of line, so that every wait it times
/// runs the one same fixed path around the spin.
struct TimedWait {
    bool served;
    uint32_t took;
    BenchSample d;
};
[[gnu::noinline]] TimedWait timed_wait(uint32_t us) {
    console_drain();
    mid_period();
    const BenchCounters b = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    const bool served = delay_us(clock, us);
    const uint32_t took = sw.elapsed();
    return {served, took, bench_sample(took, b, counters())};
}

void tr_ruler() {
    constexpr uint32_t asked_us = 999;
    constexpr uint32_t due = asked_us * (Ruler::hz() / 1'000'000u);
    constexpr uint32_t short_us = 1;
    constexpr uint32_t short_due = short_us * (Ruler::hz() / 1'000'000u);

    // THE BOUND, from delay_us's own arithmetic (qingke/delay.hpp): the
    // factor is 144 cycles a microsecond exactly at 144 MHz, the spin sums
    // the counter's real deltas - so a handler run inside the wait counts
    // toward it - and it leaves at its first counter read at or past the
    // due cycles, at most one turn of its loop after them. So every wait is
    // late by one fixed path (the stopwatch's reads, the call, the gates,
    // the return) plus zero to one turn, and a handler lengthens a wait
    // only when it covers that last turn. Both waits start at mid-period
    // and last under a period, so each ends at least a quarter period
    // (36000 cycles) from a tick, and the console is drained: nothing else
    // is armed. The 999 us wait is therefore exactly as late as the 1 us
    // one, to within one turn either way. THE TURN, counted in the release
    // listing (delay_us's loop on both series' builds): seven instructions,
    // two taken transfers and one load of the STK - at most 7 + 2 x 3 + 13
    // = 26 cycles (docs/ch32vx03/platform.md: one cycle an instruction in
    // a loop, a taken transfer one to three more; a load of the STK at most
    // all the cycles a whole Ruler::now() spends over its 18 instructions,
    // five loads and a multiply among them - its "ruler" line below, 31 on
    // the CH32V203C8T6 and 23 on the CH32V303CBT6, so 13 at most).
    constexpr uint32_t turn_max = 7u + 2u * 3u + 13u;
    const TimedWait w1 = timed_wait(short_us);
    const TimedWait w = timed_wait(asked_us);
    const uint32_t late1 = w1.took - short_due;
    const uint32_t late = w.took - due;
    print(serial, "  delay_us(clock, ", asked_us, ") ", w.served ? "served" : "REFUSED", ": ",
          w.took, " cycles on the ruler, ", due, " due, ", w.d.irq, " interrupts in it", crlf);
    print(serial, "  delay_us(clock, ", short_us, ") ", w1.served ? "served" : "REFUSED", ": ",
          w1.took, " cycles, ", short_due, " due: the fixed path is ", late1, " cycles late, the ",
          asked_us, " us wait ", late, crlf);
    bench.verdict("999 us on the ruler is at least the due cycles (at least, never early)",
                  w.served && w.took >= due);
    bench.verdict("and late by the 1 us wait's fixed path to within one turn of the spin (26 "
                  "cycles): no error proportional to the wait",
                  w1.served && w1.took >= short_due && late <= late1 + turn_max &&
                      late1 <= late + turn_max);

    Stopwatch<Ruler> sw;
    console_drain();
    const BenchSample reads = quiet_batches([] { ruler_reads<10>(); });
    print(serial, "  ruler: 1000 reads, ten batches of 100 each from a fresh tick, ", reads.irq,
          " interrupts in the run", crlf);
    bench_line(serial, "ruler", 0, per_unit(reads, 1000u), Ruler::hz(), 0);

    console_drain();
    BenchSample empty{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 8u; ++run) {
        fresh_tick();
        const BenchCounters before = counters();
        sw.start();
        const uint32_t w = sw.elapsed();
        const BenchSample s = bench_sample(w, before, counters());
        if (s.wall < empty.wall) {
            empty = s;
        }
    }
    print(serial, "  stopwatch: start() then elapsed() with nothing between, the best of 8", crlf);
    bench_line(serial, "stopwatch", 0, empty, Ruler::hz(), 0);

    console_drain();
    const BenchSample pairs = quiet_batches([] { stamp_pairs<10>(probe_meter); });
    print(serial, "  stamp: 1000 enter()+leave() pairs on the Ruler, batched the same, ",
          pairs.irq, " interrupts in the run", crlf);
    bench_line(serial, "stamp", 0, per_unit(pairs, 1000u), Ruler::hz(), 0);

    console_drain();
    const BenchSample tick_pairs = quiet_batches([] { stamp_pairs<10>(probe_tick_meter); });
    print(serial, "  stamp.tick: 1000 pairs on the TickRuler (the tick vector's), batched the same, ",
          tick_pairs.irq, " interrupts in the run", crlf);
    bench_line(serial, "stamp.tick", 0, per_unit(tick_pairs, 1000u), Ruler::hz(), 0);

    console_drain();
    fresh_tick();
    const BenchCounters before = counters();
    sw.start();
    uint32_t turns = 0;
    uint32_t wall = 0;
    do {
        {
            Plat::CriticalSection cs;
            Plat::idle();
        }
        ++turns;
        wall = sw.elapsed();
    } while (wall < Ruler::hz() / 10u);
    const BenchSample window = bench_sample(wall, before, counters());
    print(serial, "  window: ", turns, " idle turns in 100 ms, ", window.irq,
          " interrupts; busy and isr hold the tick handler", crlf);
    bench_line(serial, "window", 0, per_unit(window, turns), Ruler::hz(), 0);

    bench.verdict("ran", true);
}

// ---------------------------------------------------------------------------
// m - the runtime's copy and fill
// ---------------------------------------------------------------------------
alignas(4) uint8_t buffer_a[4096 + 4];
alignas(4) uint8_t buffer_b[4096 + 4];

enum class MemOp : uint8_t { copy, fill };

/// The best of 8 runs of one operation. The length and the pointers pass
/// through an empty asm so that the compiler sees neither as a constant:
/// a small constant memcpy would be expanded inline, and this letter
/// measures the runtime's function.
template <MemOp op>
BenchSample mem_best(uint32_t n) {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 8u; ++run) {
        uint8_t* dst = buffer_b;
        const uint8_t* src = buffer_a;
        size_t len = n;
        __asm__ volatile("" : "+r"(len), "+r"(dst), "+r"(src));
        const BenchCounters before = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        if constexpr (op == MemOp::fill) {
            memset(dst, 0x5A, len);
        } else {
            memcpy(dst, src, len);
        }
        const uint32_t wall = sw.elapsed();
        __asm__ volatile("" ::: "memory");   // the bytes are read: nothing above is dead
        const BenchSample s = bench_sample(wall, before, counters());
        if (s.wall < best.wall) {
            best = s;
        }
    }
    return best;
}

constexpr uint32_t mem_sizes[4] = {1, 16, 256, 4096};

// The floors of the header: bytes per HCLK cycle times the rate.
constexpr uint32_t wire_copy = 2u * Ruler::hz();
constexpr uint32_t wire_fill = 4u * Ruler::hz();

/// The best of 8 runs of `op`, timed as mem_best() times its own.
template <typename Op>
BenchSample best_of_8_op(Op op) {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters before = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        op();
        const uint32_t wall = sw.elapsed();
        __asm__ volatile("" ::: "memory");
        const BenchSample s = bench_sample(wall, before, counters());
        if (s.wall < best.wall) {
            best = s;
        }
    }
    return best;
}

/// The copy's rows across alignments: the destination and the source each
/// this many bytes past a word.
struct CopyAlignment {
    const char* op;
    uint8_t dst;
    uint8_t src;
};
constexpr CopyAlignment copy_alignments[] = {{"memcpy.d1s0", 1, 0}, {"memcpy.d0s1", 0, 1}, {"memcpy.d1s2", 1, 2}};
/// The run a printed line of 60 bytes hands the transport.
constexpr uint32_t line_run_bytes = 60;
/// The scans' lengths: two of the writer's texts and letter p's longest
/// the buffer holds.
constexpr uint32_t scan_sizes[] = {15, 50, 4096};
volatile size_t scan_sink = 0;

/// One copy of `n` bytes from buffer_a + so to buffer_b + dof.
BenchSample copy_at(uint32_t n, uint32_t dof, uint32_t so) {
    return best_of_8_op([n, dof, so] {
        uint8_t* d = buffer_b + dof;
        const uint8_t* s = buffer_a + so;
        uint32_t len = n;
        __asm__ volatile("" : "+r"(len), "+r"(d), "+r"(s));   // a run-time call, never a builtin's expansion
        (void)memcpy(d, s, len);
    });
}

/// The copy at 60 bytes and across the three alignments, at every size
/// and at 60.
void copy_alignment_lines() {
    bench_line(serial, "memcpy", line_run_bytes, copy_at(line_run_bytes, 0, 0), Ruler::hz(), wire_copy);
    console_drain();
    for (const CopyAlignment& a : copy_alignments) {
        for (const uint32_t n : mem_sizes) {
            bench_line(serial, a.op, n, copy_at(n, a.dst, a.src), Ruler::hz(), wire_copy);
            console_drain();
        }
        bench_line(serial, a.op, line_run_bytes, copy_at(line_run_bytes, a.dst, a.src), Ruler::hz(), wire_copy);
        console_drain();
    }
}

/// strlen and memchr over a string of n bytes starting `off` past a word:
/// bytes above 0x7F and a NUL at n. memchr is asked for the NUL within 64
/// bytes, as print() asks it, or within n + 1 past that.
void scan_lines(uint32_t off, const char* strlen_op, const char* memchr_op) {
    const uint32_t scan_wire = 4u * Ruler::hz();   // a load a word: 4 bytes a cycle
    for (const uint32_t n : scan_sizes) {
        for (uint32_t i = 0; i < n; ++i) {
            buffer_a[off + i] = static_cast<uint8_t>(0x80u | (i * 7u + 1u));
        }
        buffer_a[off + n] = 0u;
        const BenchSample a = best_of_8_op([off] {
            const char* p = reinterpret_cast<const char*>(buffer_a + off);
            __asm__ volatile("" : "+r"(p));
            scan_sink = strlen(p);
        });
        bench_line(serial, strlen_op, n, a, Ruler::hz(), scan_wire);
        console_drain();
        const uint32_t bound = n < 64u ? 64u : n + 1u;
        const BenchSample b = best_of_8_op([off, bound] {
            const void* p = buffer_a + off;
            uint32_t len = bound;
            __asm__ volatile("" : "+r"(p), "+r"(len));
            scan_sink = reinterpret_cast<size_t>(memchr(p, 0, len));
        });
        bench_line(serial, memchr_op, n, b, Ruler::hz(), scan_wire);
        console_drain();
    }
}

/// write_bulk()'s choice measured: its byte loop against memcpy over k
/// bytes, both ends word-aligned and the destination one past a word, 64
/// copies a sample, the best of 8, the empty loop's cycles taken off.
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
uint32_t time_byte_loop(uint32_t off_dst, uint32_t k) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        const uint8_t* from = buffer_a;
        uint8_t* to = buffer_b + off_dst;
        uint8_t* const end = to + k;
        do {
            *to++ = *from++;
        } while (to != end);
        __asm__ volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_memcpy(uint32_t off_dst, uint32_t k) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        uint32_t len = k;
        __asm__ volatile("" : "+r"(len));
        (void)memcpy(buffer_b + off_dst, buffer_a, len);
        __asm__ volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_empty() {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        __asm__ volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}

void copy_crossover_lines() {
    uint32_t empty = 0xFFFF'FFFFu;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t e = time_empty();
        empty = e < empty ? e : empty;
    }
    print(serial, "  write_bulk's copy, cycles a copy (byte loop / memcpy), aligned and dst+1:", crlf);
    for (const uint32_t k : {1u, 2u, 4u, 8u, 12u, 16u, 20u, 24u, 32u, 48u, 64u, 128u}) {
        uint32_t best[4] = {0xFFFF'FFFFu, 0xFFFF'FFFFu, 0xFFFF'FFFFu, 0xFFFF'FFFFu};
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint32_t r[4] = {time_byte_loop(0, k), time_memcpy(0, k), time_byte_loop(1, k),
                                   time_memcpy(1, k)};
            for (uint8_t j = 0; j < 4u; ++j) {
                best[j] = r[j] < best[j] ? r[j] : best[j];
            }
        }
        print(serial, "  copy n=", k, ": aligned ", (best[0] - empty) / 64u, " / ", (best[1] - empty) / 64u,
              "   dst+1 ", (best[2] - empty) / 64u, " / ", (best[3] - empty) / 64u, crlf);
        console_drain();
    }
}

void tm_memory() {
    console_drain();
    for (const uint32_t n : mem_sizes) {
        bench_line(serial, "memcpy", n, mem_best<MemOp::copy>(n), Ruler::hz(), wire_copy);
    }
    for (const uint32_t n : mem_sizes) {
        bench_line(serial, "memset", n, mem_best<MemOp::fill>(n), Ruler::hz(), wire_fill);
    }
    copy_alignment_lines();
    scan_lines(0, "strlen", "memchr");
    scan_lines(1, "strlen.s1", "memchr.s1");
    copy_crossover_lines();
    bench.verdict("ran", true);
}

// ---------------------------------------------------------------------------
// p - a print through the console
// ---------------------------------------------------------------------------
template <uint16_t N>
void print_one_size(uint32_t wire_bps) {
    console_drain();
    const BenchCounters before = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    print(serial, filler<N>.text);
    console_drain();
    const uint32_t wall = sw.elapsed();
    const BenchSample s = bench_sample(wall, before, counters());
    print(serial, crlf);
    bench_line(serial, "print", N, s, Ruler::hz(), wire_bps);
}

void tp_print() {
    // The rate the line runs at, from the divisor in the register, over
    // the ten bits of an 8N1 frame.
    const uint32_t baud = Serial::actual_baud(SysClock::pclk2_hz);
    const uint32_t wire_bps = baud / 10u;
    print(serial, "  console at ", baud, " baud, 8N1: ", wire_bps, " B/s", crlf);
    print_one_size<1>(wire_bps);
    print_one_size<16>(wire_bps);
    print_one_size<256>(wire_bps);
    print_one_size<4096>(wire_bps);
    bench.verdict("ran", true);
}

// ---------------------------------------------------------------------------
// t - the tick's floor
// ---------------------------------------------------------------------------
void tt_tick() {
    console_drain();
    fresh_tick();
    const BenchCounters before = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    uint32_t wall = 0;
    do {
        {
            Plat::CriticalSection cs;
            Plat::idle();
        }
        wall = sw.elapsed();
    } while (wall < Ruler::hz());
    bench_line(serial, "tick", 0, bench_sample(wall, before, counters()), Ruler::hz(), 0);
    bench.verdict("ran", true);
}

// ---------------------------------------------------------------------------
// d - the DMA engines
// ---------------------------------------------------------------------------
Meter copy_meter;    // dma1_channel4_handler: the copy engine
Meter paced_meter;   // dma1_channel5_handler: TIM1's update
Meter spi_rx_meter;  // dma1_channel2_handler: SPI1's receive engine
Meter spi_tx_meter;  // dma1_channel3_handler: SPI1's transmit engine (errors alone)

/// Letter d's counters: the DMA vectors and SPI1's, not the tick (each
/// short operation starts on a fresh tick, and the paced one says how many
/// ticks its wall holds). Nothing idles in this letter: a running channel
/// keeps the core awake on this family (ch32vx03/bus_activity.hpp), so the
/// core spins on the completion and busy is wall by construction.
BenchCounters dma_counters() {
    return bench_counters<Plat>(copy_meter, paced_meter, spi_rx_meter, spi_tx_meter);
}

// ---- copy and fill: DmaCopyEngine on DMA1's fourth channel ----------------
/// THE IMAGE'S SLOTS (docs/design/dma.md, "The ownership rule"): every
/// channel has one owner for the whole image. Channel 4 is the copy's -
/// its requests (SPI2's receive, USART1's transmit, I2C2's transmit, TIM1's
/// fourth compare, TIM4's second) are none this app raises; channel 1 is the
/// fourth port's transmit on the CH32V203 (letter u's stimulus), channels 2
/// and 3 SPI1's, 6 and 7 USART2's under letter u and I2C1's under letter i,
/// each in its own image, and 5 TIM1's update, the pace below.
using Copier = DmaCopyEngine<1, 4>;
volatile bool copy_done = false;
uint32_t fill_cell = 0;

void copy_arm() { Copier::arm(DmaPriority::low, true); }

/// One block of `bytes`, handed over as words: the beat is the element
/// type, and the buffers and the sizes here are all whole words.
bool copy_start(void* dst, const void* src, uint32_t bytes, bool fill) {
    copy_done = false;
    if (fill) {
        return Copier::fill(static_cast<uint32_t*>(dst), &fill_cell, bytes / 4u);
    }
    return Copier::copy(static_cast<uint32_t*>(dst), static_cast<const uint32_t*>(src),
                        bytes / 4u);
}

[[gnu::always_inline]] inline void copy_vector() {
    if (Copier::service() != 0u) {
        copy_done = true;
    }
}

// ---- paced: TIM1's update request on DMA1's channel 5 ----------------------
using PacedRow = DmaRequestOf<DmaRequest::tim1_up>;
using PacedTx = DmaTxEngine<PacedRow::controller, PacedRow::channel, uint32_t>;
using PacedCh = DmaChannel<PacedRow::controller, PacedRow::channel>;
using Pacer = Tim<1>;
static_assert(dma_claim<DmaSlotId<PacedRow::controller, PacedRow::channel>,
                        DmaOwner<DmaPeriph::tim, 1, DmaSignal::update>>);
volatile bool paced_done = false;
volatile uint32_t paced_cell = 0;

void paced_arm() { (void)PacedTx::arm(&paced_cell, DmaPriority::high); }

bool paced_start(const uint32_t* table, uint16_t n) {
    paced_done = false;
    return PacedTx::start(std::span<const uint32_t>(table, n));
}

[[gnu::always_inline]] inline void paced_vector() {
    const uint8_t f = PacedTx::service();
    if ((f & PacedTx::flag_error) != 0u) {
        (void)PacedTx::abandon();
        paced_done = true;
    } else if ((f & PacedTx::flag_complete) != 0u) {
        (void)PacedTx::complete();
        paced_done = true;
    }
}

// ---- SPI1's host on its two engines -----------------------------------------
constexpr SpiPins spi_pins = spi_pins_for(1, 0);   // NSS PA4, SCK PA5, MISO PA6, MOSI PA7
using SpiDma = SpiHost<1, spi_pins, DmaTxEngine<1, Spi<1>::dma_tx_channel>,
                       DmaRxEngine<1, Spi<1>::dma_rx_channel>>;
volatile bool spi_done = false;
bool spi_up = false;

[[gnu::always_inline]] inline void spi_rx_vector() {
    if (SpiDma::dma_rx_isr()) {
        spi_done = true;
    }
}
[[gnu::always_inline]] inline void spi_tx_vector() {
    if (SpiDma::dma_tx_isr()) {
        spi_done = true;
    }
}
[[gnu::always_inline]] inline void spi_error_vector() {
    if (SpiDma::error_isr()) {
        spi_done = true;
    }
}

// ---- what letter d prints ---------------------------------------------------
// The DMA's clock is HCLK, and its wire here is the brief's: ONE ITEM A
// CYCLE of that clock, four bytes a cycle on the word beat a copy and a
// fill take. The controller does not come near it - the chapter states no
// item time, and the difference of two sizes below is the measurement.
constexpr uint32_t wire_dma_word = 4u * Ruler::hz();

constexpr uint32_t copy_sizes[3] = {16, 256, 4096};

/// One copy or fill, the best of 4 from a fresh tick: the wall from the
/// start to the completion's flag, and the launch alone (start() called
/// to start() returned) in `launch`.
BenchSample copy_once(uint32_t n, bool fill, uint32_t& launch) {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 4u; ++run) {
        void* dst = buffer_b;
        const void* src = fill ? static_cast<const void*>(&fill_cell) : buffer_a;
        fresh_tick();
        const BenchCounters before = dma_counters();
        Stopwatch<Ruler> sw;
        sw.start();
        const bool ok = copy_start(dst, src, n, fill);
        const uint32_t l = sw.elapsed();
        if (ok) {
            // On the tick, whose count is one load: a poll turn of two
            // loads keeps the wall's end a few cycles behind the flag. 4096
            // bytes are 1024 words at about six cycles: two ticks are ample.
            (void)wait_ticks<Plat>([] { return copy_done; }, 2u);   // copy_done is judged below
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, before, dma_counters());
        if (ok && copy_done && s.wall < best.wall) {
            best = s;
            launch = l;
        }
    }
    return best;
}

void copy_report(const char* op, bool fill) {
    BenchSample s[3]{};
    uint32_t launch[3]{};
    for (uint8_t i = 0; i < 3u; ++i) {
        s[i] = copy_once(copy_sizes[i], fill, launch[i]);
    }
    // The DMA's own time an item, from the difference of the two larger
    // sizes (word items: 64 and 1024), in hundredths of a cycle.
    const uint32_t per_item_x100 = (s[2].wall - s[1].wall) * 100u / (1024u - 64u);
    for (uint8_t i = 0; i < 3u; ++i) {
        const uint32_t items = copy_sizes[i] / 4u;
        const uint32_t moving = items * per_item_x100 / 100u;
        print(serial, "  ", op, " ", copy_sizes[i], " B = ", items, " words: launch ", launch[i],
              ", fixed ", s[i].wall - moving, " (wall less ", per_item_x100 / 100u, '.',
              static_cast<char>('0' + per_item_x100 / 10u % 10u),
              static_cast<char>('0' + per_item_x100 % 10u), " cycles a word)", crlf);
        bench_line(serial, op, copy_sizes[i], s[i], Ruler::hz(), wire_dma_word);
    }
    // The data, judged once: the last copy or fill is what buffer_b holds.
    bool same = true;
    for (uint32_t k = 0; k < 4096u; ++k) {
        const uint8_t want = fill ? static_cast<uint8_t>(fill_cell >> (8u * (k & 3u))) : buffer_a[k];
        if (buffer_b[k] != want) {
            same = false;
            break;
        }
    }
    print(serial, "  ", op, " 4096 B: ", same ? "every byte as expected" : "A BYTE DIFFERS", crlf);
}

// ---- paced -----------------------------------------------------------------
constexpr uint32_t paced_period = 1440;   // TIM1 at HCLK, an update every 10 us
constexpr uint16_t paced_items = 256;
/// The table is the first kilobyte of buffer_a, written after the copies
/// have judged it: the 32 KB parts have 10 KB of SRAM, and this app
/// builds for them.
uint32_t* const paced_table = reinterpret_cast<uint32_t*>(buffer_a);

void pacer_start() {
    Pacer::init();
    (void)Pacer::configure(TimConfig{.prescaler = 0, .period = paced_period - 1u});
    Pacer::interrupts(Pacer::update_dma, true);
    Pacer::enable(true);
}
/// The pacer released, not only stopped: its gate closed, and
/// pacer_start()'s init() brings it up again. Channel 5 is TIM1's update's
/// for the whole image, so nothing else meets a request it left standing.
void pacer_stop() { Pacer::release(); }

void paced_report() {
    for (uint16_t i = 0; i < paced_items; ++i) {
        paced_table[i] = 0x01010101UL * i;
    }
    paced_arm();

    // The line: 256 words into one cell, the completion's interrupt the
    // edge, the core spinning on it (it cannot sleep under a channel here).
    fresh_tick();
    const BenchCounters before = dma_counters();
    const uint32_t ticks0 = Ticker::ticks();
    Stopwatch<Ruler> sw;
    sw.start();
    const bool ok = paced_start(paced_table, paced_items);
    const uint32_t launch = sw.elapsed();
    pacer_start();
    if (ok) {
        // 256 periods of 1440 cycles are 2.56 ms: ten ticks are ample, and
        // the tick's one-load poll keeps the wall's end close to the flag.
        (void)wait_ticks<Plat>([] { return paced_done; }, 10u);   // a missed end shows as the wall
    }
    const uint32_t wall = sw.elapsed();
    const BenchSample s = bench_sample(wall, before, dma_counters());
    pacer_stop();
    const uint32_t ticks = Ticker::ticks() - ticks0;
    const uint32_t due = paced_period * paced_items;
    // Items moved at 4 bytes: the wire is the pace's own, 4 bytes a period.
    const uint32_t wire_pace = 4u * (Ruler::hz() / paced_period);
    print(serial, "  paced: ", paced_items, " words at one a ", paced_period,
          " cycles (TIM1's update, 100 kHz) into one cell: ", ok ? "" : "REFUSED ", "launch ",
          launch, ", wall ", wall, " for ", due, " due, cell=", hex(paced_cell), ", ", ticks,
          " ticks in the wall", crlf);
    bench_line(serial, "paced", 4u * paced_items, s, Ruler::hz(), wire_pace);

    // The pace against the ruler: the core watches the count fall and
    // stamps each step on the STK's position (one load), the intervals'
    // spread being the jitter as the core sees it. Under the mask, so that
    // no handler stretches one interval and shortens the next: the STK
    // counts on regardless, and the completion and the ticks are served
    // when the mask lifts.
    uint32_t* const stamp = reinterpret_cast<uint32_t*>(buffer_b);
    (void)paced_start(paced_table, paced_items);
    fresh_tick();
    uint16_t seen = 0;
    {
        InterruptGuard masked;
        pacer_start();
        uint16_t last = PacedCh::remaining();
        // A loop count, the one bound that holds here: the span is masked
        // for about 2.6 ms, longer than the tick's period, so no ruler
        // built on the tick can time it. Forty million turns of a few
        // cycles each are many times the 368640 cycles due.
        uint32_t spins = 40'000'000UL;
        while (seen < paced_items && spins-- != 0u) {
            const uint16_t now = PacedCh::remaining();
            if (now != last) {
                stamp[seen++] = TickRuler::now();
                last = now;
            }
        }
    }
    // The completion was pending under the mask and is served now.
    (void)wait_ticks<Plat>([] { return paced_done; }, 2u);   // the stamps above are the measurement
    pacer_stop();
    constexpr uint32_t tick_period = Ruler::hz() / 1000u;
    uint32_t lo = 0xFFFF'FFFFu;
    uint32_t hi = 0;
    uint32_t off = 0;
    for (uint16_t k = 1; k < seen; ++k) {
        const uint32_t a = stamp[k - 1u];
        const uint32_t b = stamp[k];
        const uint32_t d = b >= a ? b - a : b + tick_period - a;
        if (d < lo) { lo = d; }
        if (d > hi) { hi = d; }
        if (d > paced_period + 32u || d + 32u < paced_period) { ++off; }
    }
    print(serial, "  paced, watched: ", seen, " steps, interval min ", lo, " max ", hi,
          " cycles (", paced_period, " due), ", off, " beyond +-32",
          crlf);
}

// ---- spi.dma ---------------------------------------------------------------
/// One write of `frames` frames on the engined host, MISO floating: the
/// wall from start() to the completion edge, the launch alone in `launch`.
BenchSample spi_once(uint16_t frames, SpiClock rate, SpiDataSize bits, uint32_t& launch) {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 4u; ++run) {
        SpiDma::Request r{};
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
        r.len = frames;
        r.mode = SpiMode::mode0;
        r.clock = rate;
        r.bits = bits;
        r.engine = SpiEngine::dma;
        spi_done = false;
        fresh_tick();
        const BenchCounters before = dma_counters();
        Stopwatch<Ruler> sw;
        sw.start();
        const bool sync = SpiDma::start(r);
        const uint32_t l = sw.elapsed();
        if (!sync) {
            // 256 16-bit frames at /16 are 455 us: two ticks are ample, on
            // the tick's one-load poll as copy_once() waits.
            (void)wait_ticks<Plat>([] { return spi_done; }, 2u);   // spi_done is judged below
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, before, dma_counters());
        if ((sync || spi_done) && s.wall < best.wall) {
            best = s;
            launch = l;
        }
    }
    return best;
}

void spi_report() {
    if (!spi_up) {
        spi_up = SpiDma::init(clock);
    }
    constexpr SpiClock rates[2] = {SpiClock::div4, SpiClock::div16};
    for (const SpiClock rate : rates) {
        const uint32_t sck = spi_sck_hz(Spi<1>::bus_hz(clock), rate);
        for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
            const uint32_t frame_bits = bits == SpiDataSize::bits16 ? 16u : 8u;
            const uint32_t frame_cycles = frame_bits * (Ruler::hz() / sck);
            for (const uint16_t frames : {uint16_t{16}, uint16_t{256}}) {
                uint32_t launch = 0;
                // Warm the configuration (a rate or width change costs a
                // disable and an enable once) with ONE frame - the request
                // that left both DMA requests standing before the engines'
                // rework, and stalled the next - then measure.
                (void)spi_once(1, rate, bits, launch);
                const BenchSample s = spi_once(frames, rate, bits, launch);
                const uint32_t bytes = frames * (frame_bits / 8u);
                const uint32_t wire_cycles = frames * frame_cycles;
                print(serial, "  spi.dma SCK ", sck, " Hz, ", frame_bits, "-bit frames x ", frames,
                      ": launch ", launch, ", fixed ", s.wall - wire_cycles, " (wall less ",
                      wire_cycles, " of wire), ", s.irq, " interrupts", crlf);
                bench_line(serial, "spi.dma", bytes, s, Ruler::hz(), sck / 8u);
            }
        }
    }
}

/// The CRC of `frames` frames of `width` bits, MSB first, no reflection,
/// from zero - the SPI's own CRC unit's arithmetic (RM 20.2.5); a 16-bit
/// frame is two bytes low first, as the Request stores it.
uint16_t crc_frames(uint16_t poly, uint8_t width, const uint8_t* data, uint16_t frames) {
    uint32_t crc = 0;
    const uint32_t top = 1UL << (width - 1u);
    const uint32_t mask = (1UL << width) - 1UL;
    for (uint16_t k = 0; k < frames; ++k) {
        const uint32_t v = width == 16u ? (data[2u * k] | (static_cast<uint32_t>(data[2u * k + 1u]) << 8))
                                        : data[k];
        for (uint8_t b = width; b-- > 0;) {
            const bool in = ((v >> b) & 1u) != 0u;
            const bool out = (crc & top) != 0u;
            crc = (crc << 1) & mask;
            if (in != out) {
                crc ^= poly;
            }
        }
    }
    return static_cast<uint16_t>(crc);
}

/// THE TRANSMIT DATA JUDGED WITH NO WIRE: SPI1's CRC unit accumulates every
/// frame the shift register sends (TCRCR), so a write of `frames` frames on
/// the engines - CRCEN raised with SPE down, the configuration the request
/// wants already applied by a request before it - must leave there the
/// CRC a bitwise loop computes over the same buffer. For 16-bit frames the
/// half-word beat and the byte order inside it are what that judges.
/// WITH CRCEN SET A DMA-FED BLOCK IS FOLLOWED BY THE CRC FRAME ON THE WIRE
/// (measured: RXNE stands after the receive block's completion and BSY is
/// still up at its interrupt - the frame after the last datum), so TCRCR is
/// read only once BSY is down (20.4.7's rule; read earlier it holds a value
/// of the frame in flight) and the received CRC frame is drained after.
bool spi_crc_judge(SpiDataSize bits, uint16_t frames) {
    const bool wide = bits == SpiDataSize::bits16;
    const uint16_t poly = wide ? 0x1021u : 0x0007u;
    SpiDma::Request r{};
    r.engine = SpiEngine::dma;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
    r.len = 1;
    r.clock = SpiClock::div16;
    r.bits = bits;
    spi_done = false;
    // One frame at /16, under 2 us: a millisecond is ample.
    if (!SpiDma::start(r) && !wait_until<WaitRuler>([] { return spi_done; }, 1'000)) {
        print(serial, "  spi.dma: the configuring frame never completed", crlf);
        return false;
    }
    (void)Spi<1>::disable();
    Spi<1>::crc_polynomial(poly);
    Spi<1>::regs().CTLR1 = static_cast<uint16_t>(Spi<1>::regs().CTLR1 | spi_crcen);
    Spi<1>::enable();
    r.len = frames;
    spi_done = false;
    // 256 16-bit frames at /16 are 455 us, the CRC frame after them under
    // 2 us: 5 ms and 1 ms are ample.
    const bool ended = SpiDma::start(r) || wait_until<WaitRuler>([] { return spi_done; }, 5'000);
    const bool idle = wait_until<WaitRuler>([] { return !Spi<1>::busy(); }, 1'000);
    const uint16_t got = Spi<1>::tx_crc();
    const bool crc_frame = Spi<1>::rxne();   // the CRC frame the hardware appended
    Spi<1>::flush_rx();
    (void)Spi<1>::disable();
    Spi<1>::regs().CTLR1 = static_cast<uint16_t>(Spi<1>::regs().CTLR1 & ~spi_crcen);
    Spi<1>::enable();
    const uint16_t want = crc_frames(poly, wide ? 16u : 8u, buffer_a, frames);
    print(serial, "  spi.dma ", wide ? 16 : 8, "-bit frames x ", frames, ", the data judged by ",
          "the transmit CRC: TCRCR ", hex(got), ", software ", hex(want), want == got ? "" : " - DIFFER",
          crc_frame ? "; the CRC frame followed the block on the wire" : "; no CRC frame followed",
          ended && idle ? "" : "; THE BLOCK DID NOT END", crlf);
    return want == got && ended && idle;
}

/// The width and EN in ONE store (DmaBinding): three blocks back to back,
/// each starting with a width the last did not have - a word copy, a byte
/// copy whose two ends disagree modulo four, a half-word fill at a
/// half-word-aligned destination - and every byte judged.
bool beats_check() {
    for (uint32_t k = 0; k < 64u; ++k) {
        buffer_b[k] = 0;
    }
    static constexpr uint16_t half_cell = 0xBEEF;
    // Each block is a handful of items at about six cycles: 100 us is ample.
    const auto idle = [] { return wait_until<WaitRuler>([] { return !Copier::busy(); }, 100); };
    bool ok = Copier::copy(reinterpret_cast<uint32_t*>(buffer_b),
                           reinterpret_cast<const uint32_t*>(buffer_a), 4u);   // words
    ok = idle() && ok;
    ok = ok && Copier::copy(buffer_b + 17, buffer_a + 2, 15u);   // bytes
    ok = idle() && ok;
    ok = ok && Copier::fill(reinterpret_cast<uint16_t*>(buffer_b + 34), &half_cell, 7u);
    ok = idle() && ok;
    for (uint32_t k = 0; k < 16u; ++k) {
        ok = ok && buffer_b[k] == buffer_a[k];
    }
    ok = ok && buffer_b[16] == 0u;
    for (uint32_t k = 0; k < 15u; ++k) {
        ok = ok && buffer_b[17u + k] == buffer_a[2u + k];
    }
    ok = ok && buffer_b[32] == 0u && buffer_b[33] == 0u;
    for (uint32_t k = 0; k < 7u; ++k) {
        ok = ok && buffer_b[34u + 2u * k] == 0xEFu && buffer_b[35u + 2u * k] == 0xBEu;
    }
    ok = ok && buffer_b[48] == 0u;
    return ok;
}

void td_dma() {
    console_drain();
    for (uint32_t k = 0; k < 4096u; ++k) {
        buffer_a[k] = static_cast<uint8_t>(k * 7u + 3u);
    }
    fill_cell = 0xA5A5A5A5UL;
    copy_arm();
    copy_report("copy", false);
    console_drain();
    copy_report("fill", true);
    console_drain();
    print(serial, "  beats: a word copy, a byte copy, a half-word fill back to back: ",
          beats_check() ? "every byte as expected" : "A BYTE DIFFERS", crlf);
    console_drain();
    paced_report();
    console_drain();
    spi_report();
    (void)spi_crc_judge(SpiDataSize::bits8, 256);
    (void)spi_crc_judge(SpiDataSize::bits16, 256);
    print(serial, "  bus masters standing after the SPI requests: ", BusActivity::active(), crlf);
    bench.verdict("ran", true);
}

// ---------------------------------------------------------------------------
// e - the SPI host above the wire
// ---------------------------------------------------------------------------
using SpiPlain = SpiHost<1, spi_pins>;   // no engines: the polled loops alone

/// Letter e's counters: SPI1's two DMA vectors, which a polled request
/// never enters (each run starts on a fresh tick and ends inside it;
/// spi.ahead and spi.live run under the console on purpose and count
/// overruns, not cycles).
BenchCounters spi_counters() { return bench_counters<Plat>(spi_rx_meter, spi_tx_meter); }

constexpr uint32_t frame_bits_of(SpiDataSize bits) {
    return bits == SpiDataSize::bits16 ? 16u : 8u;
}

/// One polled request on the plain host, MISO floating: the wall from
/// start() to its return, the best of 4 from a fresh tick. `ovr` says
/// whether the overrun flag stood after ANY of the runs (cleared each
/// time), `status` is the host's last.
BenchSample spi_plain_once(uint16_t frames, SpiClock rate, SpiDataSize bits, bool receive, bool& ovr,
                           uint8_t& status) {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    for (uint8_t run = 0; run < 4u; ++run) {
        SpiPlain::Request r{};
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
        if (receive) {
            r.rx = lend<Lease::reply>(static_cast<uint8_t*>(buffer_b));
        }
        r.len = frames;
        r.mode = SpiMode::mode0;
        r.clock = rate;
        r.bits = bits;
        r.engine = SpiEngine::polled;
        fresh_tick();
        const BenchCounters before = spi_counters();
        Stopwatch<Ruler> sw;
        sw.start();
        const bool sync = SpiPlain::start(r);
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, before, spi_counters());
        if (Spi<1>::overrun()) {
            ovr = true;
            Spi<1>::clear_overrun();
        }
        status = SpiPlain::status();
        if (sync && s.wall < best.wall) {
            best = s;
        }
    }
    return best;
}

/// The four op names: the width and the shape.
constexpr const char* spi_op_name(bool wide, bool receive) {
    return wide ? (receive ? "spi.poll16.rx" : "spi.poll16") : (receive ? "spi.poll.rx" : "spi.poll");
}

/// The polled lines: both shapes, both widths, 16 and 256 frames at /4 and
/// /16, each point warmed by a one-frame request (a rate or width change
/// costs a disable and an enable once, outside the measurement).
void spi_plain_report() {
    constexpr SpiClock rates[2] = {SpiClock::div4, SpiClock::div16};
    for (const bool receive : {false, true}) {
        for (const SpiClock rate : rates) {
            const uint32_t sck = spi_sck_hz(Spi<1>::bus_hz(clock), rate);
            for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
                const bool wide = bits == SpiDataSize::bits16;
                const char* const op = spi_op_name(wide, receive);
                const uint32_t frame_bits = frame_bits_of(bits);
                const uint32_t frame_cycles = frame_bits * (Ruler::hz() / sck);
                for (const uint16_t frames : {uint16_t{16}, uint16_t{256}}) {
                    bool ovr = false;
                    uint8_t status = 0;
                    (void)spi_plain_once(1, rate, bits, receive, ovr, status);
                    ovr = false;
                    const BenchSample s = spi_plain_once(frames, rate, bits, receive, ovr, status);
                    const uint32_t bytes = frames * (frame_bits / 8u);
                    const uint32_t wire_cycles = frames * frame_cycles;
                    print(serial, "  ", op, " SCK ", sck, " Hz, ", frame_bits, "-bit frames x ", frames,
                          ": fixed ", s.wall - wire_cycles, " (wall less ", wire_cycles, " of wire), ",
                          s.wall / frames, " cycles a frame against the wire's ", frame_cycles, ", ",
                          s.irq, " interrupts");
                    print(serial, ", status ", status, ovr ? ", OVERRUN" : ", no overrun", crlf);
                    bench_line(serial, op, bytes, s, Ruler::hz(), sck / 8u);
                }
            }
        }
    }
}

/// spi.req: the price of a DCS command - a polled request of 1, 3 and 16
/// bytes with the D/C scripted (cmd_len 1, then len 0, 2 and 15), the
/// select on PB0 and the D/C on PB1, at /16 in 8-bit frames, the best of
/// 4 from a fresh tick; the fixed cost is the wall less the frames' wire
/// time.
void spi_req_report() {
    using Cs = Pin<'B', 0>;
    using Dc = Pin<'B', 1>;
    Cs::output(true);
    Dc::output(false);
    constexpr SpiClock rate = SpiClock::div16;
    const uint32_t sck = spi_sck_hz(Spi<1>::bus_hz(clock), rate);
    const uint32_t frame_cycles = 8u * (Ruler::hz() / sck);
    static constexpr uint8_t command = 0x2C;
    for (const uint16_t n : {uint16_t{1}, uint16_t{3}, uint16_t{16}}) {
        BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
        bool ovr = false;
        for (uint8_t run = 0; run < 4u; ++run) {
            SpiPlain::Request r{};
            r.cs = Cs::ref();
            r.dc = Dc::ref();
            r.cmd = lend<Lease::reply>(&command);
            r.cmd_len = 1;
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
            r.len = static_cast<uint16_t>(n - 1u);
            r.mode = SpiMode::mode0;
            r.clock = rate;
            r.bits = SpiDataSize::bits8;
            r.engine = SpiEngine::polled;
            fresh_tick();
            const BenchCounters before = spi_counters();
            Stopwatch<Ruler> sw;
            sw.start();
            const bool sync = SpiPlain::start(r);
            const uint32_t wall = sw.elapsed();
            const BenchSample s = bench_sample(wall, before, spi_counters());
            if (Spi<1>::overrun()) {
                ovr = true;
                Spi<1>::clear_overrun();
            }
            if (sync && s.wall < best.wall) {
                best = s;
            }
        }
        const uint32_t wire_cycles = n * frame_cycles;
        print(serial, "  spi.req ", n, " bytes (cmd 1 + data ", n - 1u, ") at SCK ", sck,
              " Hz: fixed ", best.wall - wire_cycles, " (wall less ", wire_cycles,
              " of wire), status ", SpiPlain::status(), ovr ? ", OVERRUN" : "", crlf);
        bench_line(serial, "spi.req", n, best, Ruler::hz(), sck / 8u);
    }
    Cs::release();
    Dc::release();
}

/// A line the console carries while a run is on the wire: it fits the
/// transport's ring whole, so print() returns at once and the USART's
/// interrupts land in the run that follows.
constexpr Filler<60> live_line = make_filler<60>();

/// The vendor's two-frames-in-flight loop, transcribed from the EVT's
/// 2Lines_FullDuplex example (its main.c: `if TXE: send; if RXNE:
/// receive`, in one loop until both counts are done) on the resource as
/// letter e has it configured; bounded, and the overrun flag read and
/// cleared afterwards. True when the flag stood.
template <uint8_t n>
bool ahead_loop_overran(uint16_t frames) {
    auto& regs = Spi<n>::regs();
    uint16_t i = 0;
    uint16_t j = 0;
    // A loop count, on purpose: the loop is the measured object, and a
    // ruler read in each turn would lengthen the turn whose gaps the
    // letter counts. Eight million turns of about ten cycles are far past
    // the slowest run, 1024 16-bit frames at /256 of PB1 (58 ms).
    uint32_t budget = 8'000'000UL;
    while ((i < frames || j < frames) && budget-- != 0u) {
        if (i < frames && (regs.STATR & spi_txe) != 0u) {
            regs.DATAR = buffer_a[i];
            ++i;
        }
        if (j < frames && (regs.STATR & spi_rxne) != 0u) {
            (void)regs.DATAR;
            ++j;
        }
    }
    const bool ovr = Spi<n>::overrun();
    if (ovr || j < frames) {
        Spi<n>::clear_overrun();
    }
    return ovr || j < frames;
}

/// spi.ahead: the write-ahead on the resource. Every BR code, both widths,
/// 1024 frames a run, eight runs under a console print in flight: how many
/// runs lost a frame to a handler longer than one. On SPI1 (PB2, the core's
/// rate) and on SPI2 (PB1, half of it above 72 MHz of HCLK): the frame in
/// core cycles is what a handler is weighed against.
template <uint8_t n, typename H>
void spi_ahead_report(const char* name) {
    constexpr uint16_t frames = 1024;
    for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
        for (uint8_t code = 0; code < 8u; ++code) {
            const SpiClock rate = static_cast<SpiClock>(code);
            const uint32_t sck = spi_sck_hz(Spi<n>::bus_hz(clock), rate);
            const uint32_t frame_cycles = frame_bits_of(bits) * (Ruler::hz() / sck);
            H::prime(SpiMode::mode0, rate, bits);
            uint8_t overran = 0;
            for (uint8_t run = 0; run < 8u; ++run) {
                console_drain();
                print(serial, live_line.text);
                if (ahead_loop_overran<n>(frames)) {
                    ++overran;
                }
            }
            console_drain();
            print(serial, "  ", name, " /", spi_division(rate), " ", frame_bits_of(bits),
                  "-bit: ", frame_cycles, " cycles a frame, ", overran,
                  " of 8 runs overran under the console's interrupts", crlf);
        }
    }
}

/// spi.live: the host's polled loops at every code and width under the
/// same load, 1024 frames a run, eight runs: the overruns and the statuses
/// other than spi_ok counted.
template <uint8_t n, typename H>
void spi_live_report(const char* name) {
    constexpr uint16_t frames = 1024;
    for (const bool receive : {false, true}) {
        for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
            for (uint8_t code = 0; code < 8u; ++code) {
                const SpiClock rate = static_cast<SpiClock>(code);
                const uint32_t sck = spi_sck_hz(Spi<n>::bus_hz(clock), rate);
                const uint32_t frame_cycles = frame_bits_of(bits) * (Ruler::hz() / sck);
                uint8_t overran = 0;
                uint8_t faulted = 0;
                uint8_t hung = 0;
                for (uint8_t run = 0; run < 8u; ++run) {
                    typename H::Request r{};
                    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
                    if (receive) {
                        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(buffer_b));
                    }
                    r.len = frames;
                    r.mode = SpiMode::mode0;
                    r.clock = rate;
                    r.bits = bits;
                    r.engine = SpiEngine::polled;
                    console_drain();
                    print(serial, live_line.text);
                    if (!H::start(r)) {
                        ++hung;
                        (void)H::recover();
                    }
                    if (Spi<n>::overrun()) {
                        ++overran;
                        Spi<n>::clear_overrun();
                    }
                    if (H::status() != spi_ok) {
                        ++faulted;
                    }
                }
                console_drain();
                print(serial, "  ", name, " polled", receive ? " receive" : " write",
                      " /", spi_division(rate), " ", frame_bits_of(bits), "-bit: ", frame_cycles,
                      " cycles a frame, ", overran, " overruns, ", faulted, " statuses not spi_ok, ",
                      hung, " not completed inside start(), in 8 runs under the console's interrupts", crlf);
            }
        }
    }
}

/// SPI2, the oracle and the host again on a PB1 instance - where the part
/// has one. Its pads are SCK PB13 and MOSI PB15 with MISO floating: on the
/// CH32V203C8T6 board the desk pair's SPI wires, the far board dark on its
/// console; on the CH32V303VCT6's the jumpers to SPI3's default column,
/// whose pads are inputs.
constexpr uint8_t second_spi = device::spi_count >= 2u ? 2u : 1u;
using Spi2Plain = SpiHost<second_spi, spi_pins_for(second_spi, 0)>;

template <bool on = (device::spi_count >= 2u)>
void spi2_report() {
    if constexpr (on) {
        const bool up = Spi2Plain::init(clock);
        constexpr uint8_t m = on ? 2u : 1u;
        print(serial, "  SpiHost<2> with no engines on PB1 (", Spi<m>::bus_hz(clock) / 1'000'000u, " MHz): ",
              up ? "up" : "REFUSED", crlf);
        console_drain();
        spi_ahead_report<m, Spi2Plain>("spi2.ahead");
        spi_live_report<m, Spi2Plain>("spi2.live");
        Spi2Plain::release();
    }
}

// ---- spi.frame: the receive loop's frame against the wire ---------------------------

constexpr uint8_t frame_codes = 8;   ///< /2 .. /256
constexpr uint8_t frame_modes = 4;   ///< modes 0..3: CPHA's two samplings under each CPOL
/// The modes one masked pass measures: two, so the table of one pass stays at
/// 512 bytes, which a 10 KB part holds beside the rest of the image; the table
/// is measured and printed in two passes.
constexpr uint8_t pass_modes = 2;
/// [instance][width][mode of the pass][code][length]: the least wall of 16 and
/// 256 frames.
uint32_t frame_walls[2][2][pass_modes][frame_codes][2];
uint8_t frame_bad[2];

/// The least wall of `frames` read at this code, width and mode, the first
/// of the six runs discarded (it applies the rate). Called with interrupts
/// masked and the STK's restart off: one load of its position is the ruler.
template <typename Host>
uint32_t frame_best(SpiClock c, SpiDataSize bits, SpiMode m, uint16_t frames, uint8_t& bad) {
    typename Host::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buffer_a));
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(buffer_b));
    r.len = frames;
    r.clock = c;
    r.mode = m;
    r.bits = bits;
    r.engine = SpiEngine::polled;
    uint32_t best = UINT32_MAX;
    for (uint8_t run = 0; run < 6u; ++run) {
        const uint32_t t0 = stk()->CNTL;
        (void)Host::start(r);
        const uint32_t w = stk()->CNTL - t0;
        if (Host::status() != spi_ok && bad != 255u) {
            ++bad;
        }
        if (run != 0u && w < best) {
            best = w;
        }
    }
    return best;
}

template <typename Host>
void frame_host(uint8_t inst, uint8_t first_mode) {
    const SpiDataSize widths[2] = {SpiDataSize::bits8, SpiDataSize::bits16};
    const SpiMode modes[frame_modes] = {SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    const uint16_t counts[2] = {16u, 256u};
    for (uint8_t wi = 0; wi < 2u; ++wi) {
        for (uint8_t mi = 0; mi < pass_modes; ++mi) {
            for (uint8_t ci = 0; ci < frame_codes; ++ci) {
                for (uint8_t li = 0; li < 2u; ++li) {
                    frame_walls[inst][wi][mi][ci][li] = frame_best<Host>(
                        static_cast<SpiClock>(ci), widths[wi], modes[first_mode + mi], counts[li], frame_bad[inst]);
                }
            }
        }
    }
}

/// One instance's rows of a pass, HCLK over its bus `ratio`.
void frame_print(uint8_t inst, uint32_t ratio, uint8_t first_mode) {
    for (uint8_t wi = 0; wi < 2u; ++wi) {
        for (uint8_t mi = 0; mi < pass_modes; ++mi) {
            for (uint8_t ci = 0; ci < frame_codes; ++ci) {
                const uint32_t wire = (wi == 0u ? 8u : 16u) * (2u << ci) * ratio;
                const uint32_t fix = frame_walls[inst][wi][mi][ci][0];
                const uint32_t per = (frame_walls[inst][wi][mi][ci][1] - fix) * 100u / 240u;
                const int32_t over = static_cast<int32_t>(per) - static_cast<int32_t>(wire * 100u);
                const uint32_t abs_over = over < 0 ? static_cast<uint32_t>(-over) : static_cast<uint32_t>(over);
                print(serial, "  spi.frame spi", inst + 1u, " bits", wi == 0u ? 8u : 16u, " mode", first_mode + mi, " div",
                      static_cast<uint32_t>(2u << ci), " wire ", wire, " frame ", per / 100u, '.',
                      per % 100u < 10u ? "0" : "", per % 100u, " over ", over < 0 ? "-" : "", abs_over / 100u, '.',
                      abs_over % 100u < 10u ? "0" : "", abs_over % 100u, " wall16 ", fix, crlf);
                console_drain();
            }
        }
    }
}

/// Where RXNE rises against the frame's end, on the resource, at /256 where
/// a half bit is 128 cycles on SPI1: one frame written, STATR polled, the
/// write's distance to RXNE, and to BSY falling having been seen up.
struct RxneEdge {
    uint32_t rxne = 0;
    uint32_t bsy_down = 0;
};
RxneEdge rxne_edge[frame_modes];

RxneEdge rxne_probe(SpiMode m) {
    SpiPlain::prime(m, SpiClock::div256);
    auto& regs = Spi<1>::regs();
    RxneEdge e{};
    bool bsy_seen = false;
    // Masked, the STK's restart off: its position is the ruler, and the
    // bound is ten frames of 2048 cycles on it.
    constexpr uint32_t probe_budget = 10u * 2048u;
    const uint32_t t0 = stk()->CNTL;
    regs.DATAR = 0xFFu;
    for (uint32_t now = 0; now < probe_budget && e.bsy_down == 0u;) {
        const uint16_t st = regs.STATR;
        now = stk()->CNTL - t0;
        if (e.rxne == 0u && (st & spi_rxne) != 0u) {
            e.rxne = now;
        }
        if ((st & spi_bsy) != 0u) {
            bsy_seen = true;
        } else if (bsy_seen) {
            e.bsy_down = now;
        }
    }
    (void)regs.DATAR;
    return e;
}

/// Measured first, printed after: no console line beside a run, nothing
/// but the block's own polls in the wall. The STK runs on past its compare
/// meanwhile, and the tick's period starts again when the mask lifts.
template <bool two = (device::spi_count >= 2u)>
void frame_pass(uint8_t first_mode) {
    frame_bad[0] = 0;
    frame_bad[1] = 0;
    console_drain();
    {
        InterruptGuard guard;
        stk()->CTLR = stk()->CTLR & ~stk_stre;
        (void)SpiPlain::init(clock);
        SpiPlain::pad_speed(PinSpeed::medium);
        frame_host<SpiPlain>(0, first_mode);
        if (first_mode == 0u) {
            for (uint8_t mi = 0; mi < frame_modes; ++mi) {
                rxne_edge[mi] = rxne_probe(static_cast<SpiMode>(mi));
            }
        }
        SpiPlain::pad_speed(PinSpeed::fast);
        SpiPlain::release();
        if constexpr (two) {
            (void)Spi2Plain::init(clock);
            Spi2Plain::pad_speed(PinSpeed::medium);
            frame_host<Spi2Plain>(1, first_mode);
            Spi2Plain::pad_speed(PinSpeed::fast);
            Spi2Plain::release();
        }
        Ticker::commit(SysClock::hz);
        stk()->CTLR = stk()->CTLR | stk_stre;
    }
    print(serial, "  spi.frame modes ", first_mode, " and ", first_mode + 1u, ": HCLK/bus SPI1 ",
          Ruler::hz() / Spi<1>::bus_hz(clock), " SPI", second_spi, " ", Ruler::hz() / Spi<second_spi>::bus_hz(clock),
          "; statuses not spi_ok SPI1 ", frame_bad[0], " SPI", second_spi, " ", frame_bad[1], crlf);
    console_drain();
    if (first_mode == 0u) {
        for (uint8_t mi = 0; mi < frame_modes; ++mi) {
            print(serial, "  spi.rxne mode", mi, " /256 8-bit, wire 2048: write to RXNE ", rxne_edge[mi].rxne,
                  ", to BSY down ", rxne_edge[mi].bsy_down, crlf);
        }
    }
    frame_print(0, Ruler::hz() / Spi<1>::bus_hz(clock), first_mode);
    if constexpr (two) {
        frame_print(1, Ruler::hz() / Spi<second_spi>::bus_hz(clock), first_mode);
    }
}

/// Measured first, printed after, in two passes of two modes each: no console
/// line beside a run, nothing but the block's own polls in the wall. The STK
/// runs on past its compare meanwhile, and the tick's period starts again when
/// the mask lifts.
void frame_table() {
    frame_pass(0);
    frame_pass(pass_modes);
}

void te_spi() {
    console_drain();
    for (uint32_t k = 0; k < 4096u; ++k) {
        buffer_a[k] = static_cast<uint8_t>(k * 7u + 3u);
    }
    frame_table();
    const bool up = SpiPlain::init(clock);
    print(serial, "  SpiHost<1> with no engines: ", up ? "up" : "REFUSED", crlf);
    spi_plain_report();
    console_drain();
    spi_req_report();
    console_drain();
    spi_ahead_report<1, SpiPlain>("spi.ahead");
    spi_live_report<1, SpiPlain>("spi.live");
    spi2_report();
    spi_up = false;   // letter d brings its own host up again
    bench.verdict("ran", true);
}

// =============================================================================
// u - the serial transport on the crossed pair
// =============================================================================
/// USART2 on PA2/PA3 is the transport measured; the fourth port on PB0/PB1
/// is its peer through the board's crossed pair (PA2-PB1, PB0-PA3) - the
/// stimulus a receive is measured on, sent through its own transmit
/// engine (DMA1 channel 1) so that it adds one interrupt a burst. Both
/// ports count PCLK1, 72 MHz: the top rate is 72 MHz / 16, 4.5 Mbaud.
/// USART2's engines are DMA1's channels 7 out and 6 in (RM 11.2.3).
constexpr uint16_t loop_ring = 512;
using LoopTxEngine = DmaTxEngine<1, 7>;
using LoopRxEngine = DmaRxEngine<1, 6>;
using LoopIrq = Uart<2, Plat, loop_ring, loop_ring>;
/// The two engined shapes are formed only in an image that carries letter
/// u (loop_carried, below): each claims USART2's channels for the whole
/// image (docs/design/dma.md, "The ownership rule"), and letter i's I2C
/// host claims the same two channels for I2C1 - so the two letters live in
/// different images, and an alias that hangs on `on` keeps the one an
/// image does not carry from being formed at all.
template <bool on>
using LoopTxeOf = Uart<on ? 2 : 2, Plat, loop_ring, loop_ring, UartFormat{}, LoopTxEngine, NoDmaEngine>;
template <bool on>
using LoopDmaOf = Uart<on ? 2 : 2, Plat, loop_ring, loop_ring, UartFormat{}, LoopTxEngine, LoopRxEngine>;
using LoopRes = Usart<2>;

/// Whether the part has the fourth port the pair needs and a board that
/// keeps the pair: UART4 is the CH32V203C8's and RB's and the CH32V303RC's
/// and VC's, and not the 32 KB tier's or the CH32V303CB's and RB's
/// (parts/<part>.hpp); where its default pads are the desk pair's SPI link
/// - PC10/PC11 on the CH32V303RC and VC (vx03_pair.hpp) - the crossed pair
/// is retired, and the serial transport's cost there is the two-board
/// key's (test_vx03_serial). A part without it declines the letter by name.
constexpr bool pair_retired = vx03pair::fourth_default_on_spi_link;
constexpr bool uart_pair_part = device::has_usart(4u) && !pair_retired;
/// Letter u is formed only in an image that carries it, on a part with the
/// pair: elsewhere no loop shape with an engine is referenced and its rings
/// - three kilobytes and a half - are not in the image.
constexpr bool loop_carried = uart_pair_part && test_letter_carried('u');

/// The stimulus side of the pair, formed only where the fourth port
/// exists: every name depends on `on`, so a part without UART4 never
/// instantiates the port's types (whose static_asserts refuse the
/// instance there). Its transmit slot is DMA1's channel 1 on the
/// CH32V203, DMA2's channel 5 on the CH32V303 (RM 11.2.3).
template <bool on>
struct StimSide {
    using Row = DmaRequestOf<on ? DmaRequest::uart4_tx : DmaRequest::uart4_tx>;
    using Port = Uart<on ? 4 : 4, Plat, 64, loop_ring, UartFormat{}, DmaTxEngine<Row::controller, Row::channel>,
                      NoDmaEngine>;
    using Res = Usart<on ? 4 : 4>;
};

Meter loop_meter;       // usart2_handler
Meter loop_dma_meter;   // dma1_channel6_handler and dma1_channel7_handler under letter u

/// Which shape owns USART2: 0 none, 1 LoopIrq, 2 LoopTxe, 3 LoopDma; and
/// whether the fourth port is up as the stimulus.
volatile uint8_t loop_owner = 0;
volatile bool stim_up = false;
volatile bool loop_edge = false;
volatile uint32_t loop_edge_at = 0;

constexpr uint32_t loop_rates[] = {115200, 1'000'000, 4'500'000};

BenchCounters loop_counters() {
    return bench_counters<Plat>(tick_meter, usart_meter, loop_meter, loop_dma_meter);
}

/// Give USART2 back; the owner forgotten after the release, whose stopped
/// streams may still raise a flag their vector serves.
template <bool on = loop_carried>
void loop_down() {
    if constexpr (on) {
        const uint8_t was = loop_owner;
        if (was == 1u) {
            LoopIrq::release();
        } else if (was == 2u) {
            LoopTxeOf<on>::release();
        } else if (was == 3u) {
            LoopDmaOf<on>::release();
        }
    }
    loop_owner = 0;
    if constexpr (on) {
        if (stim_up) {
            StimSide<on>::Port::release();
            stim_up = false;
        }
    }
}

template <typename Port, bool on = uart_pair_part>
bool loop_up(uint8_t owner, uint32_t baud, bool with_stim) {
    using Stim = typename StimSide<on>::Port;
    loop_down();
    loop_owner = owner;
    bool up = Port::init(clock, baud);
    if (with_stim) {
        up = Stim::init(clock, baud) && up;
        stim_up = true;
    }
    spin_us<WaitRuler>(2'000);
    loop_edge = false;
    return up;
}

/// The wire of the rate USART2 runs at: its divisor over ten bits a byte.
uint32_t loop_wire() { return LoopIrq::actual_baud(72'000'000u) / 10u; }

const uint8_t* loop_pattern() { return reinterpret_cast<const uint8_t*>(filler<4096>.text); }

template <typename Port>
uint32_t loop_drain(uint32_t at, bool& in_order) {
    uint32_t got = 0;
    const uint8_t* want = loop_pattern();
    for (;;) {
        const auto run = Port::read_span();
        if (run.empty()) {
            return got;
        }
        for (uint32_t i = 0; i < run.size(); ++i) {
            if (run[i] != want[(at + got + i) % 4096u]) {
                in_order = false;
            }
        }
        got += static_cast<uint32_t>(run.size());
        (void)Port::consume(static_cast<uint32_t>(run.size()));
    }
}

/// uart.tx: n bytes through the transport, idling while the ring is full
/// and while an interrupt is coming, spinning through the last frame.
template <typename Port>
BenchSample loop_tx(uint32_t n) {
    console_drain();
    const BenchCounters c0 = loop_counters();
    Stopwatch<Ruler> sw;
    sw.start();
    uint32_t queued = 0;
    for (;;) {
        Plat::CriticalSection cs;
        queued += Port::write_bulk(std::span<const uint8_t>(loop_pattern() + queued, n - queued));
        if (queued >= n) {
            break;
        }
        Plat::idle();
    }
    for (;;) {
        Plat::CriticalSection cs;
        if (Port::tx_idle()) {
            break;
        }
        if (LoopRes::txe_interrupt() || LoopTxEngine::busy()) {
            Plat::idle();
        }
    }
    const uint32_t w = sw.elapsed();
    const BenchCounters c1 = loop_counters();
    return bench_sample(w, c0, c1);
}

/// uart.rx: a burst of n sent by the fourth port's engine, received on
/// USART2, the consumer idling until the edge and draining on it - or,
/// with `poll`, asking harvest() once a tick (the owner's poll).
template <typename Port, bool poll, bool on = uart_pair_part>
BenchSample loop_rx(uint32_t n, uint32_t& got, bool& in_order) {
    using Stim = typename StimSide<on>::Port;
    console_drain();
    bool scrap = true;
    (void)loop_drain<Port>(0, scrap);
    Port::clear_errors();
    loop_edge = false;
    in_order = true;
    got = 0;
    const BenchCounters c0 = loop_counters();
    Stopwatch<Ruler> sw;
    sw.start();
    // Whole: 256 bytes at most into a 512-byte ring; a short take shows as got < n.
    (void)Stim::write_bulk(std::span<const uint8_t>(loop_pattern(), n));
    uint32_t tick = Ticker::ticks();
    const uint32_t t0 = tick;
    while (got < n && Ticker::ticks() - t0 < 1000u) {
        // The platform's idle() returns with interrupts ENABLED, so the
        // flag is taken under a guard of its own after it: a vector between
        // the read and the clear would be lost.
        {
            Plat::CriticalSection cs;
            if (!loop_edge) {
                Plat::idle();
            }
        }
        bool edge = false;
        {
            Plat::CriticalSection cs;
            edge = loop_edge;
            loop_edge = false;
        }
        if constexpr (poll) {
            if (Ticker::ticks() != tick) {
                tick = Ticker::ticks();
                if (Port::harvest()) {
                    edge = true;
                }
            }
        }
        if (edge) {
            got += loop_drain<Port>(got, in_order);
        }
    }
    const uint32_t w = sw.elapsed();
    const BenchCounters c1 = loop_counters();
    return bench_sample(w, c0, c1);
}

/// uart.edge: a burst of 16 from the fourth port, its TC spun on, then
/// the cycles to the edge that follows.
template <typename Port, bool poll, bool on = uart_pair_part>
BenchSample loop_edge_after(uint32_t& late) {
    using Stim = typename StimSide<on>::Port;
    using StimRes = typename StimSide<on>::Res;
    console_drain();
    bool scrap = true;
    (void)loop_drain<Port>(0, scrap);
    StimRes::clear_flags(usart_tc);
    loop_edge = false;
    // Whole: 16 bytes into a 512-byte ring; a short burst shows as the time-out.
    (void)Stim::write_bulk(std::span<const uint8_t>(loop_pattern(), 16));
    uint32_t got = 0;
    // Sixteen frames at the slowest rate, 115200 baud, are 1.4 ms.
    const bool sent = wait_until<WaitRuler>(
        [&] {
            if constexpr (!poll) {
                if (loop_edge) {
                    loop_edge = false;
                    got += loop_drain<Port>(got, scrap);
                }
            }
            return StimRes::tx_complete();
        },
        10'000);
    const uint32_t t_tc = Ruler::now();
    const BenchCounters c0 = loop_counters();
    uint32_t tick = Ticker::ticks();
    uint32_t at = 0;
    late = sent ? 0u : 1u;
    for (;;) {
        if (loop_edge) {
            at = loop_edge_at;
            break;
        }
        if constexpr (poll) {
            if (Ticker::ticks() != tick) {
                tick = Ticker::ticks();
                if (Port::harvest()) {
                    at = Ruler::now();
                    break;
                }
            }
        }
        if (Ruler::now() - t_tc > Ruler::hz() / 100u) {
            late = 1;
            at = Ruler::now();
            break;
        }
    }
    const BenchCounters c1 = loop_counters();
    (void)loop_drain<Port>(got, scrap);
    return bench_sample(at - t_tc, c0, c1);
}

template <bool on = loop_carried>
void tu_uart() {
    if constexpr (on) {
        using Stim = typename StimSide<on>::Port;
        using LoopTxe = LoopTxeOf<on>;
        using LoopDma = LoopDmaOf<on>;
        bool all_up = true;
        for (const uint32_t baud : loop_rates) {
            all_up = loop_up<LoopIrq>(1, baud, false) && all_up;
            const uint32_t wire = loop_wire();
            print(serial, "  USART2 at ", LoopIrq::actual_baud(72'000'000u), " baud", crlf);
            for (const uint32_t n : {256u, 4096u}) {
                bench_line(serial, "uart.tx", n, loop_tx<LoopIrq>(n), Ruler::hz(), wire);
            }
            all_up = loop_up<LoopTxe>(2, baud, false) && all_up;
            for (const uint32_t n : {256u, 4096u}) {
                bench_line(serial, "uart.tx.dma", n, loop_tx<LoopTxe>(n), Ruler::hz(), wire);
            }
            all_up = loop_up<LoopTxe>(2, baud, true) && all_up;
            for (const uint32_t n : {16u, 256u}) {
                uint32_t got = 0;
                bool in_order = false;
                const BenchSample s = loop_rx<LoopTxe, false>(n, got, in_order);
                bench_line(serial, "uart.rx", n, s, Ruler::hz(), wire);
                if (got != n || !in_order) {
                    print(serial, "  received ", got, in_order ? " in order" : " OUT OF ORDER", "; ORE ",
                          LoopTxe::hw_overruns(), " FE ", LoopTxe::frame_errors(), " stim idle ",
                          Stim::tx_idle() ? 1 : 0, " pending ", LoopTxe::rx_pending(), crlf);
                }
            }
            all_up = loop_up<LoopDma>(3, baud, true) && all_up;
            for (const uint32_t n : {16u, 256u}) {
                uint32_t got = 0;
                bool in_order = false;
                const BenchSample s = loop_rx<LoopDma, false>(n, got, in_order);
                bench_line(serial, "uart.rx.dma", n, s, Ruler::hz(), wire);
                if (got != n || !in_order) {
                    print(serial, "  received ", got, in_order ? " in order" : " OUT OF ORDER", "; ORE ",
                          LoopDma::hw_overruns(), " FE ", LoopDma::frame_errors(), " ring ",
                          LoopDma::rx_overruns(), crlf);
                }
            }
            {
                uint32_t late = 0;
                const BenchSample e = loop_edge_after<LoopDma, false>(late);
                bench_line(serial, "uart.edge", 16, e, Ruler::hz(), 0);
                print(serial, "  the edge ", e.wall, " cycles after the last stop bit = ",
                      e.wall * 10u / (Ruler::hz() / wire), " tenths of a frame",
                      late != 0u ? " (TIMED OUT)" : "", crlf);
            }
            loop_down();
        }
        bench.verdict("the pair came up at every rate", all_up);
        bench.verdict("ran", true);
    } else {
        if constexpr (pair_retired) {
            bench.skip("letter u on the CH32V303: the board's crossed pair is retired - UART4's default pads "
                       "PC10/PC11 are the SPI link of the desk pair");
        } else {
            bench.skip("letter u on this part: no UART4, so no crossed pair to measure the transport against");
        }
    }
}

// =============================================================================
// i - the I2C host above the wire, against a second chip
// =============================================================================

/// THE RATE LETTER i RUNS AT. CTLR2.FREQ states PB1 in whole megahertz
/// and RM 19.12.2 stops it at 60, and this app's 144 MHz puts PB1 at 72:
/// no I2C timing exists there at all. 120 MHz is the fastest HCLK whose
/// PB1 (60 MHz through the /2) the chapter takes - both speeds exact
/// (CCR 300 and 50) - so the letter takes the core there, the console and
/// the tick re-initialized at it, and back to 144 at its end. The ruler
/// (the STK's composed count) reads the reload it runs at, so its cycles
/// are 120 MHz ones inside the letter and every line says so.
using I2cClock = Clock<ClockSource::pll, 120'000'000>;
constexpr I2cClock i2c_clock;

Meter i2c_meter;        ///< I2C1's two vectors: the host
Meter i2c_dma_meter;    ///< DMA1 channels 6 and 7 under letter i: the host's engines
/// Which host I2C1's vectors serve: 1 the pump, 2 the engines, 0 letter i
/// is not running (the two channels are letter u's then).
volatile uint8_t i2c_owner = 0;
volatile bool i2c_done = false;
/// The longest single entry of each of the host's vectors over the
/// letter (R5's figure), cycles of the body between two reads of its own.
uint32_t i2c_ev_max = 0;
uint32_t i2c_er_max = 0;
uint32_t i2c_dma_max = 0;
/// Watched in a pass of its own: its two extra ruler reads are inside
/// the meters' stamps, and every other line reads the bodies without them.
volatile bool i2c_watching = false;
[[gnu::always_inline]] inline void i2c_longest(uint32_t& max, uint32_t t0) {
    const uint32_t d = Ruler::now() - t0;
    if (d > max) {
        max = d;
    }
}
/// THE TIMELINE of one tenure: every entry of the host's vectors stamped
/// against the start() call, with STAR1 as the entry found it - where a
/// fixed cost goes, entry by entry.
constexpr uint8_t i2c_trace_depth = 24;
volatile bool i2c_tracing = false;
uint32_t i2c_trace_base = 0;
volatile uint8_t i2c_trace_n = 0;
uint32_t i2c_trace_at[i2c_trace_depth];
uint16_t i2c_trace_s1[i2c_trace_depth];
char i2c_trace_who[i2c_trace_depth];
[[gnu::always_inline]] inline void i2c_trace(char who, uint32_t t0, uint16_t s1) {
    if (i2c_tracing && i2c_trace_n < i2c_trace_depth) {
        i2c_trace_at[i2c_trace_n] = t0 - i2c_trace_base;
        i2c_trace_s1[i2c_trace_n] = s1;
        i2c_trace_who[i2c_trace_n] = who;
        i2c_trace_n = static_cast<uint8_t>(i2c_trace_n + 1u);
    }
}
alignas(4) uint8_t i2c_out[256];
alignas(4) uint8_t i2c_in[256];

BenchCounters i2c_counters() {
    return bench_counters<Plat>(tick_meter, usart_meter, i2c_meter, i2c_dma_meter);
}

constexpr uint8_t i2c_target = twilink::dut_addr;   ///< where the far end serves
constexpr uint8_t i2c_nobody = 0x42;
/// What the far end gives for every byte asked (pattern_fixed).
constexpr uint8_t i2c_seed = 0x5A;
static_assert(i2c_nobody != twilink::command_addr && i2c_nobody != i2c_target,
              "the absent address is one nobody on the bus answers");

struct I2cOp {
    const char* name;
    uint8_t addr;
    uint8_t tx;
    uint8_t rx;
};
constexpr I2cOp i2c_ops[] = {
    {"i2c.write", i2c_target, 1, 0},   {"i2c.write", i2c_target, 2, 0},
    {"i2c.write", i2c_target, 16, 0},  {"i2c.write", i2c_target, 255, 0},
    {"i2c.read", i2c_target, 0, 1},    {"i2c.read", i2c_target, 0, 2},
    {"i2c.read", i2c_target, 0, 16},   {"i2c.read", i2c_target, 0, 255},
    {"i2c.wr", i2c_target, 1, 1},      {"i2c.wr", i2c_target, 1, 2},
    {"i2c.wr", i2c_target, 1, 16},     {"i2c.probe", i2c_target, 0, 0},
    {"i2c.probe", i2c_nobody, 0, 0},
    {"i2c.write", i2c_target, 3, 0},   // the third short write the polled-verb question asks for
};
constexpr uint8_t i2c_row_w16 = 2;
constexpr uint8_t i2c_row_w255 = 3;
constexpr uint8_t i2c_row_r16 = 6;
constexpr uint8_t i2c_row_r255 = 7;

struct I2cRun {
    BenchSample s;
    uint32_t start;
    uint8_t status;
};

const char* i2c_status_name(uint8_t st) {
    switch (st) {
        case i2c_ok: return "ok";
        case i2c_nack_addr: return "nack_addr";
        case i2c_nack_data: return "nack_data";
        case i2c_arb_lost: return "arb_lost";
        case i2c_bus_error: return "bus_error";
        case 0xFF: return "NEVER ANSWERED";
        default: return "other";
    }
}

/// The bus's own time for a tenure at an SCL period of `t` cycles: the
/// START and each repeated START a period, the address and every byte
/// nine. The STOP is not counted: the engine completes when it REQUESTS
/// it, and what its drain costs the next tenure is its own line.
uint32_t i2c_wire_cycles(uint32_t t, uint8_t tx, uint8_t rx) {
    uint32_t periods = 1u + 9u + 9u * tx;
    if (rx != 0u) {
        if (tx != 0u) {
            periods += 1u + 9u;
        }
        periods += 9u * rx;
    }
    return t * periods;
}

void i2c_idle_until_done() {
    const uint32_t t0 = Ticker::ticks();
    while (!i2c_done && Ticker::ticks() - t0 < 1000u) {
        Plat::CriticalSection cs;
        if (!i2c_done) {
            Plat::idle();
        }
    }
    // What the handlers wrote is read from memory after this: the meters
    // and the timeline are plain words a handler stores.
    asm volatile("" ::: "memory");
}

/// Everything the letter forms hangs on `on`, so an image without the
/// letter carries none of it.
template <bool on>
struct I2cLetter {
    using Res = I2c<on ? 1 : 1>;
    using Pump = I2cHost<on ? 1 : 1>;
    using Engined = I2cHost<on ? 1 : 1, i2c_default_pins<1>, DmaTxEngine<1, 6>, DmaRxEngine<1, 7>>;
    using Scl = Pin<'B', on ? 6 : 6>;
    using EdgeTim = Tim<on ? 4 : 4>;

    /// The console drained at the letter's 120 MHz: on the tick, which the
    /// ticker's init at that rate keeps a millisecond, where WaitRuler's
    /// constant rate is the app's 144 MHz. The answer is not acted on, as
    /// console_drain()'s is not.
    static void drain() {
        (void)wait_ticks<Plat>([] { return Serial::tx_idle(); }, 200u);   // a wedged console shows as missing lines
    }

    // ---- the far end's command channel (twi_link.hpp), on the pump ----

    static bool tenure_waited(const typename Pump::Request& r) {
        quiet();
        i2c_done = false;
        if (Pump::start(r)) {
            return Pump::status() == i2c_ok;
        }
        i2c_idle_until_done();
        return i2c_done && Pump::status() == i2c_ok;
    }

    /// One command frame out and its ack collected; true when acked.
    static bool command(twilink::Op op, const uint8_t* p, uint8_t len) {
        uint8_t n = 0;
        twilink::write_frame(
            [&](uint8_t b) {
                if (n < sizeof i2c_out) {
                    i2c_out[n++] = b;
                }
            },
            op, p, len);
        typename Pump::Request w{};
        w.addr = twilink::command_addr;
        w.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_out));
        w.tx_len = n;
        w.speed = I2cSpeed::standard_100k;
        if (!tenure_waited(w)) {
            return false;
        }
        const uint32_t t0 = Ticker::ticks();
        while (Ticker::ticks() - t0 < 2u) {
        }
        typename Pump::Request rd{};
        rd.addr = twilink::command_addr;
        rd.rx = lend<Lease::reply>(static_cast<uint8_t*>(i2c_in));
        rd.rx_len = twilink::response_bytes;
        rd.speed = I2cSpeed::standard_100k;
        if (!tenure_waited(rd)) {
            return false;
        }
        twilink::Decoder dec;
        for (uint8_t i = 0; i < twilink::response_bytes; ++i) {
            if (dec.feed(i2c_in[i]) == twilink::Decoder::Result::frame) {
                return dec.frame().op == twilink::Op::ack;
            }
        }
        return false;
    }

    /// THE FAR END SERVES for `ms` from now: its target at i2c_target,
    /// a byte of i2c_seed for every byte asked, the deadline alone ending
    /// it. Three attempts, the arm time the protocol asks after the last.
    static bool serve(uint16_t ms) {
        take<Pump>(false);
        twilink::Params a{};
        a.ms = ms;
        a.addr = i2c_target;
        a.seed = i2c_seed;
        a.pattern = twilink::pattern_fixed;
        uint8_t p[twilink::params_size];
        twilink::put_params(p, a);
        for (uint8_t k = 0; k < 3u; ++k) {
            if (command(twilink::Op::serve, p, twilink::params_size)) {
                const uint32_t t0 = Ticker::ticks();
                while (Ticker::ticks() - t0 < twilink::arm_ms) {
                }
                return true;
            }
        }
        return false;
    }

    template <typename Host>
    static typename Host::Request request(uint8_t addr, uint8_t tx, uint8_t rx, I2cSpeed speed) {
        typename Host::Request r{};
        r.addr = addr;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_out));
        r.tx_len = tx;
        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(i2c_in));
        r.rx_len = rx;
        r.speed = speed;
        // The engined host's rows ask for its engines by name, every half
        // at every length; the plain host's take its event vector.
        if constexpr (Host::has_dma) {
            r.engine = I2cEngine::dma;
        }
        return r;
    }

    static void quiet() {
        const uint32_t t0 = Ticker::ticks();
        while ((Res::stopping() || Res::busy()) && Ticker::ticks() - t0 < 10u) {
        }
    }

    template <typename Host>
    static void take(bool engines) {
        i2c_owner = 0;
        (void)Host::init(i2c_clock);
        i2c_owner = engines ? 2u : 1u;
    }

    template <typename Host>
    static I2cRun once(const typename Host::Request& r) {
        quiet();
        const BenchCounters c0 = i2c_counters();
        const uint32_t q0 = i2c_meter.count() + i2c_dma_meter.count();
        const uint32_t k0 = i2c_meter.cycles() + i2c_dma_meter.cycles();
        i2c_done = false;
        Stopwatch<Ruler> sw;
        sw.start();
        const bool sync = Host::start(r);
        const uint32_t st = sw.elapsed();
        if (!sync) {
            i2c_idle_until_done();
        }
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = i2c_counters();
        BenchSample s = bench_sample(w, c0, c1);
        s.irq = i2c_meter.count() + i2c_dma_meter.count() - q0;
        s.isr = i2c_meter.cycles() + i2c_dma_meter.cycles() - k0;
        return {s, st, (sync || i2c_done) ? Host::status() : static_cast<uint8_t>(0xFF)};
    }

    /// The SCL period on the wire: TIM4's channel 1 is PB6, SCL's own pad,
    /// and in external clock mode 1 the counter IS the number of SCL
    /// rising edges (test_vx03_i2c's instrument). Read twice inside a
    /// 255-byte read through the engines, after the address and two data
    /// bytes and 240 bytes later: every clock of those bytes, the
    /// acknowledges and whatever the target stretched included.
    static uint32_t scl_period(I2cSpeed speed) {
        take<Engined>(true);
        EdgeTim::init();
        if (!EdgeTim::remap(0) || !EdgeTim::configure({.prescaler = 0, .period = 0xFFFF})) {
            return 0;
        }
        if (!EdgeTim::capture_channel(0, {.select = TimChannelSelect::direct,
                                          .polarity = TimCapturePolarity::rising,
                                          .prescaler = TimCapturePrescaler::every,
                                          .filter = 0,
                                          .enable = true}) ||
            !EdgeTim::slave({.mode = TimSlaveMode::external_clock1, .trigger = TimTrigger::ti1})) {
            return 0;
        }
        EdgeTim::set_count(0);
        EdgeTim::enable(true);
        const auto r = request<Engined>(i2c_target, 0, 255, speed);
        quiet();
        i2c_done = false;
        constexpr uint32_t first = 9u * 3u;
        constexpr uint32_t last = first + 9u * 240u;
        uint32_t t1 = 0, c1 = 0, t2 = 0, c2 = 0;
        const uint32_t t0 = Ruler::now();
        (void)Engined::start(r);
        while (!i2c_done && Ruler::now() - t0 < I2cClock::hz / 10u) {
            const uint32_t c = EdgeTim::count();
            const uint32_t t = Ruler::now();
            if (c1 == 0u && c >= first) {
                c1 = c;
                t1 = t;
            } else if (c1 != 0u && c >= last) {
                c2 = c;
                t2 = t;
                break;
            }
        }
        i2c_idle_until_done();
        EdgeTim::enable(false);
        EdgeTim::release();
        return c2 > c1 ? (t2 - t1 + (c2 - c1) / 2u) / (c2 - c1) : 0u;
    }

    /// Each operation's best sample, per host: the pump's [0] and the
    /// engines' [1], for the guidance line below the two passes.
    static inline BenchSample rows_of[2][sizeof(i2c_ops) / sizeof(i2c_ops[0])] = {};

    template <typename Host>
    static void ops(const char* suffix, I2cSpeed speed, uint32_t t, bool engines) {
        take<Host>(engines);
        BenchSample (&rows)[sizeof(i2c_ops) / sizeof(i2c_ops[0])] = rows_of[engines ? 1 : 0];
        uint8_t row = 0;
        uint8_t mismatched = 0;
        for (const I2cOp& op : i2c_ops) {
            const auto r = request<Host>(op.addr, op.tx, op.rx, speed);
            I2cRun best{{UINT32_MAX, 0, 0, 0}, 0, 0};
            const uint8_t want = op.addr == i2c_nobody ? i2c_nack_addr : i2c_ok;
            uint8_t worst = want;
            asm volatile("" ::: "memory");
            for (uint8_t run = 0; run < 8u; ++run) {
                for (uint16_t i = 0; i < op.rx; ++i) {
                    i2c_in[i] = 0;
                }
                const I2cRun one = once<Host>(r);
                if (one.status != want) {
                    worst = one.status;
                }
                for (uint16_t i = 0; i < op.rx; ++i) {
                    if (i2c_in[i] != i2c_seed) {
                        ++mismatched;
                        break;
                    }
                }
                if (one.s.wall < best.s.wall) {
                    best = one;
                }
            }
            const uint32_t wire = i2c_wire_cycles(t, op.tx, op.rx);
            const uint32_t n = static_cast<uint32_t>(op.tx) + op.rx;
            asm volatile("" ::: "memory");
            char name[24] = {};
            uint8_t k = 0;
            for (const char* c = op.name; *c != '\0' && k < 15u; ++c) {
                name[k++] = *c;
            }
            for (const char* c = suffix; *c != '\0' && k < 23u; ++c) {
                name[k++] = *c;
            }
            bench_line(serial, name, n, best.s, I2cClock::hz,
                       n == 0u ? 0u : static_cast<uint32_t>(static_cast<uint64_t>(n) * I2cClock::hz / wire));
            print(serial, "  ", op.addr == i2c_nobody ? "absent address, " : "", "fixed=",
                  static_cast<int32_t>(best.s.wall - wire), " start=", best.start, " status=",
                  i2c_status_name(worst), crlf);
            rows[row++] = best.s;
            drain();
        }
        if (!engines) {
            print(serial, "  per byte: written ",
                  (rows[i2c_row_w255].isr - rows[i2c_row_w16].isr) / 239u, " cycles of handler and ",
                  rows[i2c_row_w255].irq - rows[i2c_row_w16].irq, " interrupts in 239; read ",
                  (rows[i2c_row_r255].isr - rows[i2c_row_r16].isr) / 239u, " cycles and ",
                  rows[i2c_row_r255].irq - rows[i2c_row_r16].irq, " interrupts in 239", crlf);
        }
        if (mismatched != 0u) {
            print(serial, "  READ DATA MISMATCHED in ", mismatched, " runs", crlf);
        }
    }

    /// THE CORE'S CYCLES PER HALF, ON EACH ENGINE: the pump's per-byte b
    /// (the 255 row less the 16, over 239) and its fixed part F (the 16
    /// row less 16 b), the engines' E (their 16 row, which no byte count
    /// moves), each the handlers' cycles alone. The shortest halves are
    /// read off their own rows, the model F + b x n not holding there (the
    /// entry that clears ADDR loads two written bytes, and a read of two is
    /// one BTF entry for both): the length printed is the first measured
    /// row at which the engines cost no more than the pump, or past the
    /// rows the first n with E <= F + b x n. start() is the same on both
    /// and is left out.
    static void guidance() {
        const BenchSample(&p)[sizeof(i2c_ops) / sizeof(i2c_ops[0])] = rows_of[0];
        const BenchSample(&e)[sizeof(i2c_ops) / sizeof(i2c_ops[0])] = rows_of[1];
        struct Half {
            const char* what;
            uint8_t r16;
            uint8_t r255;
            uint8_t shortest[3];   ///< rows of n = 1, 2, 3 (0xFF: none)
        };
        const Half halves[] = {{"written", i2c_row_w16, i2c_row_w255, {0, 1, 13}},
                               {"read", i2c_row_r16, i2c_row_r255, {4, 5, 0xFF}}};
        for (const Half& h : halves) {
            const uint32_t b = (p[h.r255].isr - p[h.r16].isr) / 239u;
            const int32_t f = static_cast<int32_t>(p[h.r16].isr) - static_cast<int32_t>(16u * b);
            const int32_t big_e = static_cast<int32_t>(e[h.r16].isr);
            uint32_t from = 0;
            uint32_t n = 1;
            print(serial, "  the core's cycles a ", h.what, " half: pump F ", f, " + b ", b,
                  " x n, engines E ", big_e, "; measured, pump against engines:");
            for (const uint8_t row : h.shortest) {
                if (row == 0xFFu) {
                    break;
                }
                print(serial, " n=", n, " ", p[row].isr, "/", e[row].isr);
                if (from == 0u && e[row].isr <= p[row].isr) {
                    from = n;
                }
                ++n;
            }
            if (from == 0u) {
                from = n;
                while (from < 255u && f + static_cast<int32_t>(b * from) < big_e) {
                    ++from;
                }
            }
            print(serial, " - dma the cheaper from n = ", from, crlf);
        }
    }

    /// One tenure traced: the host's and the target's entries in order,
    /// each with its time from the start() call and STAR1 as found.
    static void trace(const char* what, uint8_t tx, uint8_t rx, I2cSpeed speed) {
        take<Pump>(false);
        const auto r = request<Pump>(i2c_target, tx, rx, speed);
        quiet();
        i2c_trace_n = 0;
        i2c_done = false;
        i2c_tracing = true;
        i2c_trace_base = Ruler::now();
        (void)Pump::start(r);
        const uint32_t ret = Ruler::now() - i2c_trace_base;
        i2c_idle_until_done();
        const uint32_t end = Ruler::now() - i2c_trace_base;
        i2c_tracing = false;
        print(serial, "  the timeline of a ", what, " at ", speed == I2cSpeed::fast_400k ? "400" : "100",
              " kHz: start() returned at ", ret, ", the thread saw the end at ", end, crlf, "   ");
        for (uint8_t i = 0; i < i2c_trace_n; ++i) {
            print(serial, " ", i2c_trace_who[i], "@", i2c_trace_at[i], "(", hex(i2c_trace_s1[i]), ")");
        }
        print(serial, crlf);
        drain();
    }

    /// Every operation once with the host vectors' longest entry watched
    /// (R5): a pass of its own, so no other line carries the watch.
    template <typename Host>
    static void watch(I2cSpeed speed, bool engines) {
        take<Host>(engines);
        // Each operation's longest event entry, watched from zero, the
        // letter's maximum kept: which entry the longest is.
        asm volatile("" ::: "memory");
        const uint32_t kept = i2c_ev_max;
        uint32_t longest = 0;
        const I2cOp* whose = &i2c_ops[0];
        i2c_watching = true;
        print(serial, "  each operation's longest event entry ", engines ? "on the engines:" : "on the pump:");
        for (const I2cOp& op : i2c_ops) {
            i2c_ev_max = 0;
            asm volatile("" ::: "memory");   // the handlers store it
            (void)once<Host>(request<Host>(op.addr, op.tx, op.rx, speed));
            asm volatile("" ::: "memory");
            print(serial, " ", op.tx, "+", op.rx, " ", i2c_ev_max);
            if (i2c_ev_max > longest) {
                longest = i2c_ev_max;
                whose = &op;
            }
        }
        i2c_watching = false;
        i2c_ev_max = kept > longest ? kept : longest;
        print(serial, crlf, "  the longest: ", longest, " cycles, in ", whose->name, " ", whose->tx, "+",
              whose->rx, crlf);
        drain();
    }

    static void stop_drain(I2cSpeed speed) {
        take<Pump>(false);
        const auto next = request<Pump>(i2c_target, 0, 0, speed);
        const I2cOp firsts[] = {{"write", i2c_target, 2, 0}, {"read", i2c_target, 0, 2},
                                {"wr", i2c_target, 1, 1}};
        for (const I2cOp& op : firsts) {
            const auto r = request<Pump>(op.addr, op.tx, op.rx, speed);
            uint32_t best = UINT32_MAX;
            uint32_t calm = UINT32_MAX;
            for (uint8_t run = 0; run < 8u; ++run) {
                quiet();
                i2c_done = false;
                (void)Pump::start(r);
                i2c_idle_until_done();
                i2c_done = false;
                Stopwatch<Ruler> sw;
                sw.start();
                (void)Pump::start(next);
                const uint32_t behind = sw.elapsed();
                i2c_idle_until_done();
                const uint32_t q = once<Pump>(next).start;
                best = behind < best ? behind : best;
                calm = q < calm ? q : calm;
            }
            print(serial, "bench i2c.stop after a ", op.name, " n=", static_cast<uint32_t>(op.tx) + op.rx,
                  ": start() ", best, " cycles right behind its completion, ", calm,
                  " on a quiet bus - the drain ", best - calm, " cycles", crlf);
            drain();
        }
    }

    static void fill_out() {
        for (uint16_t i = 0; i < 256u; ++i) {
            i2c_out[i] = static_cast<uint8_t>(0xA0u + i);
        }
    }

    /// One speed's lines, inside one serve of the far end: its deadline,
    /// then the rest of it waited out, so the command channel is back.
    static constexpr uint16_t serve_ms = 3000;

    /// THE BUS'S PRICE, per access, at this letter's 120 MHz: a loop of
    /// 1024 accesses timed on the ruler, the best of 4, for a word of SRAM,
    /// a register of PB2 (port A's INDR, and a store of zero into port A's
    /// BSHR, which moves nothing) and of PB1 (I2C1's OADDR1, and OADDR2
    /// stored with its own value) - each loop an access, an increment and a
    /// taken branch, so the differences are the bridges' own - and, after
    /// it, the core's own classes: the STK, a multiply, the fetch, loads
    /// back to back and a forward branch. The two dies' pump handlers run
    /// the same instructions at different costs, and these lines are what
    /// found the one class that sets them apart (docs/ch32vx03/i2c.md).
    template <typename F>
    static uint32_t per_access(F f) {
        uint32_t best = 0xFFFFFFFFu;
        for (uint8_t k = 0; k < 4u; ++k) {
            const uint32_t t0 = Ruler::now();
            for (uint32_t i = 0; i < 1024u; ++i) {
                f();
            }
            const uint32_t t = Ruler::now() - t0;
            best = t < best ? t : best;
        }
        return best;
    }
    static void bus_price() {
        I2c<1>::bus_clock(true);
        static volatile uint32_t cell = 0;
        auto& porta = *reinterpret_cast<GpioRegs*>(gpio_base_for('A'));
        auto& i2c = I2c<1>::regs();
        const uint16_t oaddr2 = i2c.OADDR2;
        const uint32_t sram = per_access([] { (void)cell; });
        const uint32_t pb2_load = per_access([&] { (void)porta.INDR; });
        const uint32_t pb1_load = per_access([&] { (void)i2c.OADDR1; });
        const uint32_t sram_store = per_access([] { cell = 0; });
        const uint32_t pb2_store = per_access([&] { porta.BSHR = 0; });
        const uint32_t pb1_store = per_access([&] { i2c.OADDR2 = oaddr2; });
        // The core's own: a load of the STK's count (the ruler reads it
        // four times a stamp), and a multiply against an add on a value
        // kept in SRAM (the ruler's one multiply).
        static volatile uint32_t acc = 3;
        const uint32_t stk_load = per_access([] { (void)stk()->CNTL; });
        const uint32_t add_turn = per_access([] { acc = acc + 7u; });
        const uint32_t mul_turn = per_access([] { acc = acc * 7u; });
        // THE FETCH: thirty-two 32-bit instructions in a row, every one
        // aligned on a word, against the same thirty-two each straddling
        // a word boundary (one compressed nop ahead of them) - the shape
        // compiled code takes wherever 16- and 32-bit instructions mix.
        const uint32_t aligned = per_access([] {
            asm volatile(".balign 4\n.option push\n.option norvc\n.rept 32\naddi t0, t0, 1\n.endr\n"
                         ".option rvc\nc.nop\n.option pop" ::: "t0");
        });
        const uint32_t straddling = per_access([] {
            asm volatile(".balign 4\n.option push\n.option rvc\nc.nop\n.option norvc\n.rept 32\n"
                         "addi t0, t0, 1\n.endr\n.option pop" ::: "t0");
        });

        // BACK TO BACK: eight loads in a row, nothing between them - the
        // shape of the ruler's read and of the pump's status-then-data -
        // where the loops above leave each load an instruction or two of
        // slack before the next.
        static volatile uint32_t w[8] = {};
        const uint32_t sram8 = per_access([] {
            (void)w[0]; (void)w[1]; (void)w[2]; (void)w[3]; (void)w[4]; (void)w[5]; (void)w[6]; (void)w[7];
        });
        const uint32_t stk8 = per_access([] {
            auto& t = *stk();
            (void)t.CNTL; (void)t.CNTL; (void)t.CNTL; (void)t.CNTL; (void)t.CNTL; (void)t.CNTL; (void)t.CNTL;
            (void)t.CNTL;
        });
        const uint32_t pb1_8 = per_access([&] {
            (void)i2c.OADDR1; (void)i2c.OADDR1; (void)i2c.OADDR1; (void)i2c.OADDR1; (void)i2c.OADDR1;
            (void)i2c.OADDR1; (void)i2c.OADDR1; (void)i2c.OADDR1;
        });
        // A FORWARD BRANCH, taken and not, in a turn of its own - and
        // taken to a 32-bit instruction ALIGNED on a word against one that
        // STRADDLES a word boundary (the branch itself aligned in both).
        const uint32_t fwd_taken = per_access([] { asm volatile("beqz zero, 1f\nnop\n1:"); });
        const uint32_t fwd_not = per_access([] { asm volatile("bnez zero, 1f\nnop\n1:"); });
        const uint32_t to_aligned = per_access([] {
            asm volatile(".balign 4\n.option push\n.option norvc\nbeqz zero, 1f\n.option rvc\nc.nop\nc.nop\n"
                         ".option norvc\n1: addi t0, t0, 1\n.option rvc\nc.nop\n.option pop" ::: "t0");
        });
        const uint32_t to_straddling = per_access([] {
            asm volatile(".balign 4\n.option push\n.option norvc\nbeqz zero, 1f\n.option rvc\nc.nop\n"
                         ".option norvc\n1: addi t0, t0, 1\n.option rvc\nc.nop\n.option pop" ::: "t0");
        });
        print(serial, "  the fetch, a turn of 33 instructions: 32-bit ones aligned ", aligned * 100u / 1024u,
              ", each across a word boundary ", straddling * 100u / 1024u, "; eight loads back to back, a turn: SRAM ",
              sram8 * 100u / 1024u, ", the STK's count ",
              stk8 * 100u / 1024u, ", PB1 ", pb1_8 * 100u / 1024u, "; a forward branch taken ",
              fwd_taken * 100u / 1024u, ", not taken ", fwd_not * 100u / 1024u, ", taken to an aligned 32-bit "
              "instruction ", to_aligned * 100u / 1024u, ", to a straddling one ", to_straddling * 100u / 1024u,
              " (cycles x 100)", crlf);
        print(serial, "  the bus's price, 1024 accesses each in a loop (cycles x 100 / 1024 a turn): loads SRAM ",
              sram * 100u / 1024u, ", PB2 ", pb2_load * 100u / 1024u, ", PB1 ", pb1_load * 100u / 1024u,
              ", the STK's count ", stk_load * 100u / 1024u, "; stores SRAM ", sram_store * 100u / 1024u, ", PB2 ",
              pb2_store * 100u / 1024u, ", PB1 ", pb1_store * 100u / 1024u, "; an SRAM word added to ",
              add_turn * 100u / 1024u, ", multiplied ", mul_turn * 100u / 1024u, crlf);
    }

    /// The letter at 120 MHz; true when at least one speed's lines ran.
    static bool run() {
        // The core to 120 MHz: the console drained first, then re-made at
        // the new rate, the tick likewise.
        console_drain();
        const bool up = I2cClock::init();
        (void)Serial::init(i2c_clock, console_baud);
        (void)Ticker::init(i2c_clock);
        print(serial, "  the core at 120 MHz (", up ? "PLL" : "FAILED",
              "): PB1 60 MHz, the most CTLR2.FREQ states; every cycle below is a 120 MHz one", crlf);
        bus_price();
        i2c_ev_max = 0;
        i2c_er_max = 0;
        i2c_dma_max = 0;
        bool ran = false;
        for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
            if (!serve(serve_ms)) {
                print(serial, "  no far end answered the serve command on 0x", hex(twilink::command_addr),
                      crlf);
                bench.verdict("no peer answered on ", "the I2C wires (twi_peer on PB6/PB7)", false);
                break;
            }
            ran = true;
            const uint32_t s0 = Ticker::ticks();
            print(serial, "  I2C1 the host on PB6/PB7, the far end serving at ", hex(i2c_target),
                  " for ", serve_ms, " ms", crlf);
            fill_out();
            const uint32_t t = scl_period(speed);
            print(serial, "  SCL at ", speed == I2cSpeed::fast_400k ? "400" : "100", " kHz: CKCFGR ",
                  hex(Engined::timing_of(speed).ckcfgr), " states ", Engined::scl_hz(speed),
                  " Hz, the wire ", t, " cycles a period = ", t != 0u ? I2cClock::hz / t : 0u, " Hz",
                  crlf);
            if (t == 0u) {
                continue;
            }
            drain();
            ops<Pump>("", speed, t, false);
            ops<Engined>(".dma", speed, t, true);
            guidance();
            stop_drain(speed);
            watch<Pump>(speed, false);
            watch<Engined>(speed, true);
            trace("write of 1", 1, 0, speed);
            trace("register read of 1+2", 1, 2, speed);
            const uint32_t used = Ticker::ticks() - s0;
            print(serial, "  the serve's lines took ", used, " ms of its ", serve_ms, crlf);
            while (Ticker::ticks() - s0 < serve_ms + 100u) {
            }
        }
        print(serial, "  the longest entry of each host vector: events ", i2c_ev_max, " cycles, errors ",
              i2c_er_max, ", the channels ", i2c_dma_max, crlf);
        drain();
        i2c_owner = 0;
        Pump::release();
        // Back to the app's 144 MHz.
        const bool back = SysClock::init();
        (void)Serial::init(clock, console_baud);
        (void)Ticker::init(clock);
        print(serial, "  the core back at 144 MHz (", back ? "PLL" : "FAILED", ")", crlf);
        return ran;
    }
};

/// Formed only in an image that carries letter i.
constexpr bool i2c_carried = test_letter_carried('i');

template <bool on = i2c_carried>
void ti_i2c() {
    if constexpr (on) {
        if (I2cLetter<on>::run()) {
            bench.verdict("ran", true);
        }
    } else {
        bench.verdict("ran", true);
    }
}

/// The vectors' bodies, empty in an image without letter i.
template <bool on = i2c_carried>
[[gnu::always_inline]] inline void i2c_host_event() {
    if constexpr (on) {
        using L = I2cLetter<on>;
        if (i2c_owner == 2u ? L::Engined::isr() : L::Pump::isr()) {
            i2c_done = true;
        }
    }
}
template <bool on = i2c_carried>
[[gnu::always_inline]] inline void i2c_host_error() {
    if constexpr (on) {
        using L = I2cLetter<on>;
        if (i2c_owner == 2u ? L::Engined::error_isr() : L::Pump::error_isr()) {
            i2c_done = true;
        }
    }
}
template <bool on = i2c_carried>
[[gnu::always_inline]] inline void i2c_host_dma() {
    if constexpr (on) {
        if (I2cLetter<on>::Engined::dma_isr()) {
            i2c_done = true;
        }
    }
}
/// Letter u's USART2 vectors, formed only in an image that carries the
/// letter on a part with the pair (loop_carried, above).
template <bool on = loop_carried>
[[gnu::always_inline]] inline void loop_usart_vector() {
    if constexpr (on) {
        loop_meter.enter();
        bool edge = false;
        if (loop_owner == 1u) {
            edge = LoopIrq::isr();
        } else if (loop_owner == 2u) {
            edge = LoopTxeOf<on>::isr();
        } else if (loop_owner == 3u) {
            edge = LoopDmaOf<on>::isr();
        }
        if (edge) {
            loop_edge_at = Ruler::now();
            loop_edge = true;
        }
        loop_meter.leave();
    }
}
/// DMA1's channel 7 under letter u: whether the loop's transmit engine
/// owned it and was served.
template <bool on = loop_carried>
[[gnu::always_inline]] inline bool loop_tx_dma_vector() {
    if constexpr (on) {
        if (loop_owner >= 2u) {
            loop_dma_meter.enter();
            if (loop_owner == 2u) {
                (void)LoopTxeOf<on>::dma_isr();
            } else {
                (void)LoopDmaOf<on>::dma_isr();
            }
            loop_dma_meter.leave();
            return true;
        }
    }
    return false;
}
/// DMA1's channel 6 under letter u: the circular ring's laps and their
/// half and full marks, whose true is the edge as the USART's.
template <bool on = loop_carried>
[[gnu::always_inline]] inline void loop_rx_dma_vector() {
    if constexpr (on) {
        loop_dma_meter.enter();
        if (loop_owner == 3u && LoopDmaOf<on>::dma_isr()) {
            loop_edge_at = Ruler::now();
            loop_edge = true;
        }
        loop_dma_meter.leave();
    }
}

/// Letter u's stimulus vectors, empty on a part without the fourth port:
/// whether controller `c`'s channel `ch` is the stimulus's transmit slot
/// and served it, and the port's own vector.
template <uint8_t c, uint8_t ch, bool on = uart_pair_part>
[[gnu::always_inline]] inline bool stim_dma_vector() {
    if constexpr (on) {
        using Side = StimSide<on>;
        if constexpr (Side::Row::controller == c && Side::Row::channel == ch) {
            if (stim_up) {
                (void)Side::Port::dma_isr();
                return true;
            }
        }
    }
    return false;
}
template <bool on = uart_pair_part>
[[gnu::always_inline]] inline void stim_isr() {
    if constexpr (on) {
        if (stim_up) {
            (void)StimSide<on>::Port::isr();
        }
    }
}

void banner() {
    print(serial, crlf, "bench_vx03 - ", device::part_name,
          " (clk=144 MHz PLL, ruler=STK cycles at 144 MHz, tick=STK 1000 Hz, console=USART1 ",
          console_baud, " 8N1)", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
// Each vector carries its meter's stamps around the ISR body the suites
// bind: enter() first, leave() last.
BRIO_CH32_LEAF_VECTOR(systick_handler) {
    tick_meter.enter();
    brio::Ticker::tick();
    tick_meter.leave();
}

BRIO_CH32_LEAF_VECTOR(usart1_handler) {
    usart_meter.enter();
    (void)Serial::isr();
    usart_meter.leave();
}

/// Letter u's stimulus on the CH32V203: not metered, one a burst.
BRIO_CH32_VECTOR(dma1_channel1_handler) { (void)stim_dma_vector<1, 1>(); }

BRIO_CH32_VECTOR(dma1_channel4_handler) {
    copy_meter.enter();
    copy_vector();
    copy_meter.leave();
}

BRIO_CH32_VECTOR(dma1_channel5_handler) {
    paced_meter.enter();
    paced_vector();
    paced_meter.leave();
}

BRIO_CH32_VECTOR(dma1_channel7_handler) {
    if (i2c_owner == 2u) {
        i2c_dma_meter.enter();
        const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
        i2c_host_dma();
        if (i2c_watching) {
            i2c_longest(i2c_dma_max, t0);
        }
        i2c_dma_meter.leave();
        return;
    }
    (void)loop_tx_dma_vector();
}

/// USART2's receive channel under letter u: the circular ring's laps and
/// their half and full marks, whose true is the edge as the USART's.
BRIO_CH32_VECTOR(dma1_channel6_handler) {
    if (i2c_owner == 2u) {
        i2c_dma_meter.enter();
        const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
        i2c_host_dma();
        if (i2c_watching) {
            i2c_longest(i2c_dma_max, t0);
        }
        i2c_dma_meter.leave();
        return;
    }
    loop_rx_dma_vector();
}

BRIO_CH32_LEAF_VECTOR(usart2_handler) { loop_usart_vector(); }

/// The stimulus's slot on the CH32V303, where letter u declines and the
/// body is empty - the RC and VC retire the pair, the CB and RB have no
/// UART4: bound LEAF (the vector guard's candidate); nothing in the
/// CH32V203's vector table names it.
BRIO_CH32_LEAF_VECTOR(dma2_channel5_handler) { (void)stim_dma_vector<2, 5>(); }

BRIO_CH32_LEAF_VECTOR(uart4_handler) { stim_isr(); }

BRIO_CH32_VECTOR(dma1_channel2_handler) {
    spi_rx_meter.enter();
    spi_rx_vector();
    spi_rx_meter.leave();
}

BRIO_CH32_VECTOR(dma1_channel3_handler) {
    spi_tx_meter.enter();
    spi_tx_vector();
    spi_tx_meter.leave();
}

/// SPI1's own vector: the engined host's error line (SpiHost::error_isr()).
BRIO_CH32_VECTOR(spi1_handler) { spi_error_vector(); }

/// Letter i: I2C1 the host against the far end's target.
BRIO_CH32_VECTOR(i2c1_ev_handler) {
    i2c_meter.enter();
    const uint32_t t0 = (i2c_watching || i2c_tracing) ? Ruler::now() : 0u;
    if (i2c_tracing) {
        i2c_trace('H', t0, I2c<1>::status1());
    }
    i2c_host_event();
    if (i2c_watching) {
        i2c_longest(i2c_ev_max, t0);
    }
    i2c_meter.leave();
}
BRIO_CH32_VECTOR(i2c1_er_handler) {
    i2c_meter.enter();
    const uint32_t t0 = (i2c_watching || i2c_tracing) ? Ruler::now() : 0u;
    if (i2c_tracing) {
        i2c_trace('E', t0, I2c<1>::status1());
    }
    i2c_host_error();
    if (i2c_watching) {
        i2c_longest(i2c_er_max, t0);
    }
    i2c_meter.leave();
}
int main() {
    const bool clock_ok = SysClock::init();            // HSI x18 -> 144 MHz
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset of the runtime against the core's floor", tm_memory);
    bench.letter('p', "a print through the console against the wire", tp_print);
    bench.letter('t', "the tick's floor: one second of idle turns", tt_tick);
    bench.letter('d', "the DMA engines: copy, fill, a paced block, SPI1's engined write", td_dma);
    bench.letter('e', "the SPI host above the wire: polled, a request's price, the overrun oracle",
                 te_spi);
    bench.letter('u', "the serial transport on the crossed pair: transmit, receive, the edge", tu_uart<>);
    bench.letter('i', "the I2C host above the wire against a second chip: tenures, their fixed cost, the STOP's drain "
                      "(by name: it needs the far board)",
                 ti_i2c<>, false);

    // Guarded: print() BLOCKS until the transport accepts each byte, so
    // printing into a port that failed to come up would never return.
    if (!serial_ok) {
        for (;;) {
        }
    }
    brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL144" : "FAILED", " tick=",
                tick_ok ? "STK" : "FAILED", brio::crlf);
    banner();
    bench.prompt();

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            // Nothing typed: sleep as the kernel's loop does, re-checked
            // under the mask.
            Plat::CriticalSection cs;
            if (Serial::rx_pending() == 0u) {
                Plat::idle();
            }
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
