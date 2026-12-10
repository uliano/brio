// bench_stm32f4 - the benchmark skeleton on the STM32F4 (design/benchmark.md):
// the ruler checked, the instrument's own cost, the runtime's memory
// operations against the core's load/store floor, a print through the
// console against the wire, the tick's floor, and the DMA's engines. NOT
// A TEST: every line
// it prints is a number, `bench <op> n= wall= busy= irq= isr= rate= wire=
// x=` (util/bench.hpp), and a letter's verdicts say only that it ran -
// letter r's excepted, because a wrong ruler makes every other line wrong.
//
// THE RULER is the DWT's cycle counter (stm32f4/dwt.hpp over
// cortexm/dwt.hpp): HCLK cycles, one load from the private peripheral
// bus, enabled by this app at boot and again at the start of every letter
// (init() is idempotent, and a probe may have touched the unit since).
// Ruler::hz() is the app's Clock: 180 MHz on the F429ZI, the F446RE and
// the F469NI, 100 MHz on the F411CE - the rates test_stm32f4_platform runs
// at, the same Clock lines.
//
// THE SHAPE. No kernel: the prompt loop of test_stm32f4_platform, polling
// the console's receive ring. The platform the app names is
// BenchIdle<Stm32f4Platform<>, Ruler>, and letters r and t call its idle()
// directly, under its critical section, exactly as the kernel's
// idle_if_empty() would with nothing posted. The vectors bound - the
// console's USART, SysTick, letter d's three DMA streams and SPI1 - carry
// an IsrMeter (one for the console, one for the tick, one for the
// streams, one for SPI1): enter() its first statement, leave() its last,
// the driver's ISR body between them. irq and isr in every line are the
// meters' sums; letter d waits in the same idle turns.
//
// THE CONSOLE is the board's, as console.cpp binds it: USART2 on PA2/PA3
// (the Nucleo-F446RE's ST-LINK VCP), USART1 on PA9/PA10 (the
// STM32F429I-DISC1's VCP, the black pill's probe bridge), USART3 on
// PB10/PB11 (the 32F469IDISCOVERY's VCP); 115200 8N1, the plain transport
// (no DMA engine), rings of 64 and 256 bytes.
//
// What each letter prints:
//
//   r  THE RULER'S SELF-CHECK AND THE INSTRUMENT'S COST.
//      The counter is enabled (verdict), and DBGMCU_CR.DBG_SLEEP is printed
//      as found: a probe's connection sets it, and with it HCLK runs through
//      a Sleep (stm32f4/dwt.hpp). delay_us(clock, 999) is read on the ruler,
//      interrupts masked: verdicts "at least 999 us" and "at most 999 us
//      plus the wait's own instructions" (215 cycles, derived beside it) -
//      999 and not 1000, because cortexm/delay.hpp REFUSES a wait of one SysTick
//      period or more and returns at once, so 1000 would measure the
//      refusal. Then three lines, n=0 and wire=0, each the average of its
//      run, measured right after a tick edge so that no tick lands in it:
//        ruler   the cycles between two consecutive Ruler::now() reads (an
//                empty Stopwatch), over 1000 pairs: what every wall below
//                carries beyond its operation.
//        stamp   one enter() + leave() pair with nothing between, timed on
//                a Stopwatch over 1000 pairs of a meter of its own, each
//                pair fenced by compiler barriers so the meter's fields go
//                through memory as a handler's do: what one pair costs a
//                handler. The plain line after it says how many cycles an
//                empty pair RECORDS into its meter - subtract irq times that
//                from a line's isr to get the handlers' bodies.
//        window  one BenchIdle::idle() turn with nothing pending but the
//                tick, averaged over the turns of 100 ticks: wall is the
//                turn (the sleep included), irq and isr are the tick
//                handler the window HOLDS, and busy - isr is what an idle
//                turn costs of its own (the window's stamps, the critical
//                section, the loop's test).
//      And a verdict on the window run: its wall, 100 ticks of idle on the
//      ruler, is 100 ms within 1 per cent - the counter counts through the
//      WFI under the DBG_SLEEP printed above, or every busy below is wrong.
//      Then the CONTROL, window.dbg0 (or window.dbg1 on a board that came
//      up without a probe's bit): the same run with DBG_SLEEP the other
//      way, the bit put back after. Its wall says whether the count runs
//      through a Sleep that does not feed HCLK - stm32f4/dwt.hpp's open
//      question - and it is a number, not a verdict.
//
//   m  memcpy and memset of 1, 16, 256 and 4096 bytes between two static
//      word-aligned buffers in SRAM1, each the best of 8 runs on a
//      Stopwatch: the runtime's word path (rt/rt.cpp), the call included;
//      no idle and no interrupt expected, so busy = wall and irq is a tick
//      that landed. THE WIRE is the core's load/store floor: an LDM or STM
//      of N registers takes 1 + N cycles (DDI 0439B 3.3.1, table 3-1;
//      3.3.2: everything after the first element pipelines), so the core
//      moves at most a word a cycle - a copy, a load and a store a word, is
//      2 bytes a cycle, 2 x hz; a fill, a store a word, is 4 bytes a cycle,
//      4 x hz. The buffers are SRAM1, read and written at CPU speed with no
//      wait state (RM0390 2.2.3) over the core's S-bus (2.1.3); the loop's
//      instructions come from flash through the ART accelerator's cache.
//      Then the copy at 60 bytes (a printed line's run) and the copy
//      across alignments: memcpy.d1s0, memcpy.d0s1 and memcpy.d1s2, the
//      destination and the source that many bytes past a word, at every
//      size and at 60. Then strlen and memchr (the NUL within 64 bytes, as
//      print() asks, or within n + 1 past that) over strings of 15, 50 and
//      4096 bytes starting on a word and one past it (strlen.s1,
//      memchr.s1), against a load a word, 4 x hz. Last, write_bulk()'s
//      copy choice: its byte loop against memcpy over 1 to 128 bytes, both
//      ends aligned and the destination one past a word, cycles a copy.
//
//   p  print(console, s) of a static string of 1, 16, 256 and 4096 bytes,
//      then the wait for the transport to DRAIN: Uart::tx_idle(), the
//      transmit ring empty and the transmission-complete flag set (SR.TC -
//      RM0390 25.6.1: the last frame's stop bit is out). The counters
//      are read before the print and after the drain. THE WIRE is 115200
//      baud over ten bits a byte (8N1: a start bit, eight, a stop bit),
//      11520 bytes a second. busy ~ wall: print() spins on a full ring.
//      irq counts the USART's handlers (one a byte, the transport's shape:
//      no FIFO on this block, and one more that finds the ring dry and
//      disarms TXE) and the ticks that fell in the run.
//
//   l  A LINE PRINTED STRAIGHT TO THE CONSOLE, as a program under the
//      cooperative kernel prints one (print() to its transport, one
//      dispatch at a time, every line whole by construction): the
//      verdict-shaped line of the Rubato suite's writer letter, its four
//      texts and crlf, 60 bytes, the console drained first and the line
//      printed twice back to back - the first after the drain (cold) and
//      the second right behind it (warm) - in 16 runs, each print timed on
//      a Stopwatch with the counters read around it, the transport's
//      handler inside when it lands; then the transport's run alone, of 2
//      and of 60 bytes, warm and masked as that letter measures them. Each
//      bench line is the run of the least wall, and the plain line after
//      it says the least and the most wall of the 16. THE WIRE is the
//      console's: the print returns when the ring has the line, long
//      before it leaves, so x is far under 1 and says only that.
//
//   t  the tick's floor: one second - 1000 kernel ticks - of
//      BenchIdle::idle() turns with nothing else to do, the console
//      drained first. wall is the second on the ruler, irq the ticks, isr
//      the tick handler's cycles, busy the floor every program on this
//      timebase pays. n=0, wire=0.
//
//   d  THE DMA (stm32f4/dma.hpp), four operations:
//        copy   DmaCopyEngine on DMA2 stream 4: 16, 256 and 4096 bytes as
//               words between two 16-byte-aligned buffers in SRAM, polled
//               to the end with busy(), the best of 8. THE WIRE is one
//               beat a cycle of the DMA's clock, HCLK: a word a cycle, 4 x
//               hz. A line after the three sizes says the cycles per 100
//               bytes at the margin (the difference of the two larger
//               sizes) and the fixed cost of a block (the smallest, less
//               its bytes at that margin).
//        fill   the same, the source the engine reads at every beat being
//               a word in SRAM (fill_cell).
//        paced  256 words moved by TIM1's update request at 1 MHz (DMA2
//               stream 5, channel 6 - a cell of every manual's table), the
//               SOURCE the pacing timer's own counter read through
//               TIMx_DMAR with the burst base on CNT: each word is the
//               counter at its beat, so the spread of the 256 is the
//               jitter of the DMA's service against the pace, in ticks of
//               the timer's clock (HCLK on these boards). The thread
//               idles until the stream's completion; irq is that one
//               interrupt and the ticks, busy what the core spent. THE
//               WIRE is the pace: 4 bytes a microsecond.
//        spi.dma, spi.dma16
//               (the Nucleo-F446RE alone) an engined SpiHost request on
//               SPI1 - SCK PA5 (the LED's pad, released after), MISO PA6
//               floating on its pull-up, MOSI PA7 - DMA2 stream 3 out and
//               stream 2 in, channel 3: 16 and 256 frames of 8 and of 16
//               bits at SCK 22.5 and 5.625 MHz, on the engines - the
//               thread idling until the completion. THE WIRE is SCK / 8 bytes a
//               second; the line after each says wall minus the wire's
//               time - the request's fixed cost. Before them, one
//               DmaTxEngine block start alone on an idle stream. The data
//               of the frames is judged nowhere: no wire joins MOSI to
//               MISO here, and the time is the wire's either way.
//
//   e  THE SPI HOST ABOVE THE WIRE (the Nucleo-F446RE alone): the same
//      SPI1 pads as letter d, MISO floating, the ENGINELESS host first -
//      every request polled - and the bus's own loop against the wire.
//      Each operation the best of its runs:
//        spi.poll, spi.poll16
//               a polled WRITE of 16 and of 256 frames, 8 and 16 bits (tx
//               set, rx null: the host's transmit-only shape), at SCK 45,
//               22.5, 11.25 and 5.625 MHz (/2, /4, /8 and /16): wall
//               against the wire's time, the loop's own cost per frame
//               being what is above 1.00. THE WIRE is SCK / 8 bytes a
//               second. The line after each says the worst run's wall
//               and the worst status.
//        spi.poll.rx, spi.poll16.rx
//               the same requests with rx set too (the receive shape, one
//               frame in flight at every rate), the same line after; then
//               each shape's frame at every code from the two lengths (the
//               fixed part cancels): the transmit-only turn at /2 and the
//               receive loop's dead bus.
//        spi.frame
//               THE RECEIVE LOOP'S FRAME AGAINST THE WIRE, the table the
//               driver's document quotes: /4 to /256, 8 and 16 bits, modes
//               0 and 1, on SPI1 (MISO floating) and on SPI2 (APB1, the
//               wires to the desk partner, SCK and MOSI at medium; PB12 is
//               not driven, so the partner's select stays high and it is
//               not selected). 16 and 256 frames, the best of five runs,
//               each with interrupts masked (no handler in the figure, and
//               a polled request needs no vector), MEASURED FIRST AND PRINTED
//               AFTER: no console line beside a run.
//        refused
//               an asynchronous request on the same host: start() answers
//               at once, spi_rejected, the select never lowered (printed,
//               not timed).
//        spi.req
//               THE FIXED COST: polled requests of 1, 3 and 16 bytes at
//               /16 - a command byte with D/C low and 0, 2 or 15 data
//               bytes with D/C high, rx null, the select on PC0 and D/C
//               on PC1 (two spare pads of this board, on no recorded
//               wire) - and the line after each says wall minus the
//               wire's cycles: the price of a DCS command.
//        spi.req.e, spi.poll.e, spi.poll.rx.e
//               the same requests, and 256 frames written and read
//               polled at /2 and /4, over letter d's ENGINED host: a polled
//               request runs the same loops there, no completion (irq 0).
//        spi.async, spi.async.rx
//               THE TWO WAYS' FIXED COSTS on the engined host: 64 frames of
//               8 bits at /16, written and read, on the engines and polled
//               (spi.e.poll16 and spi.e.poll64, .rx) through the same call:
//               E is the least busy of the first's runs, F the polled
//               wall's fixed part - the two polled lengths extrapolated to
//               no frames, the frames' own time falling out - and E - F,
//               the ruler's own cycles cancelling, printed for a read and a
//               write. The page turns them into the length from which the
//               engines cost the core less, at each rate.
//
//   i  THE I2C HOST ABOVE THE WIRE (the STM32F429I-DISC1 and the
//      Nucleo-F446RE; declined by name elsewhere). On the DISC1: I2C3 on
//      PA8/PC9 against the board's STMPE811 at 0x41 - the one device the
//      board puts on that bus - through the engineless host (the pump) and
//      the host with DMA1 streams 4 and 2 on channel 3 (the engines, every
//      Request naming `dma`),
//      ISR-style, the thread idling until the completion, each line the
//      best of 8 at 100 and 400 kHz (DUTY 2; this block has no Fm+):
//        i2c.write      1, 2, 16 and 255 bytes (and 3, last): SYS_CTRL2's
//                       index, its reset value, then zeros into the
//                       registers after it (the device's soft reset puts
//                       every one back at the letter's end, and the letter
//                       checks CHIP_ID)
//        i2c.wr         the register read: the index, a repeated START, 1,
//                       2, 16 and 255 bytes - the STMPE811 answers a read
//                       no write opened with a NACK on its address
//                       (measured, printed once), so a plain read is
//                       measured through this shape alone
//        i2c.probe      the address alone, 0x41 (ACK) and 0x42 (NACK)
//      irq and isr are the I2C vectors' alone (events, errors, the two
//      streams); busy is every meter's. THE WIRE is the tenure's own time
//      at the SCL period MEASURED on the pad: the clock pad's input buffer
//      polled through a 255-byte register read on the engines, its rising
//      edges counted over 240 data bytes (every clock of them, the
//      acknowledges included). A START and each repeated START count a
//      period, the address and each byte nine; the STOP is not counted,
//      because the engine completes when it REQUESTS the STOP. The line
//      after each says wall minus that wire - THE FIXED COST - and what
//      start() took on a quiet bus. Then, per speed:
//        per byte       the pump's handler cycles and entries per byte,
//                       the margin between the 16- and the 255-byte rows
//        i2c.stop       start() called the moment a write, a read and a
//                       register read completed, as an arbiter's dispatch
//                       calls the next tenure: what it spends waiting for
//                       the last STOP to leave, against a quiet bus
//      and, last, the longest single entry of each vector, watched in a
//      pass of its own (its two extra ruler reads would sit inside every
//      other line's isr).
//      On the Nucleo-F446RE, the SELF-LINK: I2C1 on PB8/PB9 and FMPI2C1
//      on PC6/PC7, joined by the bench's two wires with a 2.2 kOhm pull-up
//      on each line, each block the host in turn - I2C1 through the pump
//      and DMA1 streams 6 and 0 on channel 1, FMPI2C1 (rows suffixed
//      .fmp) through the pump and streams 5 and 2 on channel 2 - and the
//      other the target at 0x3A SERVED FROM ITS OWN VECTORS on the same
//      core (a byte sink, and a pattern source restarting at each address
//      match; its entries metered apart, the instrument's share of the
//      wall), the plain reads i2c.read of 1, 2, 16 and 255 bytes measured
//      too, and every tenure's bytes checked at both ends. The SCL period
//      is measured on PB8 for each host, i2c.stop for I2C1's.
//
// THE COST OF THE INSTRUMENT, and how the reader subtracts it: every
// line is RAW. A wall carries one ruler read (letter r's `ruler`); an isr
// carries what each stamp pair records (the plain line after `stamp`) once
// per irq; a busy carries the stamp pairs' whole cost (`stamp`) once per
// irq and the window's own cost (`window`'s busy - isr) once per idle turn.
// Two seams stay open (design/benchmark.md): the hardware's entry and exit
// of a handler is outside the stamps, and a handler that lands between
// P::idle()'s return and the window's close counts in both.
//
// NOTHING TO WIRE. Connect at 115200 8N1; `z` runs every letter.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <array>
#include <span>
#include <string_view>

#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/dwt.hpp"
#if defined(STM32F446xx)
#include "stm32f4/fmpi2c.hpp"
#endif
#include "stm32f4/i2c.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/spi.hpp"
#include "stm32f4/tim.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#if defined(STM32F411xE)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 25'000'000>;
#elif defined(STM32F429xx) || defined(STM32F469xx)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;
#else
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
#endif
constexpr SysClock clock;

namespace {

using namespace brio;

#if defined(STM32F429xx)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#elif defined(STM32F469xx)
constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
constexpr uint8_t console_instance = 3;
#elif defined(STM32F411xE)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#else
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
#endif

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

constexpr uint32_t console_baud = 115200;
/// 8N1: a start bit, eight data bits, a stop bit.
constexpr uint32_t console_wire_bps = console_baud / 10u;

/// The ruler: the DWT's cycle counter at the app's clock. Its now() is
/// one load, so the shared waits (util/test_wait.hpp) take it inlined at
/// no cost beyond the load.
struct Ruler {
    [[gnu::always_inline]] static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

using P = Stm32f4Platform<>;
using Idle = BenchIdle<P, Ruler>;
using Meter = IsrMeter<Ruler, Idle>;

Meter usart_meter;   ///< the console's vector
Meter tick_meter;    ///< SysTick
Meter probe_meter;   ///< letter r's stamp run: no vector touches it
Meter dma_meter;     ///< letter d's DMA streams
Meter loop_meter;    ///< letter u's USART6 vector
Meter loop_dma_meter;   ///< letter u's two DMA streams
Meter i2c_meter;        ///< letter i's two I2C3 vectors (events, errors)
Meter i2c_dma_meter;    ///< letter i's two DMA1 streams
Meter i2c_peer_meter;   ///< letter i's target on the Nucleo's self-link: the instrument

/// letter d's engines.
using Copier = DmaCopyEngine<2, 4>;
using PacedRx = DmaRxEngine<2, 5, 6, uint32_t>;
// Armed by hand on TIM1's update: the bench claims the stream for it
// (util/dma_owner.hpp) - by its number, so that the claim instantiates
// nothing ahead of the engine's own first use.
static_assert(dma_claim<DmaSlotId<2, 5>, DmaOwner<DmaPeriph::tim, 1, DmaSignal::update>>);
#if defined(STM32F446xx)
constexpr SpiPins spi1_pins{.sck = {'A', 5, PinFunction::af5},
                            .miso = {'A', 6, PinFunction::af5},
                            .mosi = {'A', 7, PinFunction::af5}};
using SpiTx = DmaTxEngine<2, 3, 3, uint16_t>;
using SpiRx = DmaRxEngine<2, 2, 3, uint16_t>;
using FastSpi = SpiHost<1, spi1_pins, SpiTx, SpiRx>;
/// letter e's host: the same instance and pads with no engine, so every
/// request runs polled and an asynchronous one is refused.
using PollSpi = SpiHost<1, spi1_pins>;
/// letter e's frame table on APB1: SPI2 on the wires to the desk partner.
constexpr SpiPins spi2_pins{.sck = {'B', 13, PinFunction::af5},
                            .miso = {'B', 14, PinFunction::af5},
                            .mosi = {'B', 15, PinFunction::af5}};
using PollSpi2 = SpiHost<2, spi2_pins>;
using ReqCs = Pin<'C', 0>;   ///< letter e's select
using ReqDc = Pin<'C', 1>;   ///< letter e's D/C
#endif
volatile bool paced_done = false;
volatile bool spi_done = false;

TestBench<Serial> bench;

constexpr uint32_t sizes[] = {1, 16, 256, 4096};

/// The memory operations' buffers: static, in SRAM1, word-aligned, with
/// four bytes past the largest run for the rows that start one off a word.
alignas(4) uint8_t src_buffer[4096 + 4];
alignas(4) uint8_t dst_buffer[4096 + 4];

/// letter p's text: 4096 printable characters and no line break, so a
/// run of n bytes is the last n of it.
constexpr auto print_pattern = [] {
    std::array<char, 4097> a{};
    for (uint32_t i = 0; i < 4096u; ++i) {
        a[i] = static_cast<char>('a' + i % 26u);
    }
    a[4096] = '\0';
    return a;
}();

BenchCounters counters() {
    return bench_counters<Idle>(usart_meter, tick_meter, dma_meter, loop_meter, loop_dma_meter,
                                i2c_meter, i2c_dma_meter, i2c_peer_meter);
}

/// A compiler barrier: memory is what the code says it is on both sides.
[[gnu::always_inline]] inline void fence() { asm volatile("" ::: "memory"); }

/// Wait for the console to fall silent: the ring empty and the last
/// frame's stop bit out (tx_idle() reads SR.TC as well as the ring).
/// Bounded at a second, some forty-five times what a full 256-byte ring
/// takes at 115200; false if it ran out. Letter p times the drain itself
/// and reports a false; elsewhere a wedged console only lengthens the
/// lines that follow, so the callers drop the answer.
bool console_drain() { return brio::console_drain<Ruler, Serial>(1'000'000); }

/// Return right after a tick: a short run started here sees none. A tick
/// is a millisecond; five is the time-out, and a tick that stopped is the
/// dead timebase every idle line after this one reads (letter r's window
/// verdict judges it), so the answer is dropped.
void tick_edge() {
    const uint32_t t = Ticker::ticks();
    (void)brio::wait_until<Ruler>([t] { return Ticker::ticks() != t; }, 5'000);
}

/// Idle turns, as the kernel takes them with nothing posted, until `ticks`
/// kernel ticks have passed.
void idle_for(uint32_t ticks) {
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < ticks) {
        Idle::CriticalSection cs;
        Idle::idle();
    }
}

/// x / n rounded to nearest; n is never zero here.
constexpr uint32_t average(uint32_t x, uint32_t n) { return (x + n / 2u) / n; }

/// The start of every letter: the ruler on (a probe may have been here).
void ruler_on() { (void)CycleCounter::init(); }

/// The idle turns of 100 kernel ticks, the console drained and the run
/// started on a tick edge: the totals, and how many turns they cover.
struct WindowRun {
    BenchSample all;
    uint32_t turns;
};

WindowRun window_run() {
    (void)console_drain();
    tick_edge();
    const uint32_t turns0 = Idle::idle_turns();
    const BenchCounters c0 = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    idle_for(100u);
    const uint32_t wall = sw.elapsed();
    const BenchCounters c1 = counters();
    return {bench_sample(wall, c0, c1), Idle::idle_turns() - turns0};
}

/// One turn's share of a window run, every field rounded to nearest.
BenchSample per_turn(const WindowRun& w) {
    return {average(w.all.wall, w.turns), average(w.all.busy, w.turns), average(w.all.irq, w.turns),
            average(w.all.isr, w.turns)};
}

// =============================================================================
// r - the ruler's self-check and the instrument's cost
// =============================================================================
void tr_ruler() {
    const bool counting = CycleCounter::init();
    print(serial, "  DWT CYCCNT ", counting ? "counting" : "NOT COUNTING", ", hz=", Ruler::hz(),
          ", DBGMCU_CR.DBG_SLEEP=", Pwr::debug_in_sleep() ? 1 : 0, crlf);
    bench.verdict("the DWT's cycle counter is implemented and enabled", counting);

    // delay_us against the ruler: 999 us, the longest wait the core
    // stratum's delay serves (a whole SysTick period is refused).
    // Masked, because a handler that lands in the wait's last turn would
    // lengthen it by its own cost, which no document gives: delay_us() is
    // callable masked (pure VAL reads), the DWT counts there, and the one
    // tick that falls due in 999 us waits pending and is served after.
    (void)console_drain();
    const uint32_t due = static_cast<uint32_t>(static_cast<uint64_t>(Ruler::hz()) * 999u / 1'000'000u);
    // The overrun, derived from the release listing: delay_us() sums VAL
    // deltas, so the first VAL read to the last spans the count itself,
    // at least `due` (the rate's ceiling in cycles a microsecond, exact
    // at 180 and 100 MHz) and short of `due` plus one turn of its loop. Beyond the count
    // the span holds the instructions before the first VAL read (18: the
    // call, the push, the checks), one turn (11) and the way out after the
    // last (13): 42 instructions, each at most 4 cycles (1 and a full
    // pipeline refill of 3, the most any costs on the Cortex-M4, DDI 0439B
    // 3.3.1; push and pop 5 and 8), plus an ART miss of 6 cycles (5 wait
    // states and the fetch) on each of the 7 flash lines the path touches:
    // 168 + 5 + 42 = 215 cycles.
    constexpr uint32_t delay_overrun = 215;
    Stopwatch<Ruler> sw;
    bool served = false;
    uint32_t took = 0;
    {
        const InterruptGuard masked;
        sw.start();
        served = delay_us(clock, 999u);
        took = sw.elapsed();
    }
    print(serial, "  delay_us(999) ", served ? "served" : "REFUSED", " in ", took, " cycles, ", due,
          " due, ", due + delay_overrun, " at most", crlf);
    bench.verdict("delay_us(999) reads at least 999 us on the ruler", took >= due);
    bench.verdict("and at most 999 us plus the wait's own instructions (215 cycles, the "
                  "arithmetic beside it)", took <= due + delay_overrun);

    // ruler: an empty Stopwatch, a thousand times.
    (void)console_drain();
    tick_edge();
    BenchCounters c0 = counters();
    uint32_t sum = 0;
    for (uint16_t i = 0; i < 1000u; ++i) {
        const uint32_t a = Ruler::now();
        const uint32_t b = Ruler::now();
        sum += b - a;
    }
    BenchCounters c1 = counters();
    bench_line(serial, "ruler", 0, bench_sample(average(sum, 1000u), c0, c1), Ruler::hz(), 0);

    // stamp: an empty enter() + leave() pair, a thousand times.
    (void)console_drain();
    tick_edge();
    const uint32_t recorded0 = probe_meter.cycles();
    c0 = counters();
    sw.start();
    for (uint16_t i = 0; i < 1000u; ++i) {
        fence();
        probe_meter.enter();
        fence();
        probe_meter.leave();
    }
    const uint32_t stamps = sw.elapsed();
    c1 = counters();
    const uint32_t recorded = probe_meter.cycles() - recorded0;
    bench_line(serial, "stamp", 0, bench_sample(average(stamps, 1000u), c0, c1), Ruler::hz(), 0);
    print(serial, "  an empty pair records ", average(recorded, 1000u),
          " cycles into its meter: subtract irq x that from isr", crlf);

    // window: the idle turns of 100 ticks, DBG_SLEEP as found.
    const bool dbg_sleep = Pwr::debug_in_sleep();
    const WindowRun found = window_run();
    bench_line(serial, "window", 0, per_turn(found), Ruler::hz(), 0);
    print(serial, "  ", found.turns, " turns in 100 ticks: wall ", found.all.wall, " busy ",
          found.all.busy, " irq ", found.all.irq, " isr ", found.all.isr, crlf);
    const uint32_t tenth = Ruler::hz() / 10u;
    bench.verdict("the ruler counts through idle(): 100 ticks read 100 ms within 1 per cent",
                  found.all.wall >= tenth - tenth / 100u && found.all.wall <= tenth + tenth / 100u);

    // The control: the same run with DBG_SLEEP the other way, then the bit
    // put back - whether the count runs through a Sleep without the probe's
    // bit is this family's open question (stm32f4/dwt.hpp).
    Pwr::debug_in_sleep(!dbg_sleep);
    const WindowRun other = window_run();
    Pwr::debug_in_sleep(dbg_sleep);
    bench_line(serial, dbg_sleep ? "window.dbg0" : "window.dbg1", 0, per_turn(other), Ruler::hz(), 0);
    print(serial, "  with DBG_SLEEP=", dbg_sleep ? 0 : 1, ", 100 ticks read ", other.all.wall,
          " cycles on the ruler, ", tenth, " in 100 ms", crlf);

    bench.verdict("ran", true);
}

// =============================================================================
// m - the runtime's memcpy and memset against the core's load/store floor
// =============================================================================
enum class MemOp : uint8_t { copy, fill };

/// The best of 8 runs of one operation over `n` bytes; the operation is a
/// template argument, so no branch sits inside the measured span.
template <MemOp op>
BenchSample memory_best_of_8(uint32_t n) {
    BenchSample best{UINT32_MAX, 0, 0, 0};
    for (uint8_t run = 0; run < 8u; ++run) {
        uint32_t len = n;
        asm volatile("" : "+r"(len));   // a run-time length: the runtime's call, never a builtin's expansion
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        fence();
        if constexpr (op == MemOp::copy) {
            memcpy(dst_buffer, src_buffer, len);
        } else {
            memset(dst_buffer, 0x5A, len);
        }
        fence();
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        if (w < best.wall) {
            best = bench_sample(w, c0, c1);
        }
    }
    return best;
}

/// The best of 8 runs of `op`, timed as memory_best_of_8 times its own.
template <typename Op>
BenchSample best_of_8_op(Op op) {
    BenchSample best{UINT32_MAX, 0, 0, 0};
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        fence();
        op();
        fence();
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        if (w < best.wall) {
            best = bench_sample(w, c0, c1);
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
/// The scans' lengths: two of the writer's texts and letter p's longest.
constexpr uint32_t scan_sizes[] = {15, 50, 4096};
volatile size_t scan_sink = 0;

/// One copy of `n` bytes from src_buffer + so to dst_buffer + dof.
BenchSample copy_at(uint32_t n, uint32_t dof, uint32_t so) {
    return best_of_8_op([n, dof, so] {
        uint8_t* d = dst_buffer + dof;
        const uint8_t* s = src_buffer + so;
        uint32_t len = n;
        asm volatile("" : "+r"(len), "+r"(d), "+r"(s));   // a run-time call, never a builtin's expansion
        memcpy(d, s, len);
    });
}

/// strlen and memchr over a string of n bytes starting `off` past a word:
/// non-zero bytes and a NUL at n. memchr is asked for the NUL within 64
/// bytes, as print() asks it, or within n + 1 past that.
void scan_lines(uint32_t off, const char* strlen_op, const char* memchr_op) {
    const uint32_t scan_wire = 4u * Ruler::hz();   // a load a word: 4 bytes a cycle
    for (const uint32_t n : scan_sizes) {
        for (uint32_t i = 0; i < n; ++i) {
            src_buffer[off + i] = static_cast<uint8_t>(0x80u | (i * 7u + 1u));
        }
        src_buffer[off + n] = 0u;
        const BenchSample a = best_of_8_op([off] {
            const char* p = reinterpret_cast<const char*>(src_buffer + off);
            asm volatile("" : "+r"(p));
            scan_sink = strlen(p);
        });
        bench_line(serial, strlen_op, n, a, Ruler::hz(), scan_wire);
        (void)console_drain();
        const uint32_t bound = n < 64u ? 64u : n + 1u;
        const BenchSample b = best_of_8_op([off, bound] {
            const void* p = src_buffer + off;
            uint32_t len = bound;
            asm volatile("" : "+r"(p), "+r"(len));
            scan_sink = reinterpret_cast<size_t>(memchr(p, 0, len));
        });
        bench_line(serial, memchr_op, n, b, Ruler::hz(), scan_wire);
        (void)console_drain();
    }
}

/// write_bulk()'s choice measured: its byte loop against memcpy over k
/// bytes, both ends word-aligned and the destination one past a word, 64
/// copies a sample, the best of 8, the empty loop's cycles taken off.
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
uint32_t time_byte_loop(uint32_t off_dst, uint32_t k) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        const uint8_t* from = src_buffer;
        uint8_t* to = dst_buffer + off_dst;
        uint8_t* const end = to + k;
        do {
            *to++ = *from++;
        } while (to != end);
        fence();
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_memcpy(uint32_t off_dst, uint32_t k) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        uint32_t len = k;
        asm volatile("" : "+r"(len));
        memcpy(dst_buffer + off_dst, src_buffer, len);
        fence();
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_empty() {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        fence();
    }
    return Ruler::now() - t0;
}

void copy_crossover_lines() {
    uint32_t empty = UINT32_MAX;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t e = time_empty();
        empty = e < empty ? e : empty;
    }
    print(serial, "  write_bulk's copy, cycles a copy (byte loop / memcpy), aligned and dst+1:", crlf);
    for (const uint32_t k : {1u, 2u, 4u, 8u, 12u, 16u, 20u, 24u, 32u, 48u, 64u, 128u}) {
        uint32_t best[4] = {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint32_t r[4] = {time_byte_loop(0, k), time_memcpy(0, k), time_byte_loop(1, k),
                                   time_memcpy(1, k)};
            for (uint8_t j = 0; j < 4u; ++j) {
                best[j] = r[j] < best[j] ? r[j] : best[j];
            }
        }
        print(serial, "  copy n=", k, ": aligned ", (best[0] - empty) / 64u, " / ", (best[1] - empty) / 64u,
              "   dst+1 ", (best[2] - empty) / 64u, " / ", (best[3] - empty) / 64u, crlf);
        (void)console_drain();
    }
}

void tm_memory() {
    ruler_on();
    for (uint32_t i = 0; i < sizeof(src_buffer); ++i) {
        src_buffer[i] = static_cast<uint8_t>(i);
    }
    (void)console_drain();
    const uint32_t copy_wire = 2u * Ruler::hz();   // a load and a store a word: 2 bytes a cycle
    const uint32_t fill_wire = 4u * Ruler::hz();   // a store a word: 4 bytes a cycle
    for (const uint32_t n : sizes) {
        const BenchSample s = memory_best_of_8<MemOp::copy>(n);
        bench_line(serial, "memcpy", n, s, Ruler::hz(), copy_wire);
        (void)console_drain();
    }
    bench_line(serial, "memcpy", line_run_bytes, copy_at(line_run_bytes, 0, 0), Ruler::hz(), copy_wire);
    (void)console_drain();
    for (const CopyAlignment& a : copy_alignments) {
        for (const uint32_t n : sizes) {
            bench_line(serial, a.op, n, copy_at(n, a.dst, a.src), Ruler::hz(), copy_wire);
            (void)console_drain();
        }
        bench_line(serial, a.op, line_run_bytes, copy_at(line_run_bytes, a.dst, a.src), Ruler::hz(), copy_wire);
        (void)console_drain();
    }
    for (const uint32_t n : sizes) {
        const BenchSample s = memory_best_of_8<MemOp::fill>(n);
        bench_line(serial, "memset", n, s, Ruler::hz(), fill_wire);
        (void)console_drain();
    }
    scan_lines(0, "strlen", "memchr");
    scan_lines(1, "strlen.s1", "memchr.s1");
    copy_crossover_lines();
    bench.verdict("ran", true);
}

// =============================================================================
// p - a print through the console, to the wire's end
// =============================================================================
void tp_print() {
    ruler_on();
    for (const uint32_t n : sizes) {
        const char* text = print_pattern.data() + (4096u - n);
        (void)console_drain();
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        print(serial, text);
        const bool drained = console_drain();
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        print(serial, crlf);
        if (!drained) {
            print(serial, "  the console did not drain within a second", crlf);
        }
        bench_line(serial, "print", n, bench_sample(w, c0, c1), Ruler::hz(), console_wire_bps);
    }
    bench.verdict("ran", true);
}

// =============================================================================
// l - a line printed straight to the console
// =============================================================================
/// The Rubato suite writer letter's line: "  cost  <50 characters>" and
/// CRLF, 60 bytes on the wire, in four texts and the end.
const char* const line_name = "the ruler reads delay_us(999) at least hz x 999 us";
/// The same 60 bytes as one run.
const char line_run[] = "  cost  the ruler reads delay_us(999) at least hz x 999 us\r\n";
static_assert(sizeof line_run == 61u, "the line is 60 bytes and its NUL");

/// The run of the least wall among a letter's runs, and the most wall.
struct LeastRun {
    BenchSample best{0xFFFF'FFFFu, 0, 0, 0};
    uint32_t most = 0;
    void add(const BenchSample& m) {
        if (m.wall < best.wall) {
            best = m;
        }
        most = m.wall > most ? m.wall : most;
    }
};

void line_report(const char* op, uint32_t n, const LeastRun& r) {
    bench_line(serial, op, n, r.best, Ruler::hz(), console_wire_bps);
    print(serial, "  ", op, " over 16 runs: wall ", r.best.wall, "..", r.most, crlf);
}

void tl_line() {
    ruler_on();
    LeastRun cold;
    LeastRun warm;
    LeastRun two;
    LeastRun sixty;
    for (int i = 0; i < 16; ++i) {
        (void)console_drain();
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        print(serial, "  ", "cost", "  ", line_name, crlf);
        uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        sw.start();
        print(serial, "  ", "cost", "  ", line_name, crlf);
        const uint32_t w2 = sw.elapsed();
        const BenchCounters c2 = counters();
        cold.add(bench_sample(w, c0, c1));
        warm.add(bench_sample(w2, c1, c2));
        // The transport's run alone, warm and masked: the second of two.
        (void)console_drain();
        for (uint32_t k = 0; k < 2u; ++k) {
            P::CriticalSection cs;
            const BenchCounters d0 = counters();
            sw.start();
            print(serial, std::string_view("  ", 2));
            w = sw.elapsed();
            const BenchCounters d1 = counters();
            sw.start();
            print(serial, std::string_view(line_run, 60));
            const uint32_t w60 = sw.elapsed();
            const BenchCounters d2 = counters();
            if (k == 1u) {
                two.add(bench_sample(w, d0, d1));
                sixty.add(bench_sample(w60, d1, d2));
            }
        }
        print(serial, crlf);
    }
    line_report("line.cold", 60, cold);
    line_report("line.warm", 60, warm);
    line_report("run.2", 2, two);
    line_report("run.60", 60, sixty);
    bench.verdict("ran", true);
}

// =============================================================================
// t - the tick's floor
// =============================================================================
void tt_tick() {
    ruler_on();
    (void)console_drain();
    tick_edge();
    const BenchCounters c0 = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    idle_for(1000u);
    const uint32_t w = sw.elapsed();
    const BenchCounters c1 = counters();
    bench_line(serial, "tick", 0, bench_sample(w, c0, c1), Ruler::hz(), 0);
    bench.verdict("ran", true);
}

// =============================================================================
// d - the DMA: copy and fill, a paced transfer, an engined SPI request
// =============================================================================

/// The source and destination of the memory-to-memory runs: their own,
/// sixteen-byte aligned so both ports may burst (RM0390 9.3.12: a burst
/// must not cross a 1 KB boundary, which a 16-byte burst from a 16-byte
/// boundary never does).
alignas(16) uint8_t dma_src[4096];
alignas(16) uint8_t dma_dst[4096];

/// The fill's cell: a word in SRAM the stream reads at every beat.
alignas(4) uint32_t fill_cell = 0x5A5A5A5Au;

/// The paced run's 256 words: the pacing timer's own counter, one read a
/// request - so each word IS the latency of its beat.
alignas(4) volatile uint32_t stamps[256];

#if defined(STM32F446xx)
alignas(2) uint8_t spi_out[512];
alignas(2) volatile uint8_t spi_in[512];
#endif

/// The best of 8 runs of a copy or a fill of `n` bytes, polled to its end.
template <bool fill>
BenchSample dma_best_of_8(uint32_t n, bool& ok) {
    BenchSample best{UINT32_MAX, 0, 0, 0};
    ok = true;
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        fence();
        bool started = false;
        if constexpr (fill) {
            started = Copier::fill(reinterpret_cast<uint32_t*>(dma_dst), &fill_cell, n / 4u);
        } else {
            started = Copier::copy(reinterpret_cast<uint32_t*>(dma_dst),
                                   reinterpret_cast<const uint32_t*>(dma_src), n / 4u);
        }
        // A 4 KB block is about a thousand beats; 1 ms is the time-out, and
        // a block that never ends is reported as one that did not land.
        if (!brio::wait_until<Ruler>([] { return !Copier::busy(); }, 1'000)) {
            started = false;
        }
        fence();
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        if (!started) {
            ok = false;
        }
        if (w < best.wall) {
            best = bench_sample(w, c0, c1);
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t want = fill ? static_cast<uint8_t>(0x5A) : dma_src[i];
        if (dma_dst[i] != want) {
            ok = false;
            break;
        }
    }
    return best;
}

/// Wait in the idle path, as the kernel would with nothing posted, until
/// `done` rises; bounded at a second of ticks.
void idle_until_set(volatile bool& done) {
    const uint32_t t0 = Ticker::ticks();
    while (!done && Ticker::ticks() - t0 < 1000u) {
        Idle::CriticalSection cs;
        if (!done) {
            Idle::idle();
        }
    }
}

void td_dma() {
    ruler_on();
    for (uint32_t i = 0; i < sizeof(dma_src); ++i) {
        dma_src[i] = static_cast<uint8_t>(i * 7u + 3u);
    }
    Dma<2>::init();
    Copier::arm(DmaPriority::very_high);
    (void)console_drain();

    // copy and fill: the wire is one beat a cycle of the DMA's clock (HCLK),
    // a word beat on these aligned buffers - four bytes a cycle.
    const uint32_t dma_wire = 4u * Ruler::hz();
    constexpr uint32_t dma_sizes[3] = {16u, 256u, 4096u};
    uint32_t walls[2][3] = {};
    for (uint8_t op = 0; op < 2u; ++op) {
        for (uint8_t k = 0; k < 3u; ++k) {
            bool ok = false;
            const BenchSample s = op == 0u ? dma_best_of_8<false>(dma_sizes[k], ok)
                                           : dma_best_of_8<true>(dma_sizes[k], ok);
            walls[op][k] = s.wall;
            bench_line(serial, op == 0u ? "copy" : "fill", dma_sizes[k], s, Ruler::hz(), dma_wire);
            if (!ok) {
                print(serial, "  the block did NOT land byte-exact", crlf);
            }
            (void)console_drain();
        }
    }
    for (uint8_t op = 0; op < 2u; ++op) {
        // The margin from the difference of two sizes, the fixed cost from
        // the smallest: cycles per hundred bytes, to keep the arithmetic whole.
        const uint32_t per100 = (walls[op][2] - walls[op][1]) * 100u / (4096u - 256u);
        const uint32_t fixed = walls[op][0] - per100 * 16u / 100u;
        print(serial, "  ", op == 0u ? "copy" : "fill", ": ", per100, " cycles per 100 bytes at the margin, a fixed ",
              fixed, " cycles a block (start to completion, the ruler's read included)", crlf);
    }

    // paced: TIM1's update request at 1 MHz moves the timer's own counter
    // (through TIMx_DMAR with the burst base on CNT) into 256 words.
    using Pacer = Tim<1>;
    Pacer::init();
    Pacer::set_prescaler(0);
    const uint32_t tick_hz = Pacer::clock_hz(clock);
    (void)Pacer::set_period(tick_hz / 1'000'000u - 1u);
    Pacer::update();
    (void)Pacer::dma_burst(TimBurstBase::cnt, 1);
    for (uint16_t i = 0; i < 256u; ++i) {
        stamps[i] = 0xFFFFFFFFu;
    }
    PacedRx::arm(Pacer::dmar_address(), DmaPriority::very_high);
    Pacer::interrupts(Pacer::update_dma, true);
    paced_done = false;
    const bool armed = PacedRx::start(std::span<uint32_t>(const_cast<uint32_t*>(stamps), 256));
    (void)console_drain();
    tick_edge();
    const BenchCounters p0 = counters();
    Stopwatch<Ruler> psw;
    psw.start();
    Pacer::enable(true);
    idle_until_set(paced_done);
    const uint32_t pwall = psw.elapsed();
    const BenchCounters p1 = counters();
    Pacer::enable(false);
    Pacer::interrupts(Pacer::update_dma, false);
    Pacer::dma_burst_off();
    PacedRx::stop();
    Pacer::release();
    uint32_t lo = UINT32_MAX;
    uint32_t hi = 0;
    for (uint16_t i = 0; i < 256u; ++i) {
        const uint32_t v = stamps[i];
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
    }
    bench_line(serial, "paced", 1024u, bench_sample(pwall, p0, p1), Ruler::hz(), 4'000'000u);
    print(serial, "  ", armed ? "armed" : "REFUSED", ", ", paced_done ? "completed" : "NOT COMPLETED",
          "; the 256 beats read the counter ", lo, "..", hi, " ticks of ", tick_hz,
          " Hz after their update: a jitter of ", hi - lo, crlf);

#if defined(STM32F446xx)
    // spi.dma: SPI1 on PA5/PA6/PA7 with MISO floating (its pull-up), the
    // data phase on DMA2 streams 3 (out) and 2 (in), channel 3, ISR style.
    for (uint16_t i = 0; i < sizeof(spi_out); ++i) {
        spi_out[i] = static_cast<uint8_t>(i);
    }
    Dma<2>::init();
    // One block start on an idle stream, the engine's verb alone: SPI1's
    // gate is closed, so no request reaches the stream and it waits.
    SpiTx::arm(Spi<1>::data_address());
    uint32_t start_best = UINT32_MAX;
    for (uint8_t run = 0; run < 8u; ++run) {
        Stopwatch<Ruler> sw;
        sw.start();
        const bool started = SpiTx::start(std::span<const uint8_t>(spi_out, 16));
        const uint32_t w = sw.elapsed();
        SpiTx::stop();
        if (started && w < start_best) {
            start_best = w;
        }
    }
    print(serial, "  one block start (DmaTxEngine::start, 16 bytes, an idle stream): ", start_best,
          " cycles, the ruler's read included", crlf);
    (void)FastSpi::init(clock);
    const SpiClock rates[2] = {SpiClock::div4, SpiClock::div16};
    const SpiDataSize widths[2] = {SpiDataSize::bits8, SpiDataSize::bits16};
    const uint16_t counts[2] = {16u, 256u};
    for (const SpiDataSize bits : widths) {
        for (const SpiClock rate : rates) {
            const uint32_t wire = FastSpi::sck_hz(rate) / 8u;
            for (const uint16_t frames : counts) {
                FastSpi::Request r{};
                r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
                r.rx = lend<Lease::reply>(const_cast<uint8_t*>(spi_in));
                r.len = frames;
                r.clock = rate;
                r.mode = SpiMode::mode0;
                r.bits = bits;
                r.engine = SpiEngine::dma;
                BenchSample best{UINT32_MAX, 0, 0, 0};
                bool all_done = true;
                for (uint8_t run = 0; run < 5u; ++run) {   // the first one applies the rate
                    (void)console_drain();
                    tick_edge();
                    spi_done = false;
                    const BenchCounters c0 = counters();
                    Stopwatch<Ruler> sw;
                    sw.start();
                    const bool sync = FastSpi::start(r);
                    if (!sync) {
                        idle_until_set(spi_done);
                    }
                    const uint32_t w = sw.elapsed();
                    const BenchCounters c1 = counters();
                    if (!sync && !spi_done) {
                        all_done = false;
                    }
                    if (run != 0u && w < best.wall) {
                        best = bench_sample(w, c0, c1);
                    }
                }
                const uint32_t bytes = bits == SpiDataSize::bits16 ? 2u * frames : frames;
                bench_line(serial, bits == SpiDataSize::bits16 ? "spi.dma16" : "spi.dma", bytes, best,
                           Ruler::hz(), wire);
                const uint32_t wire_cycles =
                    static_cast<uint32_t>(static_cast<uint64_t>(bytes) * Ruler::hz() / wire);
                print(serial, "  SCK ", FastSpi::sck_hz(rate), " Hz, ", frames, " frames: ",
                      all_done ? "completed" : "NOT COMPLETED", ", wall - wire = ",
                      static_cast<int32_t>(best.wall - wire_cycles), " cycles", crlf);
            }
        }
    }
    FastSpi::release();
#else
    bench.skip("spi.dma: the free pads are surveyed on the Nucleo-F446RE alone");
#endif
    bench.verdict("ran", true);
}

// =============================================================================
// e - the SPI host above the wire: the polled loop, the refusal, the fixed
//     cost, the two ways' fixed costs
// =============================================================================
#if defined(STM32F446xx)
/// One request timed `runs` times, the first run discarded (it applies
/// the rate); a request that went to the engines idles until their
/// vector reports the completion. `least_busy` is the least busy of the
/// timed runs, `engined` whether the last run went to the engines, `ovr`
/// whether OVR stood after any run.
struct SpiRun {
    BenchSample best{UINT32_MAX, 0, 0, 0};
    uint32_t least_busy = UINT32_MAX;
    uint32_t worst_wall = 0;
    uint8_t worst_status = spi_ok;
    bool ovr = false;
    bool all_done = true;
    bool engined = false;
};

template <typename Host>
SpiRun spi_best_of(const typename Host::Request& r, uint8_t runs) {
    SpiRun out;
    for (uint8_t run = 0; run < runs; ++run) {
        (void)console_drain();
        tick_edge();
        spi_done = false;
        const BenchCounters c0 = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        const bool sync = Host::start(r);
        if (!sync) {
            idle_until_set(spi_done);
        }
        out.engined = !sync;
        const uint32_t w = sw.elapsed();
        const BenchCounters c1 = counters();
        if (Spi<1>::overrun()) {
            out.ovr = true;
            Spi<1>::clear_overrun();
        }
        if (!sync && !spi_done) {
            out.all_done = false;
        }
        if (Host::status() > out.worst_status) {
            out.worst_status = Host::status();
        }
        if (w > out.worst_wall) {
            out.worst_wall = w;
        }
        if (run != 0u) {
            const BenchSample b = bench_sample(w, c0, c1);
            if (w < out.best.wall) {
                out.best = b;
            }
            if (b.busy < out.least_busy) {
                out.least_busy = b.busy;
            }
        }
    }
    return out;
}

// ---- spi.frame: the receive loop's frame against the wire -----------------------------

constexpr uint8_t frame_codes = 7;   ///< /4 .. /256
/// [instance][width][mode][code][length]: the best wall of 16 and 256 frames.
uint32_t frame_walls[2][2][2][frame_codes][2];
uint8_t frame_bad[2];

/// The least wall of `frames` read at this code, width and mode: the first
/// of the six runs discarded (it applies the rate), each with interrupts
/// masked.
template <typename Host>
uint32_t frame_best(SpiClock c, SpiDataSize bits, SpiMode m, uint16_t frames, uint8_t& bad) {
    typename Host::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
    r.rx = lend<Lease::reply>(const_cast<uint8_t*>(spi_in));
    r.len = frames;
    r.clock = c;
    r.mode = m;
    r.bits = bits;
    r.engine = SpiEngine::polled;
    uint32_t best = UINT32_MAX;
    for (uint8_t run = 0; run < 6u; ++run) {
        uint32_t w = 0;
        {
            InterruptGuard guard;
            const uint32_t t0 = Ruler::now();
            (void)Host::start(r);
            w = Ruler::now() - t0;
        }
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
void frame_host(uint8_t inst) {
    const SpiDataSize widths[2] = {SpiDataSize::bits8, SpiDataSize::bits16};
    const SpiMode modes[2] = {SpiMode::mode0, SpiMode::mode1};
    const uint16_t counts[2] = {16u, 256u};
    for (uint8_t wi = 0; wi < 2u; ++wi) {
        for (uint8_t mi = 0; mi < 2u; ++mi) {
            for (uint8_t ci = 0; ci < frame_codes; ++ci) {
                for (uint8_t li = 0; li < 2u; ++li) {
                    frame_walls[inst][wi][mi][ci][li] = frame_best<Host>(
                        static_cast<SpiClock>(ci + 1u), widths[wi], modes[mi], counts[li], frame_bad[inst]);
                }
            }
        }
    }
}

/// Measured first, printed after: no console line beside a run.
void frame_table() {
    frame_bad[0] = 0;
    frame_bad[1] = 0;
    (void)console_drain();
    (void)PollSpi::init(clock);
    frame_host<PollSpi>(0);
    const uint32_t ratio1 = Ruler::hz() / PollSpi::reference_hz();
    PollSpi::release();
    (void)PollSpi2::init(clock, {.sck_speed = PinSpeed::medium, .mosi_speed = PinSpeed::medium});
    frame_host<PollSpi2>(1);
    const uint32_t ratio2 = Ruler::hz() / PollSpi2::reference_hz();
    PollSpi2::release();
    print(serial, "  spi.frame: HCLK/PCLK SPI1 ", ratio1, " SPI2 ", ratio2, "; bad status SPI1 ", frame_bad[0],
          " SPI2 ", frame_bad[1], crlf);
    for (uint8_t inst = 0; inst < 2u; ++inst) {
        const uint32_t ratio = inst == 0u ? ratio1 : ratio2;
        for (uint8_t wi = 0; wi < 2u; ++wi) {
            for (uint8_t mi = 0; mi < 2u; ++mi) {
                for (uint8_t ci = 0; ci < frame_codes; ++ci) {
                    const uint32_t wire = (wi == 0u ? 8u : 16u) * (4u << ci) * ratio;
                    const uint32_t fix = frame_walls[inst][wi][mi][ci][0];
                    const uint32_t per = (frame_walls[inst][wi][mi][ci][1] - fix) * 100u / 240u;
                    const int32_t over = static_cast<int32_t>(per) - static_cast<int32_t>(wire * 100u);
                    const uint32_t abs_over = over < 0 ? static_cast<uint32_t>(-over) : static_cast<uint32_t>(over);
                    print(serial, "  spi.frame spi", inst + 1u, " bits", wi == 0u ? 8u : 16u, " mode", mi, " div",
                          static_cast<uint32_t>(4u << ci), " wire ", wire, " frame ", per / 100u, '.',
                          per % 100u < 10u ? "0" : "", per % 100u, " over ", over < 0 ? "-" : "", abs_over / 100u,
                          '.', abs_over % 100u < 10u ? "0" : "", abs_over % 100u, " wall16 ", fix, crlf);
                    (void)console_drain();
                }
            }
        }
    }
}
#endif

void te_spi() {
    ruler_on();
#if defined(STM32F446xx)
    for (uint16_t i = 0; i < sizeof(spi_out); ++i) {
        spi_out[i] = static_cast<uint8_t>(i);
    }
    frame_table();
    (void)PollSpi::init(clock);
    const SpiClock rates[4] = {SpiClock::div2, SpiClock::div4, SpiClock::div8, SpiClock::div16};
    const SpiDataSize widths[2] = {SpiDataSize::bits8, SpiDataSize::bits16};
    const uint16_t counts[2] = {16u, 256u};
    // The best walls of the two lengths, per width, rate and shape (0 the
    // write, 1 the read), for the per-frame figures after.
    uint32_t walls[2][4][2][2] = {};
    for (uint8_t wi = 0; wi < 2u; ++wi) {
        const SpiDataSize bits = widths[wi];
        for (uint8_t ri = 0; ri < 4u; ++ri) {
            const SpiClock rate = rates[ri];
            const uint32_t wire = PollSpi::sck_hz(rate) / 8u;
            for (uint8_t ci = 0; ci < 2u; ++ci) {
                const uint16_t frames = counts[ci];
                const uint32_t bytes = bits == SpiDataSize::bits16 ? 2u * frames : frames;
                const uint32_t wire_cycles =
                    static_cast<uint32_t>(static_cast<uint64_t>(bytes) * Ruler::hz() / wire);
                PollSpi::Request r{};
                r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
                r.len = frames;
                r.clock = rate;
                r.mode = SpiMode::mode0;
                r.bits = bits;
                r.engine = SpiEngine::polled;
                // spi.poll: the WRITE shape, rx null.
                const SpiRun written = spi_best_of<PollSpi>(r, 6);
                walls[wi][ri][0][ci] = written.best.wall;
                bench_line(serial, bits == SpiDataSize::bits16 ? "spi.poll16" : "spi.poll", bytes,
                           written.best, Ruler::hz(), wire);
                print(serial, "  SCK ", PollSpi::sck_hz(rate), " Hz, ", frames, " frames written: wall - wire = ",
                      static_cast<int32_t>(written.best.wall - wire_cycles), " cycles, worst wall ",
                      written.worst_wall, ", status ", written.worst_status, written.ovr ? ", OVR SEEN" : "", crlf);
                // spi.poll.rx: the RECEIVE shape, rx set.
                r.rx = lend<Lease::reply>(const_cast<uint8_t*>(spi_in));
                const SpiRun polled = spi_best_of<PollSpi>(r, 6);
                walls[wi][ri][1][ci] = polled.best.wall;
                bench_line(serial, bits == SpiDataSize::bits16 ? "spi.poll16.rx" : "spi.poll.rx", bytes,
                           polled.best, Ruler::hz(), wire);
                print(serial, "  SCK ", PollSpi::sck_hz(rate), " Hz, ", frames, " frames read: wall - wire = ",
                      static_cast<int32_t>(polled.best.wall - wire_cycles), " cycles, worst wall ",
                      polled.worst_wall, ", status ", polled.worst_status, polled.ovr ? ", OVR SEEN" : "", crlf);
            }
        }
    }
    // The loop's frame at each code, from the two lengths (the fixed part
    // cancels), in hundredths of a cycle, against the wire's frame.
    for (uint8_t wi = 0; wi < 2u; ++wi) {
        for (uint8_t shape = 0; shape < 2u; ++shape) {
            print(serial, "  the loop's ", wi == 0u ? "8-bit" : "16-bit", shape == 0u ? " written" : " read",
                  " frame (256 - 16 frames) at /2 /4 /8 /16, against the wire's:");
            for (uint8_t ri = 0; ri < 4u; ++ri) {
                const uint32_t per = (walls[wi][ri][shape][1] - walls[wi][ri][shape][0]) * 100u / 240u;
                const uint32_t w_frame = (wi == 0u ? 8u : 16u) * (2u << ri) *
                                         static_cast<uint32_t>(Ruler::hz() / PollSpi::reference_hz());
                print(serial, ' ', per / 100u, '.', per % 100u < 10u ? "0" : "", per % 100u, " (", w_frame, ")");
            }
            print(serial, crlf);
        }
    }

    // An asynchronous request on the engineless host: refused at once.
    ReqCs::output(true);
    ReqDc::output(true);
    {
        PollSpi::Request a{};
        a.engine = SpiEngine::dma;
        a.cs = ReqCs::ref();
        a.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
        a.len = 16;
        a.clock = SpiClock::div16;
        const bool done = PollSpi::start(a);
        print(serial, "  refused: an asynchronous request on the engineless host - start() ",
              done ? "true" : "FALSE", ", status ", PollSpi::status(),
              PollSpi::status() == spi_rejected ? " (spi_rejected)" : " (NOT spi_rejected)", ", the select ",
              ReqCs::read() ? "high" : "LOW", crlf);
    }

    // spi.req: the fixed cost of a short polled request at /16 - a command
    // byte with D/C low, then 0, 2 or 15 data bytes with D/C high, rx
    // null, the select on PC0 and D/C on PC1.
    static const uint8_t command = 0x2C;
    const uint16_t lens[3] = {0u, 2u, 15u};
    const uint32_t req_wire = PollSpi::sck_hz(SpiClock::div16) / 8u;
    for (const uint16_t len : lens) {
        PollSpi::Request r{};
        r.cs = ReqCs::ref();
        r.dc = ReqDc::ref();
        r.cmd = lend<Lease::reply>(&command);
        r.cmd_len = 1;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
        r.len = len;
        r.clock = SpiClock::div16;
        r.mode = SpiMode::mode0;
        r.bits = SpiDataSize::bits8;
        r.engine = SpiEngine::polled;
        const SpiRun req = spi_best_of<PollSpi>(r, 9);
        const uint32_t bytes = 1u + len;
        const uint32_t wire_cycles =
            static_cast<uint32_t>(static_cast<uint64_t>(bytes) * Ruler::hz() / req_wire);
        bench_line(serial, "spi.req", bytes, req.best, Ruler::hz(), req_wire);
        print(serial, "  a command and ", len, " data bytes at SCK ", PollSpi::sck_hz(SpiClock::div16),
              " Hz: wall - wire = ", static_cast<int32_t>(req.best.wall - wire_cycles),
              " cycles, the fixed cost", crlf);
    }
    PollSpi::release();

    // The same shapes over the ENGINED host: spi.req.e, the three short
    // polled requests at /16, and spi.poll.e, 256 frames polled at /2 and /4
    // - the same loops whatever the length, the engines untouched (irq 0).
    Dma<2>::init();
    (void)FastSpi::init(clock);
    for (const uint16_t len : lens) {
        FastSpi::Request r{};
        r.cs = ReqCs::ref();
        r.dc = ReqDc::ref();
        r.cmd = lend<Lease::reply>(&command);
        r.cmd_len = 1;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
        r.len = len;
        r.clock = SpiClock::div16;
        r.mode = SpiMode::mode0;
        r.bits = SpiDataSize::bits8;
        r.engine = SpiEngine::polled;
        const SpiRun req = spi_best_of<FastSpi>(r, 9);
        const uint32_t bytes = 1u + len;
        const uint32_t wire_cycles =
            static_cast<uint32_t>(static_cast<uint64_t>(bytes) * Ruler::hz() / req_wire);
        bench_line(serial, "spi.req.e", bytes, req.best, Ruler::hz(), req_wire);
        print(serial, "  over the engined host, a command and ", len, " data bytes at SCK ",
              FastSpi::sck_hz(SpiClock::div16), " Hz: wall - wire = ",
              static_cast<int32_t>(req.best.wall - wire_cycles), " cycles, irq ", req.best.irq, crlf);
    }
    const SpiClock fast_rates[2] = {SpiClock::div2, SpiClock::div4};
    for (const bool with_rx : {false, true}) {
        for (const SpiClock rate : fast_rates) {
            FastSpi::Request r{};
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
            if (with_rx) {
                r.rx = lend<Lease::reply>(const_cast<uint8_t*>(spi_in));
            }
            r.len = 256;
            r.clock = rate;
            r.mode = SpiMode::mode0;
            r.bits = SpiDataSize::bits8;
            r.engine = SpiEngine::polled;
            const SpiRun polled = spi_best_of<FastSpi>(r, 6);
            const uint32_t wire = FastSpi::sck_hz(rate) / 8u;
            const uint32_t wire_cycles =
                static_cast<uint32_t>(static_cast<uint64_t>(256u) * Ruler::hz() / wire);
            bench_line(serial, with_rx ? "spi.poll.rx.e" : "spi.poll.e", 256u, polled.best, Ruler::hz(), wire);
            print(serial, "  over the engined host, 256 frames ", with_rx ? "read" : "written", " polled at SCK ",
                  FastSpi::sck_hz(rate), " Hz: wall - wire = ", static_cast<int32_t>(polled.best.wall - wire_cycles),
                  " cycles, irq ", polled.best.irq, " (the loop, no completion)", crlf);
        }
    }

    // The two ways' fixed costs: the same 64-frame request at /16 on the
    // engines and polled through the same call. E is the engines' least busy;
    // F is the polled wall's fixed part: the wall of
    // 16 and of 64 frames extrapolated to no frames, (4 x w16 - w64) / 3, so
    // the frames' time and the receive loop's dead bus fall out. The wire's
    // half bit after the last sampling edge stays in it, as it stays in a
    // polled request's wall.
    uint32_t over[2] = {};
    uint32_t engines[2] = {};
    uint32_t loop[2] = {};
    for (const bool with_rx : {false, true}) {
        FastSpi::Request r{};
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_out));
        if (with_rx) {
            r.rx = lend<Lease::reply>(const_cast<uint8_t*>(spi_in));
        }
        r.len = 64;
        r.clock = SpiClock::div16;
        r.mode = SpiMode::mode0;
        r.bits = SpiDataSize::bits8;
        r.engine = SpiEngine::dma;
        const SpiRun async = spi_best_of<FastSpi>(r, 9);
        const uint32_t wire = FastSpi::sck_hz(SpiClock::div16) / 8u;
        const uint32_t wire_cycles = static_cast<uint32_t>(static_cast<uint64_t>(64u) * Ruler::hz() / wire);
        bench_line(serial, with_rx ? "spi.async.rx" : "spi.async", 64u, async.best, Ruler::hz(), wire);
        print(serial, "  64 frames asynchronous at SCK ", FastSpi::sck_hz(SpiClock::div16), " Hz: ",
              async.engined ? "on the engines" : "INSIDE start()", ", ", async.all_done ? "completed" : "NOT COMPLETED",
              ", the least busy ", async.least_busy, crlf);
        r.engine = SpiEngine::polled;
        const SpiRun polled = spi_best_of<FastSpi>(r, 9);
        bench_line(serial, with_rx ? "spi.e.poll64.rx" : "spi.e.poll64", 64u, polled.best, Ruler::hz(), wire);
        r.len = 16;
        const SpiRun shorter = spi_best_of<FastSpi>(r, 9);
        bench_line(serial, with_rx ? "spi.e.poll16.rx" : "spi.e.poll16", 16u, shorter.best, Ruler::hz(), wire);
        const uint32_t fixed = (4u * shorter.best.wall - polled.best.wall) / 3u;
        print(serial, "  the same polled: wall - wire = ", static_cast<int32_t>(polled.best.wall - wire_cycles),
              " cycles, F = ", fixed, " cycles, irq ", polled.best.irq, crlf);
        const uint8_t k = with_rx ? 1u : 0u;
        engines[k] = async.least_busy;
        loop[k] = fixed;
        over[k] = async.least_busy > fixed ? async.least_busy - fixed : 0u;
    }
    print(serial, "  E (the engines' least busy): read ", engines[1], ", written ", engines[0],
          "; F (the polled wall at no frames): read ", loop[1], ", written ", loop[0], "; E - F: read ", over[1],
          ", written ", over[0], crlf);
    FastSpi::release();
    ReqCs::release();
    ReqDc::release();
#else
    bench.skip("letter e: the free pads are surveyed on the Nucleo-F446RE alone");
#endif
    bench.verdict("ran", true);
}

// =============================================================================
// u - the serial transport on the single-wire loop
// =============================================================================
#if defined(STM32F446xx)
/// USART6 in single-wire half duplex on PC6 (AF8, DS10693 table 11), a
/// pad on no recorded wire: the receiver hears the transmitter's own
/// frames on the pad. APB2's instance, so the loop's top rate is 90 MHz /
/// 16. Its two DMA cells, stream 6 out and stream 1 in on channel 5
/// (RM0390 table 29), are free of letter d's.
constexpr UartPins loop_pins{.tx = {'C', 6, PinFunction::af8}, .rx = {'C', 7, PinFunction::af8}};
constexpr UartOptions loop_opts{.half_duplex = true, .tx_speed = PinSpeed::very_high,
                                 .single_wire_push_pull = true};
using LoopTxEngine = DmaTxEngine<2, 6, 5>;
using LoopRxEngine = DmaRxEngine<2, 1, 5>;
constexpr uint32_t loop_ring = 512;
/// The three shapes: both directions on interrupts; the transmit engine
/// with the interrupt receiver; both engines.
using LoopIrq = Uart<6, loop_pins, loop_ring, loop_ring, NoDmaEngine, NoDmaEngine, loop_opts>;
using LoopTxe = Uart<6, loop_pins, loop_ring, loop_ring, LoopTxEngine, NoDmaEngine, loop_opts>;
using LoopDma = Uart<6, loop_pins, loop_ring, loop_ring, LoopTxEngine, LoopRxEngine, loop_opts>;
using LoopRes = Usart<6>;
/// Which shape owns USART6 now: 0 none, 1 LoopIrq, 2 LoopTxe, 3 LoopDma.
volatile uint8_t loop_owner = 0;
/// The edge as the app's glue sees it: the vector returned true.
volatile bool loop_edge = false;
volatile uint32_t loop_edge_at = 0;

/// The rates: 115200, 1 Mbaud and the top, BRR 781, 90 and 16 at 90 MHz.
constexpr uint32_t loop_rates[] = {115200, 1'000'000, 5'625'000};

/// Give USART6 back. The owner is forgotten AFTER the release: stopping
/// a stream raises its completion flag (RM0390 9.3.17), and the vector
/// that serves it must still know whose it is.
void loop_down() {
    const uint8_t was = loop_owner;
    if (was == 1u) {
        LoopIrq::release();
    } else if (was == 2u) {
        LoopTxe::release();
    } else if (was == 3u) {
        LoopDma::release();
    }
    loop_owner = 0;
}

template <typename Port>
bool loop_up(uint8_t owner, uint32_t baud) {
    loop_down();
    loop_owner = owner;
    const bool up = Port::init(clock, baud);
    brio::spin_us<Ruler>(2'000);   // the line settles: two milliseconds of idle
    loop_edge = false;
    return up;
}

/// The wire of the rate the port runs at: the divisor in the register over
/// ten bits a byte.
uint32_t loop_wire() { return LoopIrq::actual_baud(LoopIrq::kernel_hz<SysClock>()) / 10u; }

/// Drain what the loop holds, judging it against the pattern from `at`.
template <typename Port>
uint32_t loop_drain(uint32_t at, bool& in_order) {
    uint32_t got = 0;
    const uint8_t* want = reinterpret_cast<const uint8_t*>(print_pattern.data());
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

/// uart.tx: n bytes through the transport, the receiver off, the thread
/// idling while the ring is full and until the last stop bit.
template <typename Port>
BenchSample loop_tx(uint32_t n) {
    (void)console_drain();
    LoopRes::receiver(false);
    LoopRes::clear_flags(UsartFlag::tc);
    const uint8_t* src = reinterpret_cast<const uint8_t*>(print_pattern.data());
    // The run's time-out: 4096 bytes at 115200 take 356 ms, and the kernel
    // tick wakes every idle turn within a millisecond to look at it.
    const uint32_t budget = brio::us_cycles<Ruler>(1'000'000);
    bool timed_out = false;
    const BenchCounters c0 = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    uint32_t queued = 0;
    for (;;) {
        Idle::CriticalSection cs;
        queued += Port::write_bulk(std::span<const uint8_t>(src + queued, n - queued));
        if (queued >= n) {
            break;
        }
        if (sw.elapsed() >= budget) {
            timed_out = true;
            break;
        }
        Idle::idle();
    }
    // Idle while an interrupt is coming - the transmitter's TXE armed or
    // the engine's block in flight - and spin through the last frame,
    // whose stop bit raises no interrupt: tx_idle() is the wire's.
    for (;;) {
        Idle::CriticalSection cs;
        if (Port::tx_idle()) {
            break;
        }
        if (sw.elapsed() >= budget) {
            timed_out = true;
            break;
        }
        if (LoopRes::txe_interrupt() || LoopTxEngine::busy()) {
            Idle::idle();
        }
    }
    const uint32_t w = sw.elapsed();
    const BenchCounters c1 = counters();
    LoopRes::receiver(true);
    if (timed_out) {
        print(serial, "  the transmitter did not go idle within a second", crlf);
    }
    return bench_sample(w, c0, c1);
}

/// uart.rx: a burst of n bytes sent by the transmit engine and received
/// on the loop, the consumer idling until the edge and draining on it -
/// or, with `poll`, asking harvest() once a tick (the owner's poll).
template <typename Port, bool poll>
BenchSample loop_rx(uint32_t n, uint32_t& got, bool& in_order) {
    (void)console_drain();
    bool scrap = true;
    (void)loop_drain<Port>(0, scrap);
    Port::clear_errors();
    loop_edge = false;
    in_order = true;
    got = 0;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(print_pattern.data());
    const BenchCounters c0 = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    // Whole: 256 bytes at most into a 512-byte ring; a short take shows as got < n.
    (void)Port::write_bulk(std::span<const uint8_t>(src, n));
    uint32_t tick = Ticker::ticks();
    const uint32_t t0 = tick;
    while (got < n && Ticker::ticks() - t0 < 1000u) {
        // The platform's idle() returns with interrupts ENABLED, so the
        // flag is taken under a guard of its own after it: a vector between
        // the read and the clear would be lost.
        {
            Idle::CriticalSection cs;
            if (!loop_edge) {
                Idle::idle();
            }
        }
        bool edge = false;
        {
            Idle::CriticalSection cs;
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
    const BenchCounters c1 = counters();
    return bench_sample(w, c0, c1);
}

/// uart.edge: a burst of 16, the sender's TC spun on, then the cycles to
/// the edge that follows it - the vector's true, or with `poll` the first
/// harvest() a tick that answers true.
template <typename Port, bool poll>
BenchSample loop_edge_after(uint32_t& late) {
    (void)console_drain();
    bool scrap = true;
    (void)loop_drain<Port>(0, scrap);
    LoopRes::clear_flags(UsartFlag::tc);
    loop_edge = false;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(print_pattern.data());
    // Whole: 16 bytes into a 512-byte ring; a short burst shows as the time-out.
    (void)Port::write_bulk(std::span<const uint8_t>(src, 16));
    uint32_t got = 0;
    // Sixteen frames at 115200 take 1.4 ms; 10 ms is the time-out, and a
    // burst that never completes is reported as the edge's time-out.
    const bool sent = brio::wait_until<Ruler>(
        [&] {
            if constexpr (!poll) {
                if (loop_edge) {
                    loop_edge = false;
                    got += loop_drain<Port>(got, scrap);
                }
            }
            return LoopRes::tx_complete();
        },
        10'000);
    const uint32_t t_tc = Ruler::now();
    const BenchCounters c0 = counters();
    uint32_t tick = Ticker::ticks();
    uint32_t at = 0;
    late = 0;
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
    const BenchCounters c1 = counters();
    (void)loop_drain<Port>(got, scrap);
    if (!sent) {
        late = 1;
    }
    return bench_sample(at - t_tc, c0, c1);
}
#endif

void tu_uart() {
    ruler_on();
#if defined(STM32F446xx)
    bool all_up = true;
    for (const uint32_t baud : loop_rates) {
        all_up = loop_up<LoopIrq>(1, baud) && all_up;
        const uint32_t wire = loop_wire();
        print(serial, "  the loop at ", LoopIrq::actual_baud(LoopIrq::kernel_hz<SysClock>()), " baud", crlf);
        for (const uint32_t n : {256u, 4096u}) {
            bench_line(serial, "uart.tx", n, loop_tx<LoopIrq>(n), Ruler::hz(), wire);
        }
        all_up = loop_up<LoopTxe>(2, baud) && all_up;
        for (const uint32_t n : {256u, 4096u}) {
            bench_line(serial, "uart.tx.dma", n, loop_tx<LoopTxe>(n), Ruler::hz(), wire);
        }
        for (const uint32_t n : {16u, 256u}) {
            uint32_t got = 0;
            bool in_order = false;
            const BenchSample s = loop_rx<LoopTxe, false>(n, got, in_order);
            bench_line(serial, "uart.rx", n, s, Ruler::hz(), wire);
            if (got != n || !in_order) {
                print(serial, "  received ", got, in_order ? " in order" : " OUT OF ORDER", "; ORE ",
                      LoopTxe::hw_overruns(), " FE ", LoopTxe::frame_errors(), " ring ", LoopTxe::rx_overruns(), crlf);
            }
        }
        all_up = loop_up<LoopDma>(3, baud) && all_up;
        for (const uint32_t n : {16u, 256u}) {
            uint32_t got = 0;
            bool in_order = false;
            const BenchSample s = loop_rx<LoopDma, false>(n, got, in_order);
            bench_line(serial, "uart.rx.dma", n, s, Ruler::hz(), wire);
            if (got != n || !in_order) {
                print(serial, "  received ", got, in_order ? " in order" : " OUT OF ORDER", "; ORE ",
                      LoopDma::hw_overruns(), " FE ", LoopDma::frame_errors(), " ring ", LoopDma::rx_overruns(), crlf);
            }
        }
        {
            uint32_t late = 0;
            const BenchSample e = loop_edge_after<LoopDma, false>(late);
            bench_line(serial, "uart.edge", 16, e, Ruler::hz(), 0);
            print(serial, "  the edge ", e.wall, " cycles after the last stop bit = ",
                  e.wall * 10u / (Ruler::hz() / wire), " tenths of a frame", late != 0u ? " (TIMED OUT)" : "", crlf);
        }
        loop_down();
    }
    bench.verdict("the loop came up at every rate", all_up);
#else
    bench.skip("letter u: the loop's pad is surveyed on the Nucleo-F446RE alone");
#endif
    bench.verdict("ran", true);
}

// =============================================================================
// i - the I2C host above the wire, on the board's touch controller
// =============================================================================
#if defined(STM32F429xx)
/// I2C3 on the STM32F429I-DISC1: PA8 SCL, PC9 SDA (AF4), the board's own
/// pull-ups, the STMPE811 at 0x41 the one device on the wire.
constexpr I2cPins i2c_pins{.scl = {'A', 8, PinFunction::af4}, .sda = {'C', 9, PinFunction::af4}};
using I2cTxE = DmaTxEngine<1, 4, 3>;
using I2cRxE = DmaRxEngine<1, 2, 3>;
using I2cPump = I2cHost<3, i2c_pins>;
using I2cDma = I2cHost<3, i2c_pins, I2cTxE, I2cRxE>;
using I2cRes = I2c<3>;
using I2cScl = Pin<'A', 8>;
constexpr uint8_t i2c_peer = 0x41;     ///< the STMPE811
constexpr uint8_t i2c_nobody = 0x42;   ///< nobody on this wire (test_stm32f4_i2c's scan)
constexpr uint8_t stmpe_sys_ctrl1 = 0x03;
constexpr uint8_t stmpe_sys_ctrl2 = 0x04;
#elif defined(STM32F446xx)
/// THE SELF-LINK on the Nucleo-F446RE: I2C1 on PB8/PB9 and FMPI2C1 on
/// PC6/PC7 (AF4), joined by the bench's two wires with a 2.2 kOhm pull-up
/// on each line - each block the host in turn, the other the target at
/// 0x3A, served from its own two vectors.
constexpr I2cPins i2c_pins{.scl = {'B', 8, PinFunction::af4}, .sda = {'B', 9, PinFunction::af4}};
/// RM0390 table 28: I2C1 on DMA1 streams 6 and 0, channel 1; FMPI2C1 on
/// DMA1 streams 5 and 2, channel 2.
using I2cTxE = DmaTxEngine<1, 6, 1>;
using I2cRxE = DmaRxEngine<1, 0, 1>;
using I2cPump = I2cHost<1, i2c_pins>;
using I2cDma = I2cHost<1, i2c_pins, I2cTxE, I2cRxE>;
using I2cRes = I2c<1>;
using I2cTarget = I2cClient<1, i2c_pins>;
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using FmpTxE = DmaTxEngine<1, 5, 2>;
using FmpRxE = DmaRxEngine<1, 2, 2>;
using FmpPump = FmpI2cHost<1, fmp_pins>;
using FmpDma = FmpI2cHost<1, fmp_pins, FmpTxE, FmpRxE>;
using FmpTarget = FmpI2cClient<1, fmp_pins>;
using I2cScl = Pin<'B', 8>;
constexpr uint8_t i2c_peer = 0x3A;     ///< the target, whichever block it is
constexpr uint8_t i2c_nobody = 0x42;   ///< nobody on this wire
alignas(4) uint8_t i2c_src[256];       ///< what the target transmits
alignas(4) uint8_t i2c_sink[256];      ///< what the target received
volatile uint16_t i2c_pos = 0;         ///< the target's place, from its address match
volatile bool i2c_serving = false;     ///< the classic target is inside a read
/// Tenures that ended other than they should, or moved the wrong bytes.
uint32_t i2c_bad = 0;
#endif
#if defined(STM32F429xx) || defined(STM32F446xx)
/// Which host the two vectors serve: 1 the pump, 2 the engines - and on
/// the Nucleo 3 and 4 the FMPI2C1's, the classic block the target then.
volatile uint8_t i2c_owner = 0;
/// The longest single entry of each vector over the letter, in cycles of
/// the body between two ruler reads of its own (R5's figure).
/// Raised by the vectors, zeroed and printed by the program: volatile.
volatile uint32_t i2c_ev_max = 0;
volatile uint32_t i2c_er_max = 0;
volatile uint32_t i2c_dma_max = 0;
/// Watched in a pass of its own: its two extra ruler reads are inside
/// the meters' stamps, and every other line reads the bodies without them.
volatile bool i2c_watching = false;
[[gnu::always_inline]] inline void i2c_longest(volatile uint32_t& max, uint32_t t0) {
    const uint32_t d = Ruler::now() - t0;
    if (d > max) {
        max = d;
    }
}
volatile bool i2c_done = false;
alignas(4) uint8_t i2c_out[256];
alignas(4) uint8_t i2c_in[256];

/// The operations, each a Request shape.
struct I2cOp {
    const char* name;
    uint8_t addr;
    uint8_t tx;
    uint8_t rx;
};
#if defined(STM32F429xx)
constexpr I2cOp i2c_ops[] = {
    {"i2c.write", i2c_peer, 1, 0},   {"i2c.write", i2c_peer, 2, 0},
    {"i2c.write", i2c_peer, 16, 0},  {"i2c.write", i2c_peer, 255, 0},
    {"i2c.wr", i2c_peer, 1, 1},      {"i2c.wr", i2c_peer, 1, 2},
    {"i2c.wr", i2c_peer, 1, 16},     {"i2c.wr", i2c_peer, 1, 255},
    {"i2c.probe", i2c_peer, 0, 0},   {"i2c.probe", i2c_nobody, 0, 0},
    {"i2c.write", i2c_peer, 3, 0},   // the third short write the polled-verb question asks for
};
/// Where the per-byte figures come from: the rows of 16 and 255 data
/// bytes, written and read.
constexpr uint8_t i2c_row_w16 = 2;
constexpr uint8_t i2c_row_w255 = 3;
constexpr uint8_t i2c_row_r16 = 6;
constexpr uint8_t i2c_row_r255 = 7;
#else
/// The target answers a read no write opened, so the plain reads are
/// measured too.
constexpr I2cOp i2c_ops[] = {
    {"i2c.write", i2c_peer, 1, 0},   {"i2c.write", i2c_peer, 2, 0},
    {"i2c.write", i2c_peer, 16, 0},  {"i2c.write", i2c_peer, 255, 0},
    {"i2c.read", i2c_peer, 0, 1},    {"i2c.read", i2c_peer, 0, 2},
    {"i2c.read", i2c_peer, 0, 16},   {"i2c.read", i2c_peer, 0, 255},
    {"i2c.wr", i2c_peer, 1, 1},      {"i2c.wr", i2c_peer, 1, 2},
    {"i2c.wr", i2c_peer, 1, 16},     {"i2c.probe", i2c_peer, 0, 0},
    {"i2c.probe", i2c_nobody, 0, 0}, {"i2c.write", i2c_peer, 3, 0},
};
constexpr uint8_t i2c_row_w16 = 2;
constexpr uint8_t i2c_row_w255 = 3;
constexpr uint8_t i2c_row_r16 = 6;
constexpr uint8_t i2c_row_r255 = 7;
#endif

template <typename Host, typename Speed>
typename Host::Request i2c_request(uint8_t addr, uint8_t tx, uint8_t rx, Speed speed) {
    typename Host::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_out));
    r.tx_len = tx;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(i2c_in));
    r.rx_len = rx;
    r.speed = speed;
    if constexpr (Host::has_dma) {
        r.engine = I2cEngine::dma;   // the engined hosts' rows are the engines'
    }
    return r;
}

/// The last tenure's STOP off the wire and BUSY down, outside every
/// measurement; bounded at ten milliseconds, a hundred bit times at
/// 100 kHz. A bus still busy then shows as the next tenure's status,
/// which the rows print, so the answer is dropped.
void i2c_quiet() {
#if defined(STM32F446xx)
    // Either block may be the host; the wire is one.
    (void)brio::wait_until<Ruler>(
        [] { return !(I2cRes::stopping() || I2cRes::busy() || FmpI2c<1>::busy()); }, 10'000);
#else
    (void)brio::wait_until<Ruler>([] { return !(I2cRes::stopping() || I2cRes::busy()); }, 10'000);
#endif
}

#if defined(STM32F446xx)
/// The owner a host type is: 1 and 2 the classic block's pump and
/// engines, 3 and 4 the FMPI2C1's.
template <typename Host>
constexpr uint8_t i2c_owner_of() {
    if constexpr (std::is_same_v<Host, I2cPump>) {
        return 1;
    } else if constexpr (std::is_same_v<Host, I2cDma>) {
        return 2;
    } else if constexpr (std::is_same_v<Host, FmpPump>) {
        return 3;
    } else {
        return 4;
    }
}

/// The target the other block is: up at the self-link's address, the
/// classic one with its three enables as init() leaves them, the FMPI2C1
/// with the five events and the errors.
void i2c_target_up(bool fmp) {
    i2c_pos = 0;
    i2c_serving = false;
    if (fmp) {
        (void)FmpTarget::init(clock, FmpI2cAddressConfig{.own = i2c_peer}, FmpI2cSpeed::fast_400k);
        FmpTarget::interrupt(FmpI2cInterrupt::addr | FmpI2cInterrupt::rx | FmpI2cInterrupt::tx |
                                 FmpI2cInterrupt::nack | FmpI2cInterrupt::stop |
                                 FmpI2cInterrupt::error,
                             true);
    } else {
        (void)I2cTarget::init(clock, I2cAddressConfig{.own = i2c_peer});
    }
}

template <typename Host>
void i2c_take(bool engines) {
    i2c_owner = 0;
    I2cDma::release();
    FmpDma::release();
    if (engines) {
        Dma<1>::init();
    }
    constexpr uint8_t owner = i2c_owner_of<Host>();
    i2c_target_up(owner <= 2u);
    (void)Host::init(clock);
    i2c_owner = owner;
}
#else
template <typename Host>
void i2c_take(bool engines) {
    i2c_owner = 0;
    if (engines) {
        Dma<1>::init();
    }
    (void)Host::init(clock);
    i2c_owner = engines ? 2u : 1u;
}
#endif

/// One tenure, ISR-style, the thread idling until the completion: the
/// sample (busy from every meter, irq and isr the I2C vectors' alone),
/// the cycles start() itself took, and the status (0xFF: never answered).
struct I2cRun {
    BenchSample s;
    uint32_t start;
    uint8_t status;
};

template <typename Host>
I2cRun i2c_once(const typename Host::Request& r) {
    i2c_quiet();
    const BenchCounters c0 = counters();
    const uint32_t q0 = i2c_meter.count() + i2c_dma_meter.count();
    const uint32_t k0 = i2c_meter.cycles() + i2c_dma_meter.cycles();
    i2c_done = false;
    Stopwatch<Ruler> sw;
    sw.start();
    const bool sync = Host::start(r);
    const uint32_t st = sw.elapsed();
    if (!sync) {
        idle_until_set(i2c_done);
    }
    const uint32_t w = sw.elapsed();
    const BenchCounters c1 = counters();
    BenchSample s = bench_sample(w, c0, c1);
    s.irq = i2c_meter.count() + i2c_dma_meter.count() - q0;
    s.isr = i2c_meter.cycles() + i2c_dma_meter.cycles() - k0;
    return {s, st, (sync || i2c_done) ? Host::status() : static_cast<uint8_t>(0xFF)};
}

/// The SCL period in core cycles, on the wire: a register read of 255
/// bytes through the engines while the thread watches the clock pad's own input buffer
/// (an open-drain alternate function: its IDR is the wire), the rising
/// edges counted from the end of the second data byte over 240 bytes -
/// every bit of them, the acknowledges included, with no software
/// sequence inside the span to stretch it. 0 if the span was not seen.
template <typename Dma, typename Speed>
uint32_t i2c_scl_period(Speed speed) {
    i2c_take<Dma>(true);
    i2c_out[0] = 0x00;
    const auto r = i2c_request<Dma>(i2c_peer, 1, 255, speed);
    i2c_quiet();
    i2c_done = false;
    // The address, the index, the repeated START's own rising edge, the
    // address again and two data bytes.
    constexpr uint32_t first = 9u + 9u + 1u + 9u + 9u * 2u;
    constexpr uint32_t span = 9u * 240u;
    uint32_t edges = 0;
    uint32_t t1 = 0;
    uint32_t t2 = 0;
    bool level = I2cScl::read();
    const uint32_t t0 = Ruler::now();
    (void)Dma::start(r);
    while (!i2c_done && Ruler::now() - t0 < Ruler::hz() / 10u) {
        const bool now = I2cScl::read();
        if (now && !level) {
            ++edges;
            if (edges == first) {
                t1 = Ruler::now();
            } else if (edges == first + span) {
                t2 = Ruler::now();
            }
        }
        level = now;
    }
    idle_until_set(i2c_done);
    if (t2 == 0u) {
        print(serial, "  the SCL span was not seen: ", edges, " rising edges, status ",
              i2c_done ? Dma::status() : 0xFFu, crlf);
    }
    return t2 != 0u ? (t2 - t1 + span / 2u) / span : 0u;
}

/// The bus's own time for a tenure at an SCL period of `t` cycles: the
/// START and each repeated START a period, the address and every byte
/// nine (eight bits and the acknowledge). The STOP is not counted: every
/// engine of this lineage completes when it REQUESTS the STOP, and what
/// the STOP's drain costs the next tenure is its own line (i2c.stop).
uint32_t i2c_wire_cycles(uint32_t t, uint8_t tx, uint8_t rx) {
    uint32_t periods = 1u + 9u;
    periods += 9u * tx;
    if (rx != 0u) {
        if (tx != 0u) {
            periods += 1u + 9u;
        }
        periods += 9u * rx;
    }
    return t * periods;
}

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

/// Every operation through one host at one speed, each the best of 8 by
/// wall, the worst status of the 8 printed after it.
template <typename Host, typename Speed>
void i2c_ops_on(const char* suffix, Speed speed, uint32_t t, bool engines) {
    i2c_take<Host>(engines);
    BenchSample rows[sizeof(i2c_ops) / sizeof(i2c_ops[0])] = {};
    uint8_t row = 0;
    for (const I2cOp& op : i2c_ops) {
        const auto r = i2c_request<Host>(op.addr, op.tx, op.rx, speed);
        I2cRun best{{UINT32_MAX, 0, 0, 0}, 0, 0};
        uint8_t worst = i2c_ok;
        const uint8_t want = op.addr == i2c_nobody ? i2c_nack_addr : i2c_ok;
        for (uint8_t run = 0; run < 8u; ++run) {
#if defined(STM32F446xx)
            for (uint16_t i = 0; i < op.rx; ++i) {
                i2c_in[i] = 0;
            }
#endif
            const I2cRun one = i2c_once<Host>(r);
            if (one.status != want) {
                worst = one.status;
            }
#if defined(STM32F446xx)
            // THE BYTES, at both ends: what the target took is what was
            // written, and what was read is the target's pattern from its
            // start (it restarts at every address match).
            bool moved = one.status == want;
            for (uint16_t i = 0; i < op.rx && moved; ++i) {
                moved = i2c_in[i] == i2c_src[i];
            }
            for (uint16_t i = 0; i < op.tx && moved && op.rx == 0u; ++i) {
                moved = i2c_sink[i] == i2c_out[i];
            }
            if (!moved) {
                ++i2c_bad;
            }
#endif
            if (one.s.wall < best.s.wall) {
                best = one;
            }
        }
        const uint32_t wire = i2c_wire_cycles(t, op.tx, op.rx);
        const uint32_t n = static_cast<uint32_t>(op.tx) + op.rx;
        char name[24] = {};
        uint8_t k = 0;
        for (const char* c = op.name; *c != '\0' && k < 15u; ++c) {
            name[k++] = *c;
        }
        for (const char* c = suffix; *c != '\0' && k < 23u; ++c) {
            name[k++] = *c;
        }
        bench_line(serial, name, n, best.s, Ruler::hz(),
                   n == 0u ? 0u : static_cast<uint32_t>(static_cast<uint64_t>(n) * Ruler::hz() / wire));
        print(serial, "  ", op.addr == i2c_nobody ? "absent address, " : "",
              "fixed=", static_cast<int32_t>(best.s.wall - wire), " start=", best.start,
              " status=", i2c_status_name(worst == i2c_ok || worst == want ? want : worst), crlf);
        rows[row++] = best.s;
        (void)console_drain();
    }
    // The margin between 16 and 255 bytes: what a byte costs the pump's
    // handlers (the engines take none).
    if (!engines) {
        print(serial, "  per byte: written ", (rows[i2c_row_w255].isr - rows[i2c_row_w16].isr) / 239u,
              " cycles of handler and ", rows[i2c_row_w255].irq - rows[i2c_row_w16].irq,
              " interrupts in 239; read ", (rows[i2c_row_r255].isr - rows[i2c_row_r16].isr) / 239u,
              " cycles and ", rows[i2c_row_r255].irq - rows[i2c_row_r16].irq, " interrupts in 239", crlf);
    }
}

/// Every operation once through `Host` with the vectors' longest entry
/// watched (R5): a pass of its own, so no other line carries the watch.
template <typename Host, typename Speed>
void i2c_watch(Speed speed, bool engines) {
    i2c_take<Host>(engines);
    i2c_watching = true;
    for (const I2cOp& op : i2c_ops) {
        (void)i2c_once<Host>(i2c_request<Host>(op.addr, op.tx, op.rx, speed));
    }
    i2c_watching = false;
}

/// start() called the moment a tenure completed, as an arbiter's dispatch
/// calls the next one: what it spends waiting for the STOP to leave and
/// BUSY to fall, against the same start() on a quiet bus.
void i2c_stop_drain(I2cSpeed speed) {
    i2c_take<I2cPump>(false);
    const auto next = i2c_request<I2cPump>(i2c_peer, 0, 0, speed);
    const I2cOp firsts[] = {{"write", i2c_peer, 2, 0}, {"read", i2c_peer, 0, 2}, {"wr", i2c_peer, 1, 1}};
    for (const I2cOp& op : firsts) {
        const auto r = i2c_request<I2cPump>(op.addr, op.tx, op.rx, speed);
        uint32_t best = UINT32_MAX;
        uint32_t quiet = UINT32_MAX;
        for (uint8_t run = 0; run < 8u; ++run) {
            i2c_quiet();
            i2c_done = false;
            (void)I2cPump::start(r);
            idle_until_set(i2c_done);
            i2c_done = false;
            Stopwatch<Ruler> sw;
            sw.start();
            (void)I2cPump::start(next);
            const uint32_t behind = sw.elapsed();
            idle_until_set(i2c_done);
            const uint32_t q = i2c_once<I2cPump>(next).start;
            best = behind < best ? behind : best;
            quiet = q < quiet ? q : quiet;
        }
        print(serial, "bench i2c.stop after a ", op.name, " n=", static_cast<uint32_t>(op.tx) + op.rx,
              ": start() ", best, " cycles right behind its completion, ", quiet,
              " on a quiet bus - the drain ", best - quiet, " cycles", crlf);
        (void)console_drain();
    }
}
#endif

void ti_i2c() {
    ruler_on();
#if defined(STM32F429xx)
    i2c_out[0] = stmpe_sys_ctrl2;   // a register index: SYS_CTRL2, its reset value after it,
    i2c_out[1] = 0x0F;              // then zeros into the registers that follow
    for (uint16_t i = 2; i < sizeof(i2c_out); ++i) {
        i2c_out[i] = 0;
    }
    i2c_take<I2cPump>(false);
    i2c_ev_max = 0;
    i2c_er_max = 0;
    i2c_dma_max = 0;
    for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
        uint32_t t = i2c_scl_period<I2cDma>(speed);
        print(serial, "  SCL at ", speed == I2cSpeed::fast_400k ? "400" : "100", " kHz: CCR ",
              hex(I2cPump::timing_of(speed).ccr), " states ", I2cPump::scl_hz(speed), " Hz, the wire ",
              t, " cycles a period = ", t != 0u ? Ruler::hz() / t : 0u, " Hz", crlf);
        if (t == 0u) {
            t = Ruler::hz() / I2cPump::scl_hz(speed);
        }
        (void)console_drain();
        if (speed == I2cSpeed::standard_100k) {
            // A read no write opened: the STMPE811's answer, measured.
            i2c_take<I2cPump>(false);
            const uint8_t plain = i2c_once<I2cPump>(i2c_request<I2cPump>(i2c_peer, 0, 1, speed)).status;
            print(serial, "  a plain read of the STMPE811 (no index written first) answers ",
                  i2c_status_name(plain), ": the read procedures are measured through i2c.wr", crlf);
        }
        i2c_out[0] = stmpe_sys_ctrl2;
        i2c_ops_on<I2cPump>("", speed, t, false);
        i2c_ops_on<I2cDma>(".dma", speed, t, true);
        i2c_stop_drain(speed);
        i2c_watch<I2cPump>(speed, false);
        i2c_watch<I2cDma>(speed, true);
    }
    // The device back where its reset leaves it: SYS_CTRL1's soft reset.
    i2c_take<I2cPump>(false);
    i2c_out[0] = stmpe_sys_ctrl1;
    i2c_out[1] = 0x02;
    const uint8_t rst = i2c_once<I2cPump>(i2c_request<I2cPump>(i2c_peer, 2, 0, I2cSpeed::standard_100k)).status;
    idle_for(10u);
    i2c_out[0] = 0x00;
    const uint8_t id = i2c_once<I2cPump>(i2c_request<I2cPump>(i2c_peer, 1, 2, I2cSpeed::standard_100k)).status;
    const bool chip = id == i2c_ok && i2c_in[0] == 0x08 && i2c_in[1] == 0x11;
    i2c_out[0] = stmpe_sys_ctrl2;
    (void)i2c_once<I2cPump>(i2c_request<I2cPump>(i2c_peer, 1, 1, I2cSpeed::standard_100k));
    print(serial, "  the STMPE811 soft-reset (", i2c_status_name(rst), "): CHIP_ID ", chip ? "0x0811" : "WRONG",
          ", SYS_CTRL2 ", hex(i2c_in[0]), crlf);
    print(serial, "  the longest entry of each vector: events ", i2c_ev_max, " cycles, errors ", i2c_er_max,
          ", the streams ", i2c_dma_max, crlf);
    bench.verdict("the device answers its identity after the letter", chip);
#elif defined(STM32F446xx)
    for (uint16_t i = 0; i < 256u; ++i) {
        i2c_out[i] = static_cast<uint8_t>(0xA0u + i);
        i2c_src[i] = static_cast<uint8_t>(0x5Bu * i + 7u);
    }
    i2c_bad = 0;
    print(serial, "  the self-link: I2C1 on PB8/PB9 and FMPI2C1 on PC6/PC7, each the host in turn "
                  "and the other the target at ", hex(i2c_peer), ", served from its own vectors",
          crlf);
    // I2C1 the host, FMPI2C1 the target.
    i2c_ev_max = 0;
    i2c_er_max = 0;
    i2c_dma_max = 0;
    for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
        uint32_t t = i2c_scl_period<I2cDma>(speed);
        print(serial, "  I2C1 at ", speed == I2cSpeed::fast_400k ? "400" : "100", " kHz: CCR ",
              hex(I2cDma::timing_of(speed).ccr), " states ", I2cDma::scl_hz(speed), " Hz, the wire ",
              t, " cycles a period = ", t != 0u ? Ruler::hz() / t : 0u, " Hz", crlf);
        if (t == 0u) {
            t = Ruler::hz() / I2cDma::scl_hz(speed);
        }
        (void)console_drain();
        i2c_ops_on<I2cPump>("", speed, t, false);
        i2c_ops_on<I2cDma>(".dma", speed, t, true);
        i2c_stop_drain(speed);
        i2c_watch<I2cPump>(speed, false);
        i2c_watch<I2cDma>(speed, true);
    }
    fence();   // the handlers wrote the three maxima
    print(serial, "  the longest entry of each I2C1 host vector: events ", i2c_ev_max, " cycles, errors ",
          i2c_er_max, ", the streams ", i2c_dma_max, crlf);
    // FMPI2C1 the host, I2C1 the target.
    i2c_ev_max = 0;
    i2c_er_max = 0;
    i2c_dma_max = 0;
    for (const FmpI2cSpeed speed : {FmpI2cSpeed::standard_100k, FmpI2cSpeed::fast_400k}) {
        uint32_t t = i2c_scl_period<FmpDma>(speed);
        print(serial, "  FMPI2C1 at ", speed == FmpI2cSpeed::fast_400k ? "400" : "100",
              " kHz: TIMINGR states ", FmpDma::scl_hz(speed), " Hz, the wire ", t,
              " cycles a period = ", t != 0u ? Ruler::hz() / t : 0u, " Hz", crlf);
        if (t == 0u) {
            t = Ruler::hz() / FmpDma::scl_hz(speed);
        }
        (void)console_drain();
        i2c_ops_on<FmpPump>(".fmp", speed, t, false);
        i2c_ops_on<FmpDma>(".fmp.dma", speed, t, true);
        i2c_watch<FmpPump>(speed, false);
        i2c_watch<FmpDma>(speed, true);
    }
    fence();
    print(serial, "  the longest entry of each FMPI2C1 host vector: events ", i2c_ev_max,
          " cycles, errors ", i2c_er_max, ", the streams ", i2c_dma_max, crlf);
    i2c_owner = 0;
    I2cDma::release();
    FmpDma::release();
    I2cTarget::release();
    FmpTarget::release();
    print(serial, "  tenures that ended otherwise or moved the wrong bytes: ", i2c_bad, crlf);
    bench.verdict("every tenure ended as it should and moved the right bytes, both hosts, both "
                  "speeds, pump and engines",
                  i2c_bad == 0u);
#else
    bench.skip("letter i: the I2C host is measured on the STM32F429I-DISC1's STMPE811 and the "
               "Nucleo-F446RE's self-link alone");
#endif
    bench.verdict("ran", true);
}

void banner() {
    print(serial, crlf, "bench_stm32f4 - the benchmark skeleton: the ruler, memory, the console, "
          "the tick's floor, the DMA, the SPI host", crlf);
    bench.menu();
}

/// The console's ISR body between its meter's stamps.
[[gnu::always_inline]] inline void console_vector() {
    usart_meter.enter();
    (void)Serial::isr();
    usart_meter.leave();
}

} // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { console_vector(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { console_vector(); }
#else
extern "C" void USART1_IRQHandler() { console_vector(); }
#endif
extern "C" void DMA2_Stream5_IRQHandler() {
    dma_meter.enter();
    if ((PacedRx::service() & PacedRx::flag_complete) != 0u) {
        paced_done = true;
    }
    dma_meter.leave();
}
#if defined(STM32F446xx)
extern "C" void DMA2_Stream2_IRQHandler() {
    dma_meter.enter();
    if (FastSpi::dma_isr()) {
        spi_done = true;
    }
    dma_meter.leave();
}
extern "C" void DMA2_Stream3_IRQHandler() {
    dma_meter.enter();
    if (FastSpi::dma_isr()) {
        spi_done = true;
    }
    dma_meter.leave();
}
/// SPI1's own line, the engined host's error body: a frame its receive
/// stream lost ends the block there (stm32f4/spi.hpp, error_isr()).
extern "C" void SPI1_IRQHandler() {
    dma_meter.enter();
    if (FastSpi::error_isr()) {
        spi_done = true;
    }
    dma_meter.leave();
}
#endif
#if defined(STM32F446xx)
extern "C" void USART6_IRQHandler() {
    loop_meter.enter();
    bool edge = false;
    if (loop_owner == 1u) {
        edge = LoopIrq::isr();
    } else if (loop_owner == 2u) {
        edge = LoopTxe::isr();
    } else if (loop_owner == 3u) {
        edge = LoopDma::isr();
    }
    if (edge) {
        loop_edge_at = Ruler::now();
        loop_edge = true;
    }
    loop_meter.leave();
}
/// The loop's two streams: the transmit engine's completions, and the
/// receive engine's lap marks - whose true is the edge, as the USART's.
[[gnu::always_inline]] inline void loop_dma_vector() {
    loop_dma_meter.enter();
    bool edge = false;
    if (loop_owner == 2u) {
        edge = LoopTxe::dma_isr();
    } else if (loop_owner == 3u) {
        edge = LoopDma::dma_isr();
    }
    if (edge) {
        loop_edge_at = Ruler::now();
        loop_edge = true;
    }
    loop_dma_meter.leave();
}
extern "C" void DMA2_Stream1_IRQHandler() { loop_dma_vector(); }
extern "C" void DMA2_Stream6_IRQHandler() { loop_dma_vector(); }
#endif
#if defined(STM32F446xx)
/// The two hosts' vectors, each block's own: the host's body when that
/// block is the host (owners 1 and 2 the classic, 3 and 4 the FMPI2C1's),
/// the target's otherwise - a byte sink and a pattern source from the
/// address match on.
extern "C" void I2C1_EV_IRQHandler() {
    if (i2c_owner >= 3u) {
        i2c_peer_meter.enter();
        switch (I2cTarget::service()) {
            case I2cClientEvent::addressed:
                i2c_pos = 0;
                i2c_serving = I2cTarget::host_reads();
                I2c<1>::buffer_interrupt(true);
                break;
            case I2cClientEvent::byte_received:
                i2c_sink[i2c_pos & 0xFFu] = I2cTarget::take();
                i2c_pos = static_cast<uint16_t>(i2c_pos + 1u);
                break;
            case I2cClientEvent::byte_wanted:
                // TxE stands between tenures too: a byte stored outside a
                // read wedges the next one (docs/stm32f4/i2c.md), so the
                // buffer vector goes quiet instead.
                if (i2c_serving) {
                    I2cTarget::give(i2c_src[i2c_pos & 0xFFu]);
                    i2c_pos = static_cast<uint16_t>(i2c_pos + 1u);
                } else {
                    I2c<1>::buffer_interrupt(false);
                }
                break;
            case I2cClientEvent::stop:
                i2c_serving = false;
                break;
            default:
                break;
        }
        i2c_peer_meter.leave();
        return;
    }
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 2u ? I2cDma::isr() : I2cPump::isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_ev_max, t0);
    }
    i2c_meter.leave();
}
extern "C" void I2C1_ER_IRQHandler() {
    if (i2c_owner >= 3u) {
        i2c_peer_meter.enter();
        if (I2cTarget::error_service() == I2cClientEvent::nacked) {
            // The host's closing NACK: the byte the shifter asked for ahead
            // of it is dropped by a PE cycle (27.6.1: the address and the
            // timing survive it), held down a few bus cycles.
            i2c_serving = false;
            I2c<1>::disable();
            (void)I2c<1>::enabled();
            (void)I2c<1>::enabled();
            (void)I2c<1>::enabled();
            I2c<1>::enable();
            I2c<1>::ack(true);
        }
        i2c_peer_meter.leave();
        return;
    }
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 2u ? I2cDma::error_isr() : I2cPump::error_isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_er_max, t0);
    }
    i2c_meter.leave();
}
extern "C" void FMPI2C1_EV_IRQHandler() {
    if (i2c_owner <= 2u) {
        i2c_peer_meter.enter();
        switch (FmpTarget::service()) {
            case FmpI2cClientEvent::addressed:
                i2c_pos = 0;
                break;
            case FmpI2cClientEvent::byte_received:
                i2c_sink[i2c_pos & 0xFFu] = FmpTarget::take();
                i2c_pos = static_cast<uint16_t>(i2c_pos + 1u);
                break;
            case FmpI2cClientEvent::byte_wanted:
                FmpTarget::give(i2c_src[i2c_pos & 0xFFu]);
                i2c_pos = static_cast<uint16_t>(i2c_pos + 1u);
                break;
            case FmpI2cClientEvent::nacked:
                FmpTarget::flush();   // the byte asked for ahead of the NACK
                break;
            default:
                break;
        }
        i2c_peer_meter.leave();
        return;
    }
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 4u ? FmpDma::isr() : FmpPump::isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_ev_max, t0);
    }
    i2c_meter.leave();
}
extern "C" void FMPI2C1_ER_IRQHandler() {
    if (i2c_owner <= 2u) {
        i2c_peer_meter.enter();
        (void)FmpTarget::error_service();
        i2c_peer_meter.leave();
        return;
    }
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 4u ? FmpDma::error_isr() : FmpPump::error_isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_er_max, t0);
    }
    i2c_meter.leave();
}
/// The engines' streams: I2C1's on DMA1 6 and 0, the FMPI2C1's on 5 and 2.
template <typename Engined>
[[gnu::always_inline]] inline void i2c_dma_vector() {
    i2c_dma_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (Engined::dma_isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_dma_max, t0);
    }
    i2c_dma_meter.leave();
}
extern "C" void DMA1_Stream6_IRQHandler() { i2c_dma_vector<I2cDma>(); }
extern "C" void DMA1_Stream0_IRQHandler() { i2c_dma_vector<I2cDma>(); }
extern "C" void DMA1_Stream5_IRQHandler() { i2c_dma_vector<FmpDma>(); }
extern "C" void DMA1_Stream2_IRQHandler() { i2c_dma_vector<FmpDma>(); }
#endif
#if defined(STM32F429xx)
extern "C" void I2C3_EV_IRQHandler() {
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 2u ? I2cDma::isr() : I2cPump::isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_ev_max, t0);
    }
    i2c_meter.leave();
}
extern "C" void I2C3_ER_IRQHandler() {
    i2c_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (i2c_owner == 2u ? I2cDma::error_isr() : I2cPump::error_isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_er_max, t0);
    }
    i2c_meter.leave();
}
/// The engines' two streams, DMA1 4 (transmit) and 2 (receive).
[[gnu::always_inline]] inline void i2c_dma_vector() {
    i2c_dma_meter.enter();
    const uint32_t t0 = i2c_watching ? Ruler::now() : 0u;
    if (I2cDma::dma_isr()) {
        i2c_done = true;
    }
    if (i2c_watching) {
        i2c_longest(i2c_dma_max, t0);
    }
    i2c_dma_meter.leave();
}
extern "C" void DMA1_Stream4_IRQHandler() { i2c_dma_vector(); }
extern "C" void DMA1_Stream2_IRQHandler() { i2c_dma_vector(); }
#endif
extern "C" void SysTick_Handler() {
    tick_meter.enter();
    brio::Ticker::tick();
    tick_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool ruler_ok = brio::CycleCounter::init();
    brio::enable_interrupts();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset against the core's load/store floor", tm_memory);
    bench.letter('p', "a print through the console, to the wire's end", tp_print);
    bench.letter('l', "a line printed straight to the console: cold, warm, the transport's runs", tl_line);
    bench.letter('t', "the tick's floor: a second of idle", tt_tick);
    bench.letter('d', "the DMA: copy and fill, a paced transfer, an engined SPI request", td_dma);
    bench.letter('e', "the SPI host above the wire: polled, refused, a request's fixed cost, the two "
                      "ways' fixed costs",
                 te_spi);
    bench.letter('u', "the serial transport on the single-wire loop: transmit, receive, the edge", tu_uart);
    bench.letter('i', "the I2C host above the wire: tenures, their fixed cost, the STOP's drain", ti_i2c);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " ruler=", ruler_ok ? "DWT" : "FAILED",
                    brio::crlf);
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
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
