// bench_stm32 - the benchmark skeleton on the STM32G0 (design/benchmark.md,
// util/bench.hpp): letters that print NUMBERS, one `bench` line per
// operation and size, in the grammar every family prints, plus the flash
// prefetch measured as a column of its own. NOT A TEST: a letter's one
// verdict is "ran", except letter r, whose two verdicts judge the ruler
// every other line is read with.
//
// WHAT IS WIRED. The console is the Nucleo's own ST-LINK virtual COM
// port, USART2 on PA2 (TX) / PA3 (RX) at AF1, 115200 8N1 - the binding of
// console.cpp and test_stm32_platform.cpp (the handler name the reserve
// spells, BRIO_STM32G0_USART2_HANDLER), and the TestBench frame and the
// polled prompt loop of the latter. Letters r, m, p, t and f need nothing
// more. Letters d and e clock SPI1 on PB3/PB4/PB5, letter e with a select
// on PA15 and a D/C on PB6: what they time is the wire's whatever comes
// back on MISO, so they run alike with the pads free or wired to a peer
// board's SPI client, which may answer a frame its select framed (unread
// by the times). Letter u's USART1 runs its own loop on PA9/PA10, any
// far receive pad on PA9 high-impedance (a peer board on its dark
// console). Letter i needs the board's I2C SELF-LINK, two jumpers - PB8
// to PA11 and PB9 to PA12, 2.2 kOhm to 3V3 on each line - and skips
// itself when the wire says they are absent: the same two host pads may
// carry a bus to a peer board instead, whose pull-ups hold them high at
// rest with no client of this board's behind them. NO KERNEL AND NO ACTIVE OBJECT: the
// letters are plain functions and the idle path is called by hand, so
// what is measured is the transport, the runtime and the idle path,
// never a dispatch.
//
// THE CLOCK: HSI16 through the PLL to 64 MHz, PCLK = HCLK
// (stm32g0/clock.hpp), the rate test_stm32_platform runs at. The flash
// then runs at TWO WAIT STATES (RM0444 3.3.4, table 13) behind the
// instruction cache that is on at reset and the prefetch that
// Clock::init() turns on - this family's default - so letters r, m, p
// and t measure the default, and letter f is the prefetch as a column.
//
// THE RULER is `Ruler` below: the SysTick ticker read as cycles
// (cortexm/ticker.hpp's BasicTicker::cycles(), the tick count and
// SysTick's position in its period composed by util/cycle_count.hpp), so
// it counts HCLK cycles and hz() is SysClock::hz, 64 000 000. Its now()
// is always_inline AND flatten, so the whole read - LOAD, the count,
// ICSR, VAL, ICSR, the count, and the compose - lands inline in every
// vector and in every loop that stamps, with no call. (flatten is the
// release build's: the debug preset's -fno-inline switches it off and the
// vectors there call cycles().)
//
// WHERE THE DRIVERS' HOT PATHS RUN FROM (util/placement.hpp): every
// driver this image binds that takes one - the console, the SPI hosts and
// letter u's four ports; the I2C host takes none (stm32g0/i2c.hpp) -
// takes its placement from HotPlace.
// In this file it is InFlash, every body inline in its vector in the
// flash; bench_stm32_ram.cpp is this file with BENCH_HOT_IN_RAM defined,
// HotPlace InRam - each body one instance in SRAM behind the SAME vectors,
// left in the flash - so the two images, letter by letter, are the
// placement's measurement on this family (docs/stm32g0/platform.md,
// "Code in SRAM"). The banner says which image runs.
//
// THE PLATFORM the idle path runs on is brio::BenchIdle<Stm32g0Platform<>,
// Ruler> (`Idle`): every idle turn is a masked call of Idle::idle(),
// which stamps the window around the platform's DSB + WFI + unmask.
//
// THE METERS: one IsrMeter per bound vector - USART2's (`usart_meter`, on
// Ruler) and SysTick's (`tick_meter`, on `TickRuler`). The SysTick
// vector's meter CANNOT run on Ruler: inside the SysTick handler, before
// Ticker::tick() has counted, the exception is active and no longer
// pending (ICSR.PENDSTSET reads 0) while the count still holds the
// previous tick, so cycles() reads one whole period low there and right
// again after the increment - a meter on it would charge every tick a
// period, 64 000 cycles. TickRuler is the counter's POSITION alone,
// period - 1 - VAL: both stamps of the tick vector fall inside one period
// (the handler runs right after the reload that pended it and lasts some
// hundred cycles; no masked section of this app approaches a period), so
// their difference is exact - with one load where Ruler takes six.
//
// What each letter prints:
//
//   r  THE RULER'S SELF-CHECK. delay_us(clock, 999) read on the ruler:
//      verdicts "at least the due cycles" (999 x 64 = 63 936) and "under
//      the due cycles + 5 per cent". 999 and not 1000: cortexm/delay.hpp
//      refuses a wait of one SysTick period or more, and the period is one
//      millisecond here (the line printed shows the refusal of 1000). The
//      ruler and delay_us count the SAME SysTick, so what the check proves
//      is the ruler's COMPOSITION across the tick the wait straddles, not
//      the rate (a wrong SYSCLK would move both alike). Then the
//      instrument's cost, three bench lines with n=0 and wire=0, each the
//      AVERAGE of its run, every field divided by the units and rounded to
//      the nearest (the raw totals on the line above it):
//        ruler   one Ruler::now(), over 1000 reads in a loop (the loop's
//                increment, test and branch and a volatile store of the
//                value are in it);
//        stamp   one enter()+leave() pair of an IsrMeter on Ruler with
//                nothing between, over 1000 pairs, a compiler barrier
//                between pairs so each pair loads and stores the meter's
//                sums as a handler does: irq=1, and isr = what the meter
//                charges an EMPTY body - the floor under USART2's isr
//                (the tick meter's floor is one VAL load and a subtract);
//        window  one idle turn (the masked call, the window's two stamps,
//                the WFI, the tick that ends it, the loop's test on the
//                Stopwatch) over the turns of 100 ms: wall is one tick
//                period, irq=1, and isr is the TICK HANDLER's cycles - it
//                ran inside the window, so busy holds it - and busy - isr
//                is the turn's own cost.
//   m  memcpy and memset (rt/rt.cpp, the word path) of 1, 16, 256 and
//      4096 bytes between two word-aligned static buffers in SRAM, each
//      the BEST of 8 runs on a Stopwatch (the shortest wall, then the
//      fewest interrupts), the length read from a volatile so the call is
//      the runtime's and not an inlined copy. No idle and no interrupt
//      expected: busy = wall, irq and isr whatever tick landed in the best
//      run. ON A PART WITH 8 KBYTES OF SRAM (the STM32G031K8, SRAM_SIZE_MAX
//      in its header) the largest size is 2048: two 4096-byte buffers
//      would be the whole of its RAM.
//      Then the copy at 60 bytes (a printed line's run) and across
//      alignments - memcpy.d1s0, memcpy.d0s1 and memcpy.d1s2, the
//      destination and the source that many bytes past a word - at every
//      size and at 60, against the same floor; then strlen and memchr (the
//      NUL within 64 bytes, as print() asks, or within n + 1 past that)
//      over strings of 15, 50 and the largest size bytes starting on a word and one
//      past it (strlen.s1, memchr.s1), against a load a word, 4 bytes a
//      cycle.
//      The transport's copy table is letter u's.
//   p  a print of 1, 16, 256 and 4096 bytes - print(serial, s) with s a
//      static string in flash of that length (rows of 62 digits and a
//      CRLF; the 1-byte one is the final LF) - then the drain:
//      util/test_wait.hpp's console_drain() over Uart::tx_idle(), which
//      answers for the ring AND the shifter - the resource's TC flag
//      (RM0444 33.8.10: set when the last frame written to TDR has left
//      the shift register, cleared by the TDR write that started it) -
//      bounded on the ruler. Counters before the print and after the drain. busy = wall
//      (the print spins in write_blocking, the drain spins on the flags);
//      irq and isr are the transport's shape. USART2 is a FULL instance,
//      so the default Uart runs it in FIFO mode (stm32g0/usart.hpp's
//      UartTask::fifo_mode) and paces the transmitter on TXFT at "TXFIFO
//      becomes empty": one USART2 interrupt per eight bytes, each refill
//      taking the ring as a run, plus two at the print's start - the
//      first byte goes straight through the idle FIFO into the shift
//      register and the vector is entered once more to find the
//      transmitter disarmed, and the second, pushed before the first has
//      left, goes out alone (2, 5, 35 and 515 entries for the four
//      sizes) - plus the ticks of the run; the line after each bench line
//      gives the two vectors apart.
//      TC means the TXFIFO AND the shift register empty in this mode
//      (RM0444 33.5.5), so the drain still ends on the last frame out.
//   t  the tick's floor: one second (hz cycles on the ruler) of masked
//      Idle::idle() turns with the console drained - not a kernel loop:
//      no kernel runs here. wall = the second, irq = the ticks, isr = the
//      tick handler's cycles, busy = the floor. n=0, wire=0.
//   d  THE DMA ENGINES (stm32g0/dma.hpp), each op the best of 8 runs, the
//      completion an interrupt awaited on the masked idle path (one meter,
//      `dma_meter`, on the three DMA vectors), and after each
//      line the start call alone - "the launch call" / "start()", timed
//      with interrupts masked, one ruler read in it:
//        copy, fill  DmaCopyEngine on DMA1 channel 1, word beats, 16, 256
//                    and letter m's largest size; the data checked after;
//                    the cycles a word by the difference of the two larger
//                    walls and each wall's fixed cost beside it;
//        paced       256 words from a table into one RAM cell by
//                    DmaTxEngine<1, 4, uint32_t> on TIM3's update at 100
//                    kHz, the counter restarted from zero every run so the
//                    first item lands one period after the start: the wall
//                    against the 256 periods, the jitter the spread of the
//                    eight walls;
//        spi.dma     SpiHost<1> on its two engines (uint16_t, DMA1 channels
//                    2 and 3), SPI1 on PB3/PB4/PB5, MISO free or a peer
//                    board's: 64 and 256 frames of 8 bits (`spi.dma`) and of
//                    16 (`spi.dma.w16`) at PCLK/2 and PCLK/8, on the
//                    engines - the wall against the wire.
//   e  THE SPI HOST ABOVE THE WIRE (stm32g0/spi.hpp) on letter d's pads,
//      MISO free or a peer board's, each op the best of 8 runs of start() (the Request
//      built outside the clock, as a client builds it; where the request
//      goes to the engines, the wait for the completion on the masked idle
//      path is inside the clock too), the frames read back into a buffer
//      where the shape reads, every line followed by the wire's cycles,
//      "the rest" above them, and SPI1's FTLVL, FRLVL and OVR read right
//      after the run (both levels zero and the flag clear after every
//      shape: a receive shape that moved every frame both ways, a
//      transmit-only one that cleared the overrun its unread echoes
//      raise):
//        spi.poll    the ENGINELESS SpiHost<1>: 16 and 256 frames of 8 bits
//                    (`spi.poll`) and of 16 (`spi.poll16`) at PCLK/2, PCLK/4
//                    and PCLK/16, POLLED - the whole transaction inside
//                    start(): wall against the wire - in the WRITE shape (rx
//                    null: the transmit-only loop, nothing read back) and,
//                    as `.rx`, in the receive shape (the frames read back
//                    into a buffer, the answers paced by count); and each
//                    shape's frame at PCLK/2 from its two lengths (the fixed
//                    part cancels), the loop's own turn where it outlasts
//                    the wire's frame;
//        refused     an asynchronous request on the same host: start()
//                    answers at once, spi_rejected, both FIFOs empty and the
//                    select high - no frame reached the wire (printed, not
//                    timed);
//        spi.req     THE FIXED COST OF A REQUEST, a DCS command's shapes: a
//                    polled command of one byte and 0, 2 and 15 bytes of
//                    data, write-only, the D/C scripted on PB6 and the
//                    select on PA15 (the select a peer board's client
//                    may see: the times do not read MISO), at PCLK/16; "the rest" above the wire is the price of
//                    a command;
//        spi.async   THE TWO WAYS' FIXED COSTS on letter d's ENGINED host:
//                    64 frames of 8 bits at PCLK/16, write and read, on the
//                    engines (the DMA vector counted apart) and polled
//                    (`spi.e.poll`) through the same call: E is the least
//                    busy of the first's 8 runs (a tick in none), F the rest
//                    of the second above the wire, and E - F, the ruler's
//                    own cycles cancelling, printed for a read and a write.
//                    The page turns them into the length from which the
//                    engines cost the core less, at each rate.
//   f  THE PREFETCH (FLASH_ACR.PRFTEN, RM0444 3.3.5) as a column of its
//      own: the instrument's three cost lines and letters m, p and t run
//      TWICE through stm32g0/flash.hpp's FlashAccel::prefetch() - off,
//      then on - every op suffixed `.pf0` / `.pf1`, and the state the
//      boot left (on, Clock::init()'s default) restored after. The
//      instruction cache (ICEN, on at reset) stays on in both columns.
//      The erratum that would forbid the prefetch, ES0548 2.2.10 (a
//      prefetch may fail on a branch ACROSS BANKS), cannot bite this
//      image: stm32g0/ld/stm32g0b1re.ld gives the linker bank 1 alone,
//      and the G071 and G031 have one bank.
//
//   u  THE SERIAL TRANSPORT ON A LOOP OF ITS OWN (stm32g0/usart.hpp's
//      UartTask): USART1 on PA9, a vector of its own (`loop_meter`) and
//      DMA1 channels 2 and 3 for its engines. uart.tx: 256 and 4096
//      bytes through write_bulk() at 115200, 1 M and 2 Mbaud, full duplex
//      with the receiver on PA10's pull-up, through the interrupt
//      transmitter and the transmit engine, to the last stop bit (TC);
//      busy is the transport's share (the write_bulk() calls that took
//      bytes and the handlers), the thread's wait being a spin.
//      uart.rx: bursts of 16 and 256 bytes round the single wire, the
//      transmitter on its engine so USART1's vector is the receiver's,
//      through the paced receiver and the receive engine. uart.edge: a
//      burst of 17 with the consumer draining on every edge a vector
//      reports, the last edge against TC rising, signed. And the copy
//      into the ring: write_bulk's byte loop against the runtime's
//      memcpy at the lengths a run takes, ends aligned alike and not.
//      2 Mbaud is the loop's top rate: the single wire's rise on the
//      pad's own pull-up (docs/stm32g0/usart.md).
//   i  THE I2C HOST ON THE BOARD'S SELF-LINK (stm32g0/i2c.hpp's I2cHost):
//      I2C1 the host on PB8/PB9, I2C2 a client at 0x42 on PA11/PA12
//      answering from its own vector - the wiring test_stm32_i2c's
//      self-link letters use, 2.2 kOhm to 3V3 on each line, both
//      kernels on PCLK. The letter asks the wire first - each host pad
//      driven both ways against its client pad's opposite internal pull -
//      and skips itself when a jumper is absent; with the jumpers there,
//      lines that read low at rest (no pull-ups) or a client that does
//      not answer a probe of 0x42 fail it. First each line's rise from a
//      released low (the poll's turn included), then at 100 kHz, 400 kHz and 1 MHz (the Fm+ drive on
//      both instances for the last): the SCL period MEASURED as the
//      slope of two engined writes of 16 and 255 bytes, and every op
//      through the engineless host (`i2c.*`) and through the engined host
//      with every Request naming `dma` (`i2c.*.dma`, DmaTxEngine<1, 2> +
//      DmaRxEngine<1, 3>, every half with a buffer on the engines, a read
//      of one included, a write's first byte the preload's):
//      i2c.write and i2c.read of
//      1, 2, 16 and 255 bytes, i2c.wr (one written, a repeated START, 1,
//      2 and 16 read; n counts both), i2c.probe (the client's address)
//      and i2c.probe.nack (0x23, nobody), i2c.write.nack (1 and 2 bytes
//      to 0x23: the NACK named from the address). Each the best of 8
//      runs, the client's received bytes and the host's read bytes and
//      the client's address matches judged after every run; the line's
//      irq and isr are I2C1's vector, the DMA's and the tick's - the
//      client's vector is the instrument's and printed apart, with
//      start() alone (launch_cost) and "the rest" above the wire.
//      Then i2c.cost, the figures a program names its engine by: one
//      Request on the engined host, a write and a read of 1, 2, 3, 4, 8 and
//      16 bytes, its `engine` field the only change between
//      I2cEngine::interrupt and I2cEngine::dma, each side start() plus the
//      host's vector plus the DMA's in one run, the difference printed
//      (i2c_cost_of_engines() below).
//
//      The rise is printed beside the same steps timed on a line already
//      high: the difference is the edge to the input's threshold, to the
//      poll's resolution (a few cycles, some 60 ns; up to some 15, about
//      230 ns, when the edge falls across the time-out's test, made once
//      every four reads of the pad), against the 120 ns an Fm+ edge may
//      take.
//
// THE WIRES (the `wire` field, bytes per second, and why it is the
// limit):
//   print   115200 baud over the ten bits of an 8N1 frame (a start bit,
//           eight data bits, a stop bit): 11 520 B/s. The divisor gives
//           115 107 baud at 64 MHz (BRR 556, 33.5.7), 0.08 per cent slow,
//           so x can never fall below 1.0008 on this line; the configured
//           rate is the figure.
//   memcpy  2 bytes a cycle x hz = 128 000 000 B/s. The Cortex-M0+ reaches
//           SRAM through ONE system bus into the bus matrix (RM0444 2.1,
//           figure 1), the SRAM answers at SYSCLK with no wait state
//           (RM0444 2.3), and LDM and STM cost 1+N cycles for N words -
//           the core's instruction summary, ARM's table as the RP2040
//           datasheet reproduces it for this core (2.4.3.3, table 81),
//           the only copy of the Cortex-M0+'s figures on the desk, and the
//           same 1+N as the Cortex-M0's own (DDI0432C 3.3, table 3-1): a
//           word copied is at least one beat in and one beat out, the +1
//           per instruction, the loop and the instruction fetch (over the
//           same bus, from a flash at two wait states) being the
//           implementation's.
//   memset  4 bytes a cycle x hz = 256 000 000 B/s: one STM beat per word
//           (the same table), nothing loaded.
//   copy    a word in two cycles x hz = 128 000 000 B/s (and fill): RM0444
//           10.4.3, a single DMA transfer is a read and a write over the
//           controller's one AHB master - the same floor as memcpy's.
//   paced   4 bytes x 100 kHz = 400 000 B/s, the request's own rate.
//   spi.dma SCK / 8 bytes a second: PCLK/2 = 32 MHz -> 4 000 000 B/s,
//           PCLK/8 -> 1 000 000; a 16-bit frame is two bytes in sixteen
//           bit times, the same rate.
//   spi.poll, spi.async, spi.req  the same wire: PCLK/4 = 16 MHz ->
//           2 000 000 B/s, PCLK/16 -> 500 000.
//   i2c.*   the tenure's own time on the bus: nine SCL periods a byte
//           with its acknowledge (the address byte included), one period
//           for the START and the STOP together and one more for a
//           repeated START, at the period measured at that speed (the
//           letter prints it beside the register's own figure): the wire
//           field is the tenure's bytes over that time, so x = wall over
//           the bus's time. A probe carries no data byte: n=0, x is "-",
//           and the line after it gives the wire in cycles.
//   r, t    wire=0: an instrument's cost and an idle second carry no
//           bytes.
//
// THE INSTRUMENT'S COST, and how a reader subtracts it: every line is
// RAW. A Stopwatch wall holds about one `ruler` line's wall beyond the
// operation (the tail of the first read and the head of the second);
// USART2's isr holds the `stamp` line's isr per interrupt (what an empty
// body is charged), and busy the whole `stamp` wall per interrupt; an
// idle turn's busy holds the `window` line's busy - isr. A `.pf1` line
// is read against the `.pf1` cost lines, since the prefetch speeds the
// instrument too. Every run starts with the console drained, so that the
// line printed before it is not still going out under it, and the
// counters are read under the platform's critical section (`counters_of`
// says why). Two seams util/bench.hpp states are left open: the
// exception entry and return (the Cortex-M0+'s worst-case entry is 15
// cycles at zero wait states, RP2040 datasheet 2.4.3.6 reproducing ARM's
// figure; the vector and the handler's first lines come from a flash at
// two wait states here) count as idle or as thread, and a handler landing
// between the WFI's return and the window's close counts in both. And one
// of this app's: the counters bracket the Stopwatch from outside, so a
// tick landing between a counters read and the Stopwatch's read is in irq
// and isr and not in wall - one tick, the `window` line's isr, at most at
// either end of a run.
//
// THE G031K8 does not hold the bench whole: its 8 KB of RAM, not its
// flash, is the limit (letter d's buffers alone take most of it), so it
// builds four images there - the skeleton and the SPI host, the DMA, the
// serial transport, the I2C transport (the groups line below; design/
// overview.md, "A suite's image fits the family's smallest chip").
//
// ONE OWNER A CHANNEL (docs/design/dma.md, "The ownership rule"): the
// engined SPI host, letter u's USART1 and letter i's I2C1 each take DMA1's
// channels 2 and 3, so no image carries two of them, on any part - the
// G071RB, the G0B1RE and the G0B1CB build three images (the skeleton
// with the DMA and the SPI host, the serial transport, the I2C
// transport), and a slot whose letter an image does not carry is the
// empty NoDmaEngine there (EngineIf, below). The copy engine owns channel 1 and the paced
// transfer, TIM3's update, channel 4, in every image.
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: groups.g031k8 = rmptfe,d,u,i
// build: groups.g071rb = rmptfed,u,i
// build: groups.g0b1re = rmptfed,u,i
// build: groups.g0b1cb = rmptfed,u,i
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>
#include <cstring>
#include <optional>
#include <span>

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/flash.hpp"
#include "stm32g0/i2c.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/spi.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

// The image's name and where the drivers' hot paths run from (the file
// header): this file is bench_stm32, the flash; bench_stm32_ram.cpp
// defines both and includes it.
#if !defined(BENCH_IMAGE)
#define BENCH_IMAGE "bench_stm32"
#endif
constexpr const char* bench_image = BENCH_IMAGE;
#if defined(BENCH_HOT_IN_RAM)
using HotPlace = InRam;
constexpr const char* hot_in = "SRAM (InRam: the console, the SPI hosts, the loop's ports)";
#else
using HotPlace = InFlash;
constexpr const char* hot_in = "flash (InFlash)";
#endif

// The console pads: USART2_TX on PA2, USART2_RX on PA3, both AF1
// (DS13560 table 13), which is the ST-LINK's virtual COM port.
constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins, 64, 256, NoDmaEngine, NoDmaEngine, UartOptions{}, HotPlace>;
constexpr Serial serial;

constexpr uint32_t console_baud = 115200;

// ---- the rulers ----------------------------------------------------------------

/// The SysTick ticker read as HCLK cycles (the file header).
struct Ruler {
    [[gnu::always_inline, gnu::flatten]] static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The SysTick vector's ruler: the counter's position in its period, exact
/// for a difference of two reads inside one period (the file header says
/// why the tick vector cannot use Ruler). The period's last step is the
/// reload Ticker::init() writes, clock_hz / tps - 1.
struct TickRuler {
    static constexpr uint32_t last = SysClock::hz / Ticker::ticks_per_second - 1u;
    [[gnu::always_inline]] static uint32_t now() { return last - SysTick->VAL; }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<TickRuler>);

using Idle = BenchIdle<Stm32g0Platform<>, Ruler>;
static_assert(Platform<Idle>);

// One meter per bound vector, and the bare one letter r times.
IsrMeter<Ruler, Idle> usart_meter;
IsrMeter<TickRuler, Idle> tick_meter;
IsrMeter<Ruler, Idle> empty_meter;
IsrMeter<Ruler, Idle> dma_meter;   // letters d and e: the three DMA vectors
IsrMeter<Ruler, Idle> loop_meter;  // letter u: USART1's vector
IsrMeter<Ruler, Idle> i2c_meter;    // letter i: I2C1's vector, the host
IsrMeter<Ruler, Idle> target_meter; // letter i: I2C2's, the client

/// The counters at one instant, read UNDER THE MASK although every word
/// of them is atomic on this core: the tick keeps running between two
/// letters' operations, and a tick landing between the read of the
/// meters' cycles and the read of their counts would hand one reading
/// the handler's cycles without its count (measured: a line with irq=0
/// and isr=133 before this guard).
template <typename... Meters>
BenchCounters counters_of(const Meters&... m) {
    const Idle::CriticalSection cs;
    return bench_counters<Idle>(m...);
}
BenchCounters counters() { return counters_of(usart_meter, tick_meter, dma_meter, loop_meter); }

/// The same instant with the two vectors kept apart, for letter p.
struct Snapshot {
    BenchCounters all;
    uint32_t usart_irq;
    uint32_t usart_isr;
    uint32_t tick_irq;
    uint32_t tick_isr;
};
Snapshot snapshot() {
    const Idle::CriticalSection cs;
    return {bench_counters<Idle>(usart_meter, tick_meter), usart_meter.count(), usart_meter.cycles(),
            tick_meter.count(), tick_meter.cycles()};
}

TestBench<Serial> bench;

// ---- the wires (the file header) -----------------------------------------------

constexpr uint32_t print_wire_bps = console_baud / 10u;
constexpr uint32_t memcpy_wire_bps = 2u * SysClock::hz;
constexpr uint32_t memset_wire_bps = 4u * SysClock::hz;

constexpr std::array<uint32_t, 4> print_sizes{1u, 16u, 256u, 4096u};
constexpr uint32_t print_max = 4096u;

/// Two buffers of this size fit every part the app builds for: 2048 where
/// the SRAM is 8 Kbytes (the file header).
constexpr uint32_t mem_max = SRAM_SIZE_MAX >= 0x4000UL ? 4096u : 2048u;
constexpr std::array<uint32_t, 4> mem_sizes{1u, 16u, 256u, mem_max};

/// The op names of one column: the plain run, and letter f's two.
struct OpNames {
    const char* ruler;
    const char* stamp;
    const char* window;
    const char* memcpy;
    const char* memset;
    const char* print;
    const char* tick;
};
constexpr OpNames plain_ops{"ruler", "stamp", "window", "memcpy", "memset", "print", "tick"};
constexpr OpNames pf0_ops{"ruler.pf0",  "stamp.pf0", "window.pf0", "memcpy.pf0",
                          "memset.pf0", "print.pf0", "tick.pf0"};
constexpr OpNames pf1_ops{"ruler.pf1",  "stamp.pf1", "window.pf1", "memcpy.pf1",
                          "memset.pf1", "print.pf1", "tick.pf1"};

// ---- helpers -------------------------------------------------------------------

/// Let the console fall silent: util/test_wait.hpp's console_drain() over
/// tx_idle(), which answers for the ring and for the last frame's stop
/// bit (TC, RM0444 33.8.10). Bounded on the ruler at a tenth of a second,
/// the full 256-byte ring at the wire being 22 ms; false = it gave up.
/// The bench lines' runs drop the answer (a wedged console only lengthens
/// the run after it, and the line prints what it measured); letter r's
/// verdicts and letter p's line act on it.
bool drain() { return console_drain<Ruler, Serial>(100'000u); }

/// A run's numbers divided by its units, rounded to the nearest.
BenchSample per_unit(const BenchSample& s, uint32_t units) {
    const auto avg = [units](uint32_t v) { return (v + units / 2u) / units; };
    return {avg(s.wall), avg(s.busy), avg(s.irq), avg(s.isr)};
}

void print_totals(uint32_t units, const char* what, const BenchSample& s) {
    print(serial, "  over ", units, ' ', what, ": wall=", s.wall, " busy=", s.busy, " irq=", s.irq,
          " isr=", s.isr, crlf);
}

/// The two vectors apart, between two snapshots.
void print_vectors(const Snapshot& a, const Snapshot& b) {
    print(serial, "  usart2: irq=", b.usart_irq - a.usart_irq, " isr=", b.usart_isr - a.usart_isr,
          "  systick: irq=", b.tick_irq - a.tick_irq, " isr=", b.tick_isr - a.tick_isr, crlf);
}

/// The best (shortest wall, then fewest interrupts) of 8 runs of `op` on
/// a Stopwatch, the console drained first so that the bench line printed
/// before it is not still going out under the runs; the barrier after
/// each run keeps what op wrote alive.
template <typename Op>
BenchSample best_of_8(Op op) {
    (void)drain();
    BenchSample best{};
    Stopwatch<Ruler> sw;
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters c0 = counters();
        sw.start();
        op();
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        asm volatile("" ::: "memory");
        if (run == 0u || s.wall < best.wall || (s.wall == best.wall && s.irq < best.irq)) {
            best = s;
        }
    }
    return best;
}

// =============================================================================
// the instrument's cost (letter r, and both columns of letter f)
// =============================================================================
constexpr uint32_t reps = 1000u;

void run_costs(const OpNames& ops) {
    Stopwatch<Ruler> sw;

    // ruler: one read
    {
        (void)drain();
        volatile uint32_t sink = 0;
        const BenchCounters c0 = counters();
        sw.start();
        for (uint32_t i = 0; i < reps; ++i) {
            sink = Ruler::now();
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        (void)sink;
        print_totals(reps, "reads", s);
        bench_line(serial, ops.ruler, 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // stamp: one enter()+leave() pair, nothing between
    {
        (void)drain();
        const BenchCounters c0 = counters_of(usart_meter, tick_meter, empty_meter);
        sw.start();
        for (uint32_t i = 0; i < reps; ++i) {
            empty_meter.enter();
            empty_meter.leave();
            asm volatile("" ::: "memory");
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s =
            bench_sample(wall, c0, counters_of(usart_meter, tick_meter, empty_meter));
        print_totals(reps, "pairs", s);
        bench_line(serial, ops.stamp, 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // window: one idle turn with nothing pending but the tick
    {
        (void)drain();
        const uint32_t turns0 = Idle::idle_turns();
        const BenchCounters c0 = counters();
        sw.start();
        while (sw.elapsed() < Ruler::hz() / 10u) {
            disable_interrupts();
            Idle::idle();
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        const uint32_t turns = Idle::idle_turns() - turns0;
        print_totals(turns, "turns", s);
        bench_line(serial, ops.window, 0u, per_unit(s, turns), Ruler::hz(), 0u);
    }
}

// =============================================================================
// r - the ruler's self-check and the instrument's cost
// =============================================================================
constexpr uint32_t probe_us = 999u;
constexpr uint32_t probe_floor = SysClock::hz / 1'000'000u * probe_us;
static_assert(SysClock::hz % 1'000'000u == 0u, "the floor is exact in whole cycles per microsecond");
/// What the ruler may read past the due cycles, from the release listing.
/// delay_us() counts SysTick's own VAL, the ruler composes the same
/// counter, so the HSI's error cancels and an interrupt inside the wait
/// is counted by both. Between the two ruler samples and outside the
/// counted wait lie: the first read's tail after its VAL load and the
/// call (23 instructions), delay_us()'s entry to its first VAL load (19),
/// its exit (5) and the second read's head to its VAL load (8) - 55
/// instructions, at most 2 cycles each but the call (3) and the push and
/// the pop (5 each): 119, and 16 for LATENCY's two wait states on 8
/// non-sequential fetches; one turn of the poll that overshoots the due
/// count (13 instructions, at most 28 cycles); and one tick handler
/// landing outside the counted wait or on its last turn (under 80
/// cycles, entry and exit included): 243, written 250.
constexpr uint32_t probe_slack = 250u;

void tr_ruler() {
    const bool quiet = drain();
    (void)delay_us(clock, probe_us);   // the wait's code into the instruction cache
    const bool whole_tick_refused = !delay_us(clock, 1000u);

    Stopwatch<Ruler> sw;
    sw.start();
    const bool served = delay_us(clock, probe_us);
    const uint32_t took = sw.elapsed();
    print(serial, "  delay_us(clock, ", probe_us, ") served=", served, ": ", took,
          " cycles on the ruler (floor ", probe_floor, ", top ", probe_floor + probe_slack,
          "); delay_us(clock, 1000) refused=", whole_tick_refused, crlf);
    if (quiet) {
        bench.verdict("the ruler reads delay_us(999) at least the due cycles",
                      served && took >= probe_floor);
        bench.verdict("and at most 250 cycles more: the code around the counted wait, "
                      "one turn of its poll and one tick",
                      took <= probe_floor + probe_slack);
    } else {
        bench.skip("the console did not drain: the timed wait would carry its interrupt");
    }

    run_costs(plain_ops);
    bench.verdict("ran", true);
}

// =============================================================================
// m - memcpy and memset
// =============================================================================
alignas(4) uint8_t mem_src[mem_max + 4u];
alignas(4) uint8_t mem_dst[mem_max + 4u];
volatile uint32_t mem_len = 0;

void run_memory(const OpNames& ops) {
    for (uint32_t i = 0; i < mem_max; ++i) {
        mem_src[i] = static_cast<uint8_t>(i);
    }
    for (const uint32_t n : mem_sizes) {
        mem_len = n;
        const uint32_t len = mem_len;
        const BenchSample s = best_of_8([len] { std::memcpy(mem_dst, mem_src, len); });
        bench_line(serial, ops.memcpy, n, s, Ruler::hz(), memcpy_wire_bps);
    }
    for (const uint32_t n : mem_sizes) {
        mem_len = n;
        const uint32_t len = mem_len;
        const BenchSample s = best_of_8([len] { std::memset(mem_dst, 0x5A, len); });
        bench_line(serial, ops.memset, n, s, Ruler::hz(), memset_wire_bps);
    }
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
constexpr uint32_t scan_sizes[] = {15, 50, mem_max};
volatile size_t scan_sink = 0;

/// One copy of `n` bytes from mem_src + so to mem_dst + dof.
BenchSample copy_at(uint32_t n, uint32_t dof, uint32_t so) {
    return best_of_8([n, dof, so] {
        uint8_t* d = mem_dst + dof;
        const uint8_t* s = mem_src + so;
        uint32_t len = n;
        __asm__ volatile("" : "+r"(len), "+r"(d), "+r"(s));   // a run-time call, never a builtin's expansion
        (void)std::memcpy(d, s, len);
    });
}

/// The copy at 60 bytes and across the three alignments, at every size
/// and at 60.
void copy_alignment_lines() {
    bench_line(serial, "memcpy", line_run_bytes, copy_at(line_run_bytes, 0, 0), Ruler::hz(), memcpy_wire_bps);
    (void)drain();
    for (const CopyAlignment& a : copy_alignments) {
        for (const uint32_t n : mem_sizes) {
            bench_line(serial, a.op, n, copy_at(n, a.dst, a.src), Ruler::hz(), memcpy_wire_bps);
            (void)drain();
        }
        bench_line(serial, a.op, line_run_bytes, copy_at(line_run_bytes, a.dst, a.src), Ruler::hz(), memcpy_wire_bps);
        (void)drain();
    }
}

/// strlen and memchr over a string of n bytes starting `off` past a word:
/// bytes above 0x7F and a NUL at n. memchr is asked for the NUL within 64
/// bytes, as print() asks it, or within n + 1 past that.
void scan_lines(uint32_t off, const char* strlen_op, const char* memchr_op) {
    const uint32_t scan_wire = 4u * Ruler::hz();   // a load a word: 4 bytes a cycle
    for (const uint32_t n : scan_sizes) {
        for (uint32_t i = 0; i < n; ++i) {
            mem_src[off + i] = static_cast<uint8_t>(0x80u | (i * 7u + 1u));
        }
        mem_src[off + n] = 0u;
        const BenchSample a = best_of_8([off] {
            const char* p = reinterpret_cast<const char*>(mem_src + off);
            __asm__ volatile("" : "+r"(p));
            scan_sink = strlen(p);
        });
        bench_line(serial, strlen_op, n, a, Ruler::hz(), scan_wire);
        (void)drain();
        const uint32_t bound = n < 64u ? 64u : n + 1u;
        const BenchSample b = best_of_8([off, bound] {
            const void* p = mem_src + off;
            uint32_t len = bound;
            __asm__ volatile("" : "+r"(p), "+r"(len));
            scan_sink = reinterpret_cast<size_t>(memchr(p, 0, len));
        });
        bench_line(serial, memchr_op, n, b, Ruler::hz(), scan_wire);
        (void)drain();
    }
}

void tm_memory() {
    run_memory(plain_ops);
    copy_alignment_lines();
    scan_lines(0, "strlen", "memchr");
    scan_lines(1, "strlen.s1", "memchr.s1");
    bench.verdict("ran", true);
}

// =============================================================================
// p - a print through the console
// =============================================================================
/// The payload: rows of 62 digits and a CRLF, NUL-terminated; the string
/// of length n is its last n bytes.
constexpr std::array<char, print_max + 1u> payload = [] {
    std::array<char, print_max + 1u> t{};
    for (uint32_t i = 0; i < print_max; ++i) {
        const uint32_t col = i % 64u;
        t[i] = col == 62u ? '\r' : col == 63u ? '\n' : static_cast<char>('0' + (i / 64u + col) % 10u);
    }
    t[print_max] = '\0';
    return t;
}();

void run_print(const OpNames& ops) {
    Stopwatch<Ruler> sw;
    for (const uint32_t n : print_sizes) {
        (void)drain();
        const char* text = payload.data() + (print_max - n);
        const Snapshot v0 = snapshot();
        sw.start();
        print(serial, text);
        const bool drained = drain();
        const uint32_t wall = sw.elapsed();
        const Snapshot v1 = snapshot();
        const BenchSample s = bench_sample(wall, v0.all, v1.all);
        print(serial, crlf);
        bench_line(serial, ops.print, n, s, Ruler::hz(), print_wire_bps);
        print_vectors(v0, v1);
        if (!drained) {
            print(serial, "  (the drain gave up: the line above is not a measurement)", crlf);
        }
    }
}

void tp_print() {
    run_print(plain_ops);
    bench.verdict("ran", true);
}

// =============================================================================
// t - the tick's floor
// =============================================================================
void run_tick(const OpNames& ops) {
    (void)drain();
    Stopwatch<Ruler> sw;
    const BenchCounters c0 = counters();
    sw.start();
    while (sw.elapsed() < Ruler::hz()) {
        disable_interrupts();
        Idle::idle();
    }
    const uint32_t wall = sw.elapsed();
    const BenchSample s = bench_sample(wall, c0, counters());
    bench_line(serial, ops.tick, 0u, s, Ruler::hz(), 0u);
}

void tt_tick() {
    run_tick(plain_ops);
    bench.verdict("ran", true);
}

// =============================================================================
// f - the prefetch, off and on
// =============================================================================
void print_acr() {
    print(serial, "  FLASH_ACR: LATENCY=", FlashWaitStates::get(),
          " ICEN=", FlashAccel::instruction_cache(), " PRFTEN=", FlashAccel::prefetch(), crlf);
}

void tf_prefetch() {
    const bool booted = FlashAccel::prefetch();   // on: Clock::init()'s default
    FlashAccel::prefetch(false);
    print_acr();
    run_costs(pf0_ops);
    run_memory(pf0_ops);
    run_print(pf0_ops);
    run_tick(pf0_ops);

    FlashAccel::prefetch(true);
    print_acr();
    run_costs(pf1_ops);
    run_memory(pf1_ops);
    run_print(pf1_ops);
    run_tick(pf1_ops);

    FlashAccel::prefetch(booted);   // the state the boot left
    print_acr();
    bench.verdict("ran", true);
}

// =============================================================================
// d - the DMA: the engines' cost (stm32g0/dma.hpp)
// =============================================================================
/// A word moved in two cycles: 10.4.3's single transfer is a read and a
/// write over the controller's one AHB master.
constexpr uint32_t dma_wire_bps = 2u * SysClock::hz;

// -- copy and fill: DmaCopyEngine on DMA1 channel 1, word beats
using Copy = DmaCopyEngine<1, 1>;

bool copy_words(uint32_t* dst, const uint32_t* src, uint16_t words, bool fill) {
    return fill ? Copy::fill(dst, src, words) : Copy::copy(dst, src, words);
}

void copy_vector() {
    const uint8_t f = Copy::service();
    if ((f & Copy::flag_error) != 0u) {
        (void)Copy::abandon();
    } else if ((f & Copy::flag_complete) != 0u) {
        (void)Copy::complete();
    }
}

// -- paced: 256 words from a table into one cell on TIM3's update
using T3 = Tim<3>;
using Paced = DmaTxEngine<1, 4, uint32_t>;
// The engine is the suite's, armed by hand on TIM3's update: the suite
// claims its channel for that request (util/dma_owner.hpp).
static_assert(dma_claim<DmaSlotId<1, 4>, DmaOwner<DmaPeriph::tim, 3, DmaSignal::update>>);
constexpr uint32_t paced_hz = 100'000u;
constexpr uint32_t paced_period = SysClock::hz / paced_hz;   // 640 cycles
constexpr uint16_t paced_items = 256u;
static_assert(SysClock::hz % paced_hz == 0u);
uint32_t paced_table[paced_items];
volatile uint32_t paced_cell = 0;

bool paced_start(const uint32_t* table, uint16_t n) {
    return Paced::start(std::span<const uint32_t>(table, n));
}

void paced_vector() {
    const uint8_t f = Paced::service();
    if ((f & Paced::flag_error) != 0u) {
        (void)Paced::abandon();
    } else if ((f & Paced::flag_complete) != 0u) {
        (void)Paced::complete();
    }
}

// -- the engined SPI host: test_stm32_spi's SPI1 pads, free or wired to a
// peer board's client - the time is the wire's whatever comes back on MISO.
/// An engine slot an image whose letters do not use it leaves empty: the
/// three transports below share channels 2 and 3 by number, one per image.
template <bool on, typename Engine>
using EngineIf = std::conditional_t<on, Engine, NoDmaEngine>;
constexpr bool image_spi_engines = test_letter_carried('d') || test_letter_carried('e');
using SpiTx = EngineIf<image_spi_engines, DmaTxEngine<1, 2, uint16_t>>;
using SpiRx = EngineIf<image_spi_engines, DmaRxEngine<1, 3, uint16_t>>;
constexpr SpiPins spi_pins{
    .sck = {'B', 3, PinFunction::af0},
    .miso = {'B', 4, PinFunction::af0},
    .mosi = {'B', 5, PinFunction::af0},
    .nss = {},
};
using SpiHw = SpiHost<1, spi_pins, SpiTx, SpiRx, HotPlace>;
volatile bool spi_done = false;
volatile bool spi_live = false;   // read by the vectors: a plain store would be dead to the compiler
alignas(4) uint8_t spi_tx[512];
alignas(4) uint8_t spi_rx[512];

/// The THREAD'S own cost of starting a block: the call alone, timed with
/// interrupts masked (so a completion that lands at once is served after
/// the second read, not inside the window), the completion waited for
/// outside the clock; the shortest of 8 runs, one ruler read in it.
template <typename Prep, typename Launch, typename Wait>
uint32_t launch_cost(Prep prep, Launch launch, Wait wait) {
    uint32_t best = 0;
    for (uint8_t run = 0; run < 8u; ++run) {
        prep();
        disable_interrupts();
        const uint32_t t0 = Ruler::now();
        asm volatile("" ::: "memory");
        const bool started = launch();
        asm volatile("" ::: "memory");
        const uint32_t d = Ruler::now() - t0;
        enable_interrupts();
        (void)wait(started);
        if (run == 0u || d < best) {
            best = d;
        }
    }
    return best;
}

/// Idle (the masked call of Idle::idle()) until `pending()` falls; false
/// when `budget_ms` ran out first.
template <typename Pending>
bool idle_while(Pending pending, uint32_t budget_ms) {
    const uint32_t t0 = Ticker::millis();
    for (;;) {
        disable_interrupts();
        if (!pending()) {
            enable_interrupts();
            return true;
        }
        if (Ticker::millis() - t0 > budget_ms) {
            enable_interrupts();
            return false;
        }
        Idle::idle();
    }
}

/// best_of_8 with the wait inside the op, a preparation outside the
/// clock, every run's success and the worst wall kept.
template <typename Prep, typename Op>
BenchSample best_of_8_dma(Prep prep, Op op, bool& ok, uint32_t& worst) {
    (void)drain();
    BenchSample best{};
    worst = 0;
    ok = true;
    Stopwatch<Ruler> sw;
    for (uint8_t run = 0; run < 8u; ++run) {
        prep();
        const BenchCounters c0 = counters();
        sw.start();
        const bool done = op();
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        asm volatile("" ::: "memory");
        ok = ok && done;
        if (wall > worst) {
            worst = wall;
        }
        if (run == 0u || s.wall < best.wall || (s.wall == best.wall && s.irq < best.irq)) {
            best = s;
        }
    }
    return best;
}

void run_copy(bool fill) {
    uint32_t* const dst = reinterpret_cast<uint32_t*>(mem_dst);
    const uint32_t* const src = reinterpret_cast<const uint32_t*>(mem_src);
    static uint32_t cell = 0;
    for (uint32_t i = 0; i < mem_max; ++i) {
        mem_src[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    uint32_t walls[3] = {};
    uint8_t k = 0;
    for (const uint32_t n : std::array<uint32_t, 3>{16u, 256u, mem_max}) {
        const uint16_t words = static_cast<uint16_t>(n / 4u);
        cell = 0xA5000000u | n;
        bool ok = false;
        uint32_t worst = 0;
        const BenchSample s = best_of_8_dma(
            [n] { std::memset(mem_dst, 0, n); },
            [&] {
                if (!copy_words(dst, fill ? &cell : src, words, fill)) {
                    return false;
                }
                return idle_while([] { return Copy::busy(); }, 10u);
            },
            ok, worst);
        bool data = ok;
        for (uint32_t i = 0; i < words && data; ++i) {
            data = fill ? dst[i] == cell : dst[i] == src[i];
        }
        bench_line(serial, fill ? "fill" : "copy", n, s, Ruler::hz(), dma_wire_bps);
        const uint32_t launch = launch_cost(
            [] {}, [&] { return copy_words(dst, fill ? &cell : src, words, fill); },
            [](bool started) { return started && idle_while([] { return Copy::busy(); }, 10u); });
        print(serial, "  data ", data ? "exact" : "WRONG", ", worst wall ", worst,
              ", the launch call ", launch, crlf);
        walls[k++] = s.wall;
    }
    // The DMA's own time per word, by the difference of the two larger
    // sizes, and what is left of each wall: the fixed cost of a block.
    const uint32_t big_words = mem_max / 4u;
    const uint32_t per_word_x100 = (walls[2] - walls[1]) * 100u / (big_words - 64u);
    print(serial, "  ", fill ? "fill" : "copy", ": ", per_word_x100 / 100u, '.',
          per_word_x100 % 100u < 10u ? "0" : "", per_word_x100 % 100u,
          " cycles a word (", mem_max, " - 256 bytes); fixed cost");
    const uint32_t sizes[3] = {16u, 256u, mem_max};
    for (uint8_t i = 0; i < 3u; ++i) {
        const uint32_t dma = (sizes[i] / 4u) * per_word_x100 / 100u;
        print(serial, " n=", sizes[i], ':', walls[i] > dma ? walls[i] - dma : 0u);
    }
    print(serial, crlf);
}

void run_paced() {
    for (uint16_t i = 0; i < paced_items; ++i) {
        paced_table[i] = 0x5A000000u | i;
    }
    T3::init();
    (void)T3::configure({.prescaler = 0, .period = paced_period - 1u});
    Paced::arm(&paced_cell, T3::dma_update_request());
    bool ok = false;
    uint32_t worst = 0;
    const BenchSample s = best_of_8_dma(
        [] {
            // The counter from zero and the request line down, so the
            // first item lands one whole period after the start.
            T3::enable(false);
            T3::interrupts(T3::update_dma, false);
            T3::set_count(0);
            T3::clear_flags(TIM_SR_UIF);
            T3::interrupts(T3::update_dma, true);
        },
        [] {
            if (!paced_start(paced_table, paced_items)) {
                return false;
            }
            T3::enable(true);
            const bool done = idle_while([] { return Paced::busy(); }, 20u);
            T3::enable(false);
            return done;
        },
        ok, worst);
    // The launch alone, the timer stopped so nothing is served under it.
    const uint32_t launch = launch_cost(
        [] {}, [] { return paced_start(paced_table, paced_items); },
        [](bool started) {
            if (started) {
                Paced::stop();
            }
            return true;
        });
    T3::interrupts(T3::update_dma, false);
    T3::release();
    Paced::stop();
    constexpr uint32_t nominal = paced_items * paced_period;
    bench_line(serial, "paced", paced_items * 4u, s, Ruler::hz(), paced_hz * 4u);
    print(serial, "  ", paced_items, " words at ", paced_hz, " Hz into one cell: nominal ",
          nominal, " cycles, best wall ", s.wall, " (+", s.wall - nominal, "), worst ", worst,
          " (+", worst - nominal, "), jitter ", worst - s.wall, ", the launch call ", launch,
          ", cell ", hex(paced_cell),
          ok ? "" : " - A RUN TIMED OUT", crlf);
}

void run_spi(SpiDataSize bits, SpiClock rate, uint16_t div) {
    const bool wide = bits == SpiDataSize::bits16;
    for (const uint16_t frames : {uint16_t{64}, uint16_t{256}}) {
        const uint32_t bytes = wide ? 2u * frames : frames;
        bool ok = false;
        uint32_t worst = 0;
        const BenchSample s = best_of_8_dma(
            [] {},
            [=] {
                SpiHw::Request r{};
                r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_tx));
                r.rx = lend<Lease::reply>(spi_rx);
                r.len = frames;
                r.clock = rate;
                r.mode = SpiMode::mode0;
                r.bits = bits;
                r.engine = SpiEngine::dma;
                spi_done = false;
                if (SpiHw::start(r)) {
                    return true;
                }
                if (!idle_while([] { return !spi_done; }, 20u)) {
                    (void)SpiHw::recover();
                    return false;
                }
                return true;
            },
            ok, worst);
        // start() alone: the Request built outside the clock.
        SpiHw::Request lr{};
        lr.engine = SpiEngine::dma;
        lr.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_tx));
        lr.rx = lend<Lease::reply>(spi_rx);
        lr.len = frames;
        lr.clock = rate;
        lr.mode = SpiMode::mode0;
        lr.bits = bits;
        const uint32_t launch = launch_cost(
            [] { spi_done = false; }, [&] { return SpiHw::start(lr); },
            [](bool done) {
                if (done || idle_while([] { return !spi_done; }, 20u)) {
                    return true;
                }
                (void)SpiHw::recover();
                return false;
            });
        const uint32_t wire_bps = SysClock::hz / div / 8u;
        bench_line(serial, wide ? "spi.dma.w16" : "spi.dma", bytes, s, Ruler::hz(), wire_bps);
        const uint32_t wire_cycles = bytes * 8u * div;
        print(serial, "  ", frames, wide ? " 16-bit" : " 8-bit", " frames at PCLK/", div,
              ": the wire ", wire_cycles, " cycles, the rest ",
              s.wall > wire_cycles ? s.wall - wire_cycles : 0u, ", worst wall ", worst,
              ", start() ", launch,
              ok ? "" : " - A TRANSACTION TIMED OUT", crlf);
    }
}

void td_dma() {
    print(serial, "  copy/fill: DMA1 channel 1, word beats, memory to memory; paced: "
                  "DMA1 channel 4 on TIM3's update; spi: DmaTxEngine<1, 2> + "
                  "DmaRxEngine<1, 3> (uint16_t)",
          crlf);
    Copy::arm();
    run_copy(false);
    run_copy(true);
    run_paced();
    for (uint16_t i = 0; i < 512u; ++i) {
        spi_tx[i] = static_cast<uint8_t>(0x30u + i);
    }
    (void)SpiHw::init(clock);
    spi_live = true;
    run_spi(SpiDataSize::bits8, SpiClock::div2, 2u);
    run_spi(SpiDataSize::bits8, SpiClock::div8, 8u);
    run_spi(SpiDataSize::bits16, SpiClock::div2, 2u);
    run_spi(SpiDataSize::bits16, SpiClock::div8, 8u);
    spi_live = false;
    SpiHw::release();
    bench.verdict("ran", true);
}

// =============================================================================
// e - the SPI host above the wire: the polled loop, the refusal, a request's
//     fixed cost, the two ways' fixed costs (stm32g0/spi.hpp over
//     design/spi-bus.md)
// =============================================================================
/// The ENGINELESS host on letter d's pads: its polled loop is what an
/// engined host runs a polled request and the command phase of a request
/// naming the engines on, and what a host with no engines runs for
/// everything.
using SpiSw = SpiHost<1, spi_pins, NoDmaEngine, NoDmaEngine, HotPlace>;
/// The select and the D/C of `spi.req`: PA15 (the SPI suite's own chip
/// select on this board, a peer board's select where one is wired) and
/// PB6.
using ReqCs = Pin<'A', 15>;
using ReqDc = Pin<'B', 6>;
static const uint8_t req_cmd[1] = {0x2C};   // a DCS memory write's opcode

/// The DMA vectors' meter alone, between two instants: its count and its
/// cycles, read under the mask as counters() are.
struct VectorSample {
    uint32_t irq;
    uint32_t isr;
};
VectorSample dma_vector() {
    const Idle::CriticalSection cs;
    return {dma_meter.count(), dma_meter.cycles()};
}

/// What run_host() found: the best run (the shortest wall, then the
/// fewest interrupts) and the least busy of the eight.
struct HostSample {
    BenchSample best;
    uint32_t least_busy;
};

/// One operation of letter e through `Host`: `frames` frames of `bits`
/// at `rate`, polled or asynchronous, after an optional command phase of
/// `cmd_len` frames with the D/C scripted; the best of 8 runs on the
/// Stopwatch, every run's completion required. The bench line, then a
/// line with the wire's cycles, "the rest" above them, the FIFO levels
/// and the overrun flag read after the run, and - where a request went
/// to the engines - the DMA vectors' interrupts and cycles.
template <typename Host>
HostSample run_host(const char* op, SpiDataSize bits, SpiClock rate, uint16_t div, bool polled,
                    uint16_t frames, uint8_t cmd_len, PinRef cs, PinRef dc, bool read_back) {
    const bool wide = bits == SpiDataSize::bits16;
    const uint32_t bytes = (wide ? 2u : 1u) * (static_cast<uint32_t>(frames) + cmd_len);
    // The Request, built OUTSIDE the clock: what is timed is start() and,
    // on the engines, the wait for its completion on the idle path.
    typename Host::Request r{};
    r.cs = cs;
    r.dc = dc;
    if (cmd_len != 0u) {
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(req_cmd));
        r.cmd_len = cmd_len;
    }
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_tx));
    if (read_back) {
        r.rx = lend<Lease::reply>(spi_rx);
    }
    r.len = frames;
    r.clock = rate;
    r.mode = SpiMode::mode0;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;

    (void)drain();
    BenchSample best{};
    uint32_t least_busy = 0;
    uint32_t worst = 0;
    bool ok = true;
    bool engined = false;
    uint8_t ftlvl = 0;
    uint8_t frlvl = 0;
    bool ovr = false;
    VectorSample v0{};
    VectorSample v1{};
    Stopwatch<Ruler> sw;
    for (uint8_t run = 0; run < 8u; ++run) {
        spi_done = false;
        v0 = dma_vector();
        const BenchCounters c0 = counters();
        sw.start();
        bool done = Host::start(r);
        const bool went = !done;
        if (!done) {
            done = idle_while([] { return !spi_done; }, 20u);
        }
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, counters());
        asm volatile("" ::: "memory");
        // The flags right after the run; the levels must both be zero on
        // a transaction that moved every frame both ways.
        ftlvl = Host::Resource::tx_level();
        frlvl = Host::Resource::rx_level();
        ovr = Host::Resource::overrun();
        v1 = dma_vector();
        if (!done) {
            (void)Host::recover();
        }
        ok = ok && done;
        engined = went;
        if (wall > worst) {
            worst = wall;
        }
        if (run == 0u || s.wall < best.wall || (s.wall == best.wall && s.irq < best.irq)) {
            best = s;
        }
        if (run == 0u || s.busy < least_busy) {
            least_busy = s.busy;
        }
    }
    const BenchSample& s = best;
    const uint32_t wire_bps = SysClock::hz / div / 8u;
    bench_line(serial, op, bytes, s, Ruler::hz(), wire_bps);
    const uint32_t wire_cycles = bytes * 8u * div;
    print(serial, "  ", cmd_len != 0u ? "cmd 1 + " : "", frames, wide ? " 16-bit" : " 8-bit",
          " frames at PCLK/", div, ": the wire ", wire_cycles, " cycles, the rest ",
          s.wall > wire_cycles ? s.wall - wire_cycles : 0u, ", worst wall ", worst,
          "; after the run FTLVL ", ftlvl, " FRLVL ", frlvl, " OVR ", ovr ? 1u : 0u);
    if (engined) {
        const uint32_t irq = v1.irq - v0.irq;
        const uint32_t isr = v1.isr - v0.isr;
        print(serial, "; on the engines, the DMA vector (the last run): irq ", irq, ", isr ",
              (isr + irq / 2u) / (irq == 0u ? 1u : irq), " an entry; the least busy ", least_busy);
    } else if (!polled) {
        print(serial, "; asynchronous, run polled inside start()");
    }
    print(serial, ok ? "" : " - A TRANSACTION TIMED OUT", crlf);
    return {best, least_busy};
}

/// A figure in hundredths, printed as a decimal.
void print_hundredths(uint32_t v) {
    print(serial, v / 100u, '.', v % 100u < 10u ? "0" : "", v % 100u);
}

void te_host() {
    print(serial, "  SpiHost<1> without engines, then letter d's engined one, on SPI1 "
                  "PB3/PB4/PB5, MISO free or a peer's; spi.req's select PA15, D/C PB6",
          crlf);
    for (uint16_t i = 0; i < 512u; ++i) {
        spi_tx[i] = static_cast<uint8_t>(0x30u + i);
    }
    ReqCs::output(true);
    ReqDc::output(true);
    (void)SpiSw::init(clock);
    // The polled loop in both shapes - the WRITE (rx null: nothing read
    // back) and the receive (`.rx`: the frames read back into a buffer) -
    // 16 and 256 frames, both widths, at PCLK/2, PCLK/4 and PCLK/16, the
    // select on PA15 and no D/C.
    struct Op {
        const char* name;
        bool wide;
        bool read_back;
    };
    constexpr Op ops[4] = {
        {"spi.poll", false, false},
        {"spi.poll.rx", false, true},
        {"spi.poll16", true, false},
        {"spi.poll16.rx", true, true},
    };
    uint32_t at_div2[4][2] = {};
    for (uint8_t k = 0; k < 4u; ++k) {
        const Op& op = ops[k];
        const SpiDataSize bits = op.wide ? SpiDataSize::bits16 : SpiDataSize::bits8;
        for (const uint16_t div : {uint16_t{2}, uint16_t{4}, uint16_t{16}}) {
            const SpiClock rate = div == 2u   ? SpiClock::div2
                                  : div == 4u ? SpiClock::div4
                                              : SpiClock::div16;
            uint8_t i = 0;
            for (const uint16_t frames : {uint16_t{16}, uint16_t{256}}) {
                const HostSample h = run_host<SpiSw>(op.name, bits, rate, div, true, frames, 0,
                                                     ReqCs::ref(), {}, op.read_back);
                if (div == 2u) {
                    at_div2[k][i] = h.best.wall;
                }
                ++i;
            }
        }
    }
    // Each shape's frame at PCLK/2, from the two lengths: the fixed part
    // cancels, and the wire's frame is 16 cycles a byte, 32 a half-word.
    print(serial, "  the loop's frame at PCLK/2 (256 - 16 frames), against the wire's 16 and 32:");
    for (uint8_t k = 0; k < 4u; ++k) {
        print(serial, ' ', ops[k].name, ' ');
        print_hundredths((at_div2[k][1] - at_div2[k][0]) * 100u / 240u);
    }
    print(serial, crlf);

    // An asynchronous request on a host with no engines: refused at once,
    // the wire untouched.
    {
        SpiSw::Request a{};
        a.engine = SpiEngine::dma;
        a.cs = ReqCs::ref();
        a.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_tx));
        a.len = 16;
        a.clock = SpiClock::div16;
        const bool done = SpiSw::start(a);
        print(serial, "  refused: an asynchronous request on the engineless host - start() ",
              done ? "true" : "FALSE", ", status ", SpiSw::status(),
              SpiSw::status() == spi_rejected ? " (spi_rejected)" : " (NOT spi_rejected)",
              ", FTLVL ", SpiSw::Resource::tx_level(), " FRLVL ", SpiSw::Resource::rx_level(),
              ", the select ", ReqCs::read() ? "high" : "LOW", crlf);
    }

    // The fixed cost of a request: a polled command of one byte and 0, 2
    // and 15 bytes of data (a DCS command's shapes), write-only, the D/C
    // scripted, at PCLK/16.
    for (const uint16_t data : {uint16_t{0}, uint16_t{2}, uint16_t{15}}) {
        (void)run_host<SpiSw>("spi.req", SpiDataSize::bits8, SpiClock::div16, 16u, true, data, 1,
                              ReqCs::ref(), ReqDc::ref(), false);
    }
    SpiSw::release();

    // The two ways' fixed costs on the engined host: the same 64-frame
    // request on the engines at PCLK/16 and polled, through the same call.
    (void)SpiHw::init(clock);
    spi_live = true;
    uint32_t over[2] = {};
    uint32_t engines[2] = {};
    uint32_t loop[2] = {};
    for (uint8_t read = 0; read < 2u; ++read) {
        const HostSample e = run_host<SpiHw>(read != 0u ? "spi.async.rx" : "spi.async",
                                             SpiDataSize::bits8, SpiClock::div16, 16u, false, 64, 0,
                                             ReqCs::ref(), {}, read != 0u);
        const HostSample f = run_host<SpiHw>(read != 0u ? "spi.e.poll.rx" : "spi.e.poll",
                                             SpiDataSize::bits8, SpiClock::div16, 16u, true, 64, 0,
                                             ReqCs::ref(), {}, read != 0u);
        const uint32_t wire = 64u * 8u * 16u;
        const uint32_t rest = f.best.wall > wire ? f.best.wall - wire : 0u;
        engines[read] = e.least_busy;
        loop[read] = rest;
        over[read] = e.least_busy > rest ? e.least_busy - rest : 0u;
    }
    spi_live = false;
    SpiHw::release();
    print(serial, "  E (the engines' least busy): read ", engines[1], ", written ", engines[0],
          "; F (the polled rest above the wire): read ", loop[1], ", written ", loop[0], "; E - F: read ",
          over[1], ", written ", over[0], crlf);
    bench.verdict("ran", true);
}

// =============================================================================
// u - the serial transport on a loop of its own: USART1 on PA9
//     (stm32g0/usart.hpp's UartTask over design/serial.md)
// =============================================================================
/// USART1_TX on PA9 and USART1_RX on PA10, AF1 (DS13560 table 13): two pads
/// nothing on the Nucleo-64s drives. The TRANSMIT ops run full duplex with
/// the receiver on PA10's pull-up, so USART1's vector serves the
/// transmitter alone; the RECEIVE ops run the single wire (33.5.15), the
/// instance hearing its own frames, with the transmitter on its engine so
/// that USART1's vector serves the receiver alone.
constexpr UartPins loop_pins{
    .tx = {'A', 9, PinFunction::af1},
    .rx = {'A', 10, PinFunction::af1},
};
/// The single wire is DRIVEN - push-pull while a frame goes out, the pull-up
/// holding it between frames: PA9 also carries the link wire to the far
/// board's receive pad (hi-Z under its dark console), and the open drain's
/// rise on the pad's 40 k pull-up into that load gives out above 460800.
constexpr UartOptions single_wire =
    uart_half_duplex({.tx_speed = PinSpeed::very_high, .single_wire_push_pull = true});

/// The rings: a 256-byte burst needs a 512-byte receive ring; the 8 KB part
/// takes a quarter of everything (and its long burst is 64 bytes).
constexpr bool loop_big = SRAM_SIZE_MAX >= 0x4000UL;
constexpr uint32_t loop_rx_ring = loop_big ? 512u : 128u;
constexpr uint32_t loop_tx_ring = loop_big ? 256u : 64u;
constexpr uint32_t loop_long = loop_big ? 256u : 64u;

using LoopTx = EngineIf<test_letter_carried('u'), DmaTxEngine<1, 2>>;
using LoopRx = EngineIf<test_letter_carried('u'), DmaRxEngine<1, 3>>;
using TxPlain = Uart<1, loop_pins, 16, loop_tx_ring, NoDmaEngine, NoDmaEngine, UartOptions{}, HotPlace>;
using TxEngined = Uart<1, loop_pins, 16, loop_tx_ring, LoopTx, NoDmaEngine, UartOptions{}, HotPlace>;
using RxPlain =
    Uart<1, loop_pins, loop_rx_ring, loop_tx_ring, LoopTx, NoDmaEngine, single_wire, HotPlace>;
using RxEngined = Uart<1, loop_pins, loop_rx_ring, loop_tx_ring, LoopTx, LoopRx, single_wire, HotPlace>;

enum class LoopMode : uint8_t { none, tx_plain, tx_engined, rx_plain, rx_engined };
volatile LoopMode loop_mode = LoopMode::none;   // read by the vectors
volatile uint32_t edge_at = 0;                  // the ruler at the last edge a vector reported
volatile uint32_t edge_count = 0;

/// The rates: the console's, about 1 Mbaud, and the loop's top rate - 2
/// Mbaud, where the single wire's rise on the pad's own 40 k pull-up still
/// carries a frame (docs/stm32g0/usart.md, "The baud generator"); the
/// generator itself reaches 4 Mbaud (USARTDIV 16 at 64 MHz).
constexpr std::array<uint32_t, 3> loop_rates{115200u, 1'000'000u, 2'000'000u};

/// The vector pair apart, between two instants.
struct LoopSnap {
    uint32_t usart_irq, usart_isr, dma_irq, dma_isr;
};
LoopSnap loop_snap() {
    const Idle::CriticalSection cs;
    return {loop_meter.count(), loop_meter.cycles(), dma_meter.count(), dma_meter.cycles()};
}
void print_loop(const LoopSnap& a, const LoopSnap& b) {
    print(serial, "  usart1: irq=", b.usart_irq - a.usart_irq, " isr=", b.usart_isr - a.usart_isr,
          "  dma: irq=", b.dma_irq - a.dma_irq, " isr=", b.dma_isr - a.dma_isr, crlf);
}

std::span<const uint8_t> payload_bytes(uint32_t from, uint32_t n) {
    return {reinterpret_cast<const uint8_t*>(payload.data()) + from, n};
}

template <typename T>
bool loop_up(LoopMode mode, uint32_t baud) {
    // The vector serves T from the init on: the receiver time-out rises
    // as the receiver is enabled (33.8.10's note), before a byte moves.
    loop_mode = mode;
    const bool ok = T::init(clock, baud);
    T::clear_errors();
    // TE's idle frame (33.5.5) and anything the pad saw on the way: four
    // frames of ten bits, rounded up to the next microsecond.
    spin_us<Ruler>(40'000'000u / baud + 1u);
    uint8_t junk = 0;
    while (T::read_byte(junk)) {
    }
    return ok;
}

bool loop_tc() { return (Usart<1>::status() & UsartFlag::tc) != 0u; }

/// uart.tx: n bytes of the payload through write_bulk(), refused runs
/// retried, then the wire to its last stop bit (TC). busy is the
/// TRANSPORT'S share - every write_bulk() call that took bytes and the
/// handlers - because the thread here waits by spinning, which a program
/// with a kernel would spend idle.
template <typename T>
void run_uart_tx(const char* op, LoopMode mode, uint32_t baud, uint32_t n) {
    (void)drain();
    if (!loop_up<T>(mode, baud)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    Stopwatch<Ruler> sw;
    const BenchCounters c0 = counters();
    const LoopSnap v0 = loop_snap();
    uint32_t thread = 0;
    sw.start();
    uint32_t sent = 0;
    const uint32_t budget = SysClock::hz / (baud / 10u) * n * 2u + SysClock::hz / 100u;
    while (sent < n && sw.elapsed() < budget) {
        const uint32_t a = Ruler::now();
        const uint32_t k = T::write_bulk(payload_bytes(print_max - n + sent, n - sent));
        if (k != 0u) {
            thread += Ruler::now() - a;
            sent += k;
        }
    }
    while (!(T::tx_idle() && loop_tc()) && sw.elapsed() < budget) {
    }
    const uint32_t wall = sw.elapsed();
    const LoopSnap v1 = loop_snap();
    BenchSample s = bench_sample(wall, c0, counters());
    s.busy = thread + (v1.usart_isr - v0.usart_isr) + (v1.dma_isr - v0.dma_isr);
    const uint32_t actual = T::actual_baud(SysClock::pclk_hz);
    T::release();
    loop_mode = LoopMode::none;
    print(serial, "  ", op, " at ", baud, " baud (", actual, "), sent ", sent,
          ", the thread's write_bulk ", thread, crlf);
    bench_line(serial, op, n, s, Ruler::hz(), baud / 10u);
    print_loop(v0, v1);
}

/// uart.rx: a burst of n bytes round the single wire, the transmitter on
/// its engine; wall from the first byte queued to the last one in the
/// receive ring, the data checked after.
template <typename T>
void run_uart_rx(const char* op, LoopMode mode, uint32_t baud, uint32_t n) {
    (void)drain();
    if (!loop_up<T>(mode, baud)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    Stopwatch<Ruler> sw;
    const BenchCounters c0 = counters();
    const LoopSnap v0 = loop_snap();
    sw.start();
    uint32_t sent = 0;
    const uint32_t budget = SysClock::hz / (baud / 10u) * n * 2u + SysClock::hz / 100u;
    while (sent < n && sw.elapsed() < budget) {
        sent += T::write_bulk(payload_bytes(sent, n - sent));
    }
    while (static_cast<uint32_t>(T::rx_pending()) < n && sw.elapsed() < budget) {
    }
    const uint32_t wall = sw.elapsed();
    const LoopSnap v1 = loop_snap();
    const BenchSample s = bench_sample(wall, c0, counters());
    uint8_t got[loop_long];
    const uint32_t read = T::read_bulk({got, n});
    uint32_t wrong = 0;
    for (uint32_t i = 0; i < read; ++i) {
        if (got[i] != static_cast<uint8_t>(payload[i])) {
            ++wrong;
        }
    }
    print(serial, "  ", op, " at ", baud, " baud: ", read, " of ", n, " back, ", wrong,
          " wrong, ORE ", T::hw_overruns(), " FE ", T::frame_errors(), " ring overruns ",
          T::rx_overruns(), crlf);
    T::release();
    loop_mode = LoopMode::none;
    bench_line(serial, op, n, s, Ruler::hz(), baud / 10u);
    print_loop(v0, v1);
}

/// uart.edge: a burst of 17 bytes - one past a multiple of any FIFO level,
/// so the tail is the edge's to deliver - with the consumer draining on
/// every edge a vector reports; wall = the ruler at the LAST edge minus the
/// ruler at the burst's last stop bit (TC rising), signed: an edge that
/// came before the stop bit ended prints negative.
template <typename T>
void run_uart_edge(const char* op, LoopMode mode, uint32_t baud) {
    constexpr uint32_t n = 17u;
    (void)drain();
    if (!loop_up<T>(mode, baud)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    const uint32_t frame = SysClock::hz / (baud / 10u);
    edge_count = 0;
    uint32_t seen = 0;
    uint32_t got = 0;
    uint32_t wrong = 0;
    bool tc_seen = false;
    uint32_t tc_at = 0;
    Usart<1>::clear_flags(UsartClear::tc);
    // Whole: 17 bytes into a ring of 64 at least, empty after loop_up().
    (void)T::write_bulk(payload_bytes(0, n));
    const uint32_t t0 = Ruler::now();
    const uint32_t settle = 4u * frame + SysClock::hz / 250u;   // 4 ms past the tail
    for (;;) {
        if (!tc_seen && loop_tc()) {
            tc_at = Ruler::now();
            tc_seen = true;
        }
        if (edge_count != seen) {
            seen = edge_count;
            for (;;) {
                const std::span<const uint8_t> run = T::read_span();
                if (run.empty()) {
                    break;
                }
                for (const uint8_t b : run) {
                    if (b != static_cast<uint8_t>(payload[got])) {
                        ++wrong;
                    }
                    ++got;
                }
                (void)T::consume(static_cast<uint32_t>(run.size()));
            }
        }
        const uint32_t now = Ruler::now();
        if ((tc_seen && now - tc_at > settle) || now - t0 > SysClock::hz / 10u) {
            break;
        }
    }
    T::release();
    loop_mode = LoopMode::none;
    const int32_t latency = static_cast<int32_t>(edge_at - tc_at);
    print(serial, "  ", op, " at ", baud, " baud: ", got, " of ", n, " bytes (", wrong,
          " wrong) on ", edge_count, " edges; the last edge ", latency, " cycles after the "
          "last stop bit = ", latency * 100 / static_cast<int32_t>(frame), "/100 of a frame",
          tc_seen ? "" : " (TC NEVER SEEN)", crlf);
    // The grammar's line with a SIGNED wall: the edge may precede the stop
    // bit's end (a receiver flag rises at the stop bit's middle).
    print(serial, "bench ", op, " n=", n, " wall=", latency, " busy=- irq=", edge_count,
          " isr=- rate=- wire=- x=-", crlf);
}

/// write_bulk()'s copy: its byte loop (the shape in stm32g0/usart.hpp's
/// write_bulk, two pointers and the test at the bottom) against the
/// runtime's memcpy, at the lengths a run takes, with the source and the
/// destination sharing their word alignment and not: the cycles of one
/// copy, over 64 copies, the ruler's own read taken out.
alignas(4) uint8_t copy_src[136];
alignas(4) uint8_t copy_dst[136];
volatile uint32_t copy_len = 0;

// The loop is write_bulk's own; the attribute keeps GCC from replacing
// it with a call to memcpy, which it does here (a global destination) and
// does not do inside write_bulk (the listing).
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
uint32_t time_byte_loop(uint32_t off_dst, uint32_t k) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        const uint8_t* from = copy_src;
        uint8_t* to = copy_dst + off_dst;
        uint8_t* const end = to + k;
        do {
            *to++ = *from++;
        } while (to != end);
        asm volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_memcpy(uint32_t off_dst) {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        std::memcpy(copy_dst + off_dst, copy_src, copy_len);
        asm volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}
[[gnu::noinline]] uint32_t time_empty() {
    const uint32_t t0 = Ruler::now();
    for (uint32_t rep = 0; rep < 64u; ++rep) {
        asm volatile("" ::: "memory");
    }
    return Ruler::now() - t0;
}

void run_copy_crossover() {
    (void)drain();
    uint32_t empty = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t e = time_empty();
        empty = e < empty ? e : empty;
    }
    print(serial, "  write_bulk's copy, cycles a copy (byte loop / memcpy), aligned and "
          "dst+1:", crlf);
    for (const uint32_t k : {1u, 2u, 4u, 8u, 12u, 16u, 20u, 24u, 32u, 48u, 64u, 128u}) {
        copy_len = k;
        uint32_t best[4] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint32_t r[4] = {time_byte_loop(0, k), time_memcpy(0), time_byte_loop(1, k),
                                   time_memcpy(1)};
            for (uint8_t j = 0; j < 4u; ++j) {
                best[j] = r[j] < best[j] ? r[j] : best[j];
            }
        }
        print(serial, "  copy n=", k, ": aligned ", (best[0] - empty) / 64u, " / ",
              (best[1] - empty) / 64u, "   dst+1 ", (best[2] - empty) / 64u, " / ",
              (best[3] - empty) / 64u, crlf);
    }
}

void tu_uart() {
    run_copy_crossover();
    print(serial, "  USART1 on PA9 (", loop_rx_ring, "/", loop_tx_ring, " rings): the transmit ops "
          "full duplex, RX on PA10's pull-up; the receive ops on the single wire, the "
          "transmitter on DmaTxEngine<1, 2>, the receive engine DmaRxEngine<1, 3>", crlf);
    for (const uint32_t baud : loop_rates) {
        for (const uint32_t n : {256u, 4096u}) {
            run_uart_tx<TxPlain>("uart.tx", LoopMode::tx_plain, baud, n);
            run_uart_tx<TxEngined>("uart.tx.dma", LoopMode::tx_engined, baud, n);
        }
    }
    for (const uint32_t baud : loop_rates) {
        for (const uint32_t n : {uint32_t{16}, loop_long}) {
            run_uart_rx<RxPlain>("uart.rx", LoopMode::rx_plain, baud, n);
            run_uart_rx<RxEngined>("uart.rx.dma", LoopMode::rx_engined, baud, n);
        }
    }
    for (const uint32_t baud : {115200u, 1'000'000u}) {
        run_uart_edge<RxPlain>("uart.edge", LoopMode::rx_plain, baud);
        run_uart_edge<RxEngined>("uart.edge.dma", LoopMode::rx_engined, baud);
    }
    bench.verdict("ran", true);
}

// =============================================================================
// i - the I2C host on the board's self-link (stm32g0/i2c.hpp over
//     design/i2c-bus.md): I2C1 the host on PB8/PB9, I2C2 the client on
//     PA11/PA12 answering from its own vector
// =============================================================================
constexpr I2cPins i2c_host_pins{
    .scl = {'B', 8, PinFunction::af6},
    .sda = {'B', 9, PinFunction::af6},
};
constexpr I2cPins i2c_target_pins{
    .scl = {'A', 11, PinFunction::af6},
    .sda = {'A', 12, PinFunction::af6},
};
using I2cPump = I2cHost<1, i2c_host_pins>;
using I2cTx = EngineIf<test_letter_carried('i'), DmaTxEngine<1, 2>>;
using I2cRx = EngineIf<test_letter_carried('i'), DmaRxEngine<1, 3>>;
using I2cDma = I2cHost<1, i2c_host_pins, I2cTx, I2cRx>;
using I2cTarget = I2cClient<2, i2c_target_pins>;
constexpr uint8_t i2c_target_addr = 0x42;
constexpr uint8_t i2c_nobody = 0x23;

/// Which host owns I2C1's vector (two tasks over one peripheral share its
/// registers and not their statics); read by the vectors.
enum class I2cMode : uint8_t { none, pump, dma };
volatile I2cMode i2c_mode = I2cMode::none;
volatile bool i2c_done = false;
volatile bool target_live = false;

// The client: the answers a reading host gets are seed, seed + 1, ...;
// what a writing host sends is kept for the data check.
alignas(4) uint8_t tgt_rx[256];
volatile uint16_t tgt_rx_n = 0;
volatile uint16_t tgt_tx_n = 0;
volatile uint16_t tgt_hits = 0;
volatile uint8_t tgt_seed = 0;

/// The client's whole pump, every flag in one entry: the address (the
/// stale byte flushed on a read, 32.4.8, so TXIS asks for this tenure's
/// first), a byte in, a byte out, the host's closing NACK, the STOP.
void target_service() {
    const uint32_t f = I2cTarget::isr();
    if ((f & I2cFlag::addr) != 0u) {
        // The counts are the run's (zeroed before each tenure): a repeated
        // START matches twice and must not forget the written half.
        tgt_hits = static_cast<uint16_t>(tgt_hits + 1u);
        if (I2cTarget::host_reads()) {
            tgt_tx_n = 0;
            I2cTarget::flush();
        }
        I2cTarget::answer_address();
    }
    if ((f & I2cFlag::rxne) != 0u) {
        const uint8_t v = I2cTarget::take();
        const uint16_t k = tgt_rx_n;
        if (k < sizeof tgt_rx) {
            tgt_rx[k] = v;
        }
        tgt_rx_n = static_cast<uint16_t>(k + 1u);
    }
    if ((f & I2cFlag::txis) != 0u) {
        const uint16_t k = tgt_tx_n;
        I2cTarget::give(static_cast<uint8_t>(tgt_seed + k));
        tgt_tx_n = static_cast<uint16_t>(k + 1u);
    }
    if ((f & I2cFlag::nack) != 0u) {
        I2cTarget::clear_nack();
    }
    if ((f & I2cFlag::stop) != 0u) {
        I2cTarget::clear_stop();
    }
    if ((f & I2cFlag::errors) != 0u) {
        I2cTarget::clear(I2cClear::errors);
    }
}

bool target_up() {
    target_live = false;
    I2cAddressConfig a{};
    a.own = i2c_target_addr;
    a.enable = true;
    // Solved for the fastest rung the letter brings (32.4.8: a target's
    // SDADEL and SCLDEL are the speed's, not a rate it generates), on
    // PCLK: ES0548 2.10.1's 20 MHz floor for Fm+ rules out HSI16.
    const bool ok = I2cTarget::init(clock, a, I2cSpeed::fast_plus_1m, I2cClock::pclk);
    I2cTarget::interrupt(I2cInterrupt::addr | I2cInterrupt::rx | I2cInterrupt::tx |
                             I2cInterrupt::nack | I2cInterrupt::stop | I2cInterrupt::error,
                         true);
    I2cTarget::interrupt(I2cInterrupt::transfer_complete, false);
    target_live = true;
    return ok;
}

/// The two vectors' meters apart, between two instants.
struct I2cSnap {
    uint32_t host_irq, host_isr, tgt_irq, tgt_isr, dma_irq, dma_isr;
};
I2cSnap i2c_snap() {
    const Idle::CriticalSection cs;
    return {i2c_meter.count(), i2c_meter.cycles(), target_meter.count(), target_meter.cycles(),
            dma_meter.count(), dma_meter.cycles()};
}
/// The line's counters: the HOST's vector, the DMA's and the tick; the
/// client's vector is the instrument's and is printed apart.
BenchCounters i2c_counters() { return counters_of(i2c_meter, tick_meter, dma_meter); }

alignas(4) uint8_t i2c_tx[256];
alignas(4) uint8_t i2c_rx[256];

enum class I2cShape : uint8_t { write, read, wr, probe_ack, probe_nack, write_nack };

/// The SCL periods a tenure holds: nine a byte with its acknowledge (the
/// address included), one for the START and the STOP together, one more
/// for a repeated START.
constexpr uint32_t i2c_periods(I2cShape k, uint8_t n) {
    switch (k) {
        case I2cShape::write:
        case I2cShape::read: return 9u * (1u + n) + 1u;
        case I2cShape::wr: return 9u * (2u + 1u + n) + 2u;
        default: return 9u + 1u;
    }
}

/// The measured SCL period of each speed, in sixteenths of a cycle (the
/// letter's first step at each speed).
uint32_t i2c_period_x16[3] = {};

template <typename Host>
typename Host::Request i2c_request(I2cShape k, uint8_t n, I2cSpeed speed) {
    typename Host::Request r{};
    const bool nobody = k == I2cShape::probe_nack || k == I2cShape::write_nack;
    r.addr = nobody ? i2c_nobody : i2c_target_addr;
    r.speed = speed;
    if constexpr (Host::has_dma) {
        r.engine = I2cEngine::dma;   // the engined host's rows are the engines'
    }
    if (k == I2cShape::write || k == I2cShape::wr || k == I2cShape::write_nack) {
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_tx));
        r.tx_len = k == I2cShape::wr ? 1u : n;
    }
    if (k == I2cShape::read || k == I2cShape::wr) {
        r.rx = lend<Lease::reply>(i2c_rx);
        r.rx_len = n;
    }
    return r;
}

/// One tenure through `Host`, waited out on the masked idle path; false
/// when it never answered (the host then recover()ed).
template <typename Host>
bool i2c_run(const typename Host::Request& r) {
    i2c_done = false;
    if (Host::start(r)) {
        return true;
    }
    if (!idle_while([] { return !i2c_done; }, 40u)) {
        (void)Host::recover();
        return false;
    }
    return true;
}

template <typename Host>
void i2c_bring_up(I2cMode mode) {
    i2c_mode = I2cMode::none;
    (void)Host::init(clock);
    i2c_mode = mode;
}

/// One op of letter i: the best of 8 runs, the data checked after every
/// run, the bench line, then the wire, the fixed cost, the two vectors
/// apart (the last run's) and start() alone.
template <typename Host>
void run_i2c(const char* op, I2cShape k, uint8_t n, I2cSpeed speed) {
    const typename Host::Request r = i2c_request<Host>(k, n, speed);
    const bool nobody = k == I2cShape::probe_nack || k == I2cShape::write_nack;
    const uint8_t expect = nobody ? i2c_nack_addr : i2c_ok;
    const uint8_t s_ix = static_cast<uint8_t>(speed);
    (void)drain();
    BenchSample best{};
    uint32_t worst = 0;
    bool ok = true;
    bool data = true;
    I2cSnap v0{};
    I2cSnap v1{};
    Stopwatch<Ruler> sw;
    for (uint8_t run = 0; run < 8u; ++run) {
        tgt_seed = static_cast<uint8_t>(0x30u + run);
        for (uint32_t i = 0; i < n; ++i) {
            i2c_rx[i] = 0xEE;
            i2c_tx[i] = static_cast<uint8_t>(0x80u + run + i);
        }
        tgt_rx_n = 0;
        tgt_hits = 0;
        v0 = i2c_snap();
        const BenchCounters c0 = i2c_counters();
        sw.start();
        const bool done = i2c_run<Host>(r);
        const uint32_t wall = sw.elapsed();
        const BenchSample s = bench_sample(wall, c0, i2c_counters());
        asm volatile("" ::: "memory");
        v1 = i2c_snap();
        ok = ok && done && Host::status() == expect;
        // The data: what the client took, what the host read.
        const uint8_t tn = k == I2cShape::write ? n : k == I2cShape::wr ? 1u : 0u;
        if (k == I2cShape::write || k == I2cShape::wr) {
            data = data && tgt_rx_n == tn;
            for (uint8_t i = 0; i < tn; ++i) {
                data = data && tgt_rx[i] == i2c_tx[i];
            }
        }
        // The address matches the client counted: two for a repeated
        // START, none for the address nobody answers.
        data = data && tgt_hits == (k == I2cShape::wr ? 2u : nobody ? 0u : 1u);
        if (k == I2cShape::read || k == I2cShape::wr) {
            for (uint32_t i = 0; i < n; ++i) {
                data = data && i2c_rx[i] == static_cast<uint8_t>(tgt_seed + i);
            }
        }
        if (wall > worst) {
            worst = wall;
        }
        if (run == 0u || s.wall < best.wall || (s.wall == best.wall && s.irq < best.irq)) {
            best = s;
        }
    }
    const uint32_t bytes = k == I2cShape::wr ? 1u + n : k == I2cShape::probe_nack ? 0u : n;
    const uint32_t wire = i2c_periods(k, n) * i2c_period_x16[s_ix] / 16u;
    const uint32_t wire_bps =
        bytes == 0u || wire == 0u
            ? 0u
            : static_cast<uint32_t>(static_cast<uint64_t>(bytes) * Ruler::hz() / wire);
    bench_line(serial, op, bytes, best, Ruler::hz(), wire_bps);
    // start() alone, the Request built outside the clock.
    const uint32_t launch = launch_cost(
        [] {}, [&] { i2c_done = false; return Host::start(r); },
        [](bool done) {
            if (done || idle_while([] { return !i2c_done; }, 40u)) {
                return true;
            }
            (void)Host::recover();
            return false;
        });
    print(serial, "  the wire ", wire, " cycles (", i2c_periods(k, n), " periods), the rest ",
          best.wall > wire ? best.wall - wire : 0u, ", worst wall ", worst, ", start() ", launch,
          "; i2c1 irq=", v1.host_irq - v0.host_irq, " isr=", v1.host_isr - v0.host_isr,
          " i2c2 irq=", v1.tgt_irq - v0.tgt_irq, " isr=", v1.tgt_isr - v0.tgt_isr,
          " dma irq=", v1.dma_irq - v0.dma_irq, data ? ", data exact" : ", DATA WRONG",
          ok ? "" : ", A TENURE FAILED", crlf);
}

/// What one tenure costs the CORE through `Host`: start() timed alone
/// (masked, one ruler read in it), I2C1's vector and the DMA vectors
/// metered (one stamp pair an entry in each), all in the SAME run; the
/// run of 8 with the smallest sum kept. The client's vector is the
/// instrument's and not in it.
struct I2cCost {
    uint32_t start, host, host_irq, dma, dma_irq;
    uint32_t core() const { return start + host + dma; }
};

template <typename Host>
I2cCost i2c_cost(const typename Host::Request& r, I2cShape k, uint8_t n, bool& good) {
    I2cCost best{};
    for (uint8_t run = 0; run < 8u; ++run) {
        tgt_seed = static_cast<uint8_t>(0x50u + run);
        for (uint32_t i = 0; i < n; ++i) {
            i2c_rx[i] = 0xEE;
            i2c_tx[i] = static_cast<uint8_t>(0x20u + run + i);
        }
        tgt_rx_n = 0;
        tgt_hits = 0;
        (void)drain();
        const I2cSnap v0 = i2c_snap();
        i2c_done = false;
        disable_interrupts();
        const uint32_t t0 = Ruler::now();
        asm volatile("" ::: "memory");
        const bool started = Host::start(r);
        asm volatile("" ::: "memory");
        const uint32_t d = Ruler::now() - t0;
        enable_interrupts();
        bool done = started || idle_while([] { return !i2c_done; }, 40u);
        if (!done) {
            (void)Host::recover();
        }
        const I2cSnap v1 = i2c_snap();
        done = done && Host::status() == i2c_ok;
        if (k == I2cShape::write) {
            done = done && tgt_rx_n == n;
            for (uint8_t i = 0; i < n; ++i) {
                done = done && tgt_rx[i] == i2c_tx[i];
            }
        } else {
            for (uint8_t i = 0; i < n; ++i) {
                done = done && i2c_rx[i] == static_cast<uint8_t>(tgt_seed + i);
            }
        }
        good = good && done;
        const I2cCost c{d, v1.host_isr - v0.host_isr, v1.host_irq - v0.host_irq,
                        v1.dma_isr - v0.dma_isr, v1.dma_irq - v0.dma_irq};
        if (run == 0u || c.core() < best.core()) {
            best = c;
        }
    }
    return best;
}

/// THE TWO ENGINES' COST TO THE CORE, measured as one difference through
/// one call: the same Request on the same engined host, its `engine` field
/// the only change - I2cEngine::interrupt (the pump) against
/// I2cEngine::dma (the engines) - for writes and reads of 1, 2, 3, 4, 8
/// and 16 bytes. The difference engines - pump is E - F - (n - 1) x b (the
/// pump's first byte of a half takes no interrupt: the write's is
/// preloaded, the read's taken at the STOPF), so its value at n = 1 is
/// E - F and its slope -b; the first n where it is negative is the length
/// from which `dma` costs the core fewer cycles (docs/stm32g0/i2c.md).
/// Each side carries one stamp pair an entry (letter r's `stamp`) and
/// none of the core's own exception entry and return: the line prints
/// both raw.
void i2c_cost_of_engines(I2cSpeed speed) {
    for (const I2cShape k : {I2cShape::write, I2cShape::read}) {
        for (const uint8_t n :
             {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}, uint8_t{8}, uint8_t{16}}) {
            I2cDma::Request r = i2c_request<I2cDma>(k, n, speed);
            bool good = true;
            r.engine = I2cEngine::interrupt;
            const I2cCost p = i2c_cost<I2cDma>(r, k, n, good);
            r.engine = I2cEngine::dma;
            const I2cCost e = i2c_cost<I2cDma>(r, k, n, good);
            const int32_t diff = static_cast<int32_t>(e.core()) - static_cast<int32_t>(p.core());
            print(serial, "  i2c.cost ", k == I2cShape::write ? "write" : "read", " n=", n,
                  " at ", i2c_speed_hz(speed) / 1000u, " kHz: interrupt start ", p.start,
                  " + host ", p.host, " (", p.host_irq, " irq) + dma ", p.dma, " (", p.dma_irq,
                  ") = ", p.core(), "; engines start ", e.start, " + host ", e.host, " (",
                  e.host_irq, " irq) + dma ", e.dma, " (", e.dma_irq, ") = ", e.core(),
                  "; engines - interrupt ", diff, good ? ", data exact" : ", DATA WRONG", crlf);
        }
    }
}

/// The SCL period at `speed`, measured: engined writes of 16 and 255
/// bytes, the best of 8 each, and the difference over the 239 bytes' 9 x
/// 239 periods - the slope, free of every fixed cost.
void measure_period(I2cSpeed speed) {
    const uint8_t s_ix = static_cast<uint8_t>(speed);
    uint32_t walls[2] = {};
    uint8_t j = 0;
    for (const uint8_t n : {uint8_t{16}, uint8_t{255}}) {
        const I2cDma::Request r = i2c_request<I2cDma>(I2cShape::write, n, speed);
        const BenchSample s = best_of_8([&] { (void)i2c_run<I2cDma>(r); });
        walls[j++] = s.wall;
    }
    i2c_period_x16[s_ix] = (walls[1] - walls[0]) * 16u / (9u * 239u);
    const uint32_t p16 = i2c_period_x16[s_ix] == 0u ? 1u : i2c_period_x16[s_ix];
    print(serial, "  ", i2c_speed_hz(speed) / 1000u, " kHz: the measured SCL period ", p16 / 16u,
          '.', (p16 % 16u) * 100u / 16u < 10u ? "0" : "", (p16 % 16u) * 100u / 16u,
          " cycles = ", Ruler::hz() * 16u / p16, " Hz; the register's own ",
          I2cDma::scl_hz(speed), " Hz on the fastest wire there can be (the ceiling)", crlf);
}

/// The cycles SysTick counted down from `from` to `to`, at most one reload
/// between the two reads of VAL.
constexpr uint32_t val_span(uint32_t from, uint32_t to) {
    return from >= to ? from - to : from + TickRuler::last + 1u - to;
}

/// How long a line may take to rise before rise_cycles() gives up: 100 us,
/// some hundred times what a 2.2 kOhm pull-up into a few tens of pF takes,
/// and under one SysTick period (val_span()'s one reload).
constexpr uint32_t rise_budget = SysClock::hz / 10'000u;
static_assert(rise_budget < TickRuler::last);

/// The wire's rise from a released low, in cycles: a pad of the host's
/// pulled low as an open-drain output, released, and SysTick's VAL read
/// either side of the poll (one load each; the poll's turn, a few cycles,
/// is the resolution). The poll runs masked, so it is bounded on VAL
/// itself, not on the ticker, the budget tested once every four reads of
/// the pad so that the turn stays the pad's load, test and branch; nothing
/// when the line had not risen within rise_budget.
template <typename P>
std::optional<uint32_t> rise_cycles(bool from_low = true) {
    P::output(!from_low, {.open_drain = true});
    (void)delay_us(clock, 20u);
    disable_interrupts();
    const uint32_t v0 = SysTick->VAL;
    P::set();
    bool rose = true;
    while (!(P::read() || P::read() || P::read() || P::read())) {
        if (val_span(v0, SysTick->VAL) > rise_budget) {
            rose = false;
            break;
        }
    }
    const uint32_t v1 = SysTick->VAL;
    enable_interrupts();
    if (!rose) {
        return std::nullopt;
    }
    return val_span(v0, v1);
}

/// Does driving `Drv` really move `Rd`? Both levels, each against the far
/// pad's OPPOSITE internal pull, so a far pad left alone on its own pull,
/// or held at one rail by something else, cannot answer yes to both;
/// 200 us for each level to settle. The self-link's question, asked as
/// test_stm32_i2c asks it.
template <typename Drv, typename Rd>
bool wire_follows() {
    Rd::input(PinPull::up);
    Drv::output(false);
    spin_us<Ruler>(200u);
    const bool low = !Rd::read();
    Rd::input(PinPull::down);
    Drv::set();
    spin_us<Ruler>(200u);
    const bool high = Rd::read();
    Drv::release();
    Rd::release();
    return low && high;
}

/// A rise for the line: the cycles, or a dash when it gave up.
void print_rise(const std::optional<uint32_t>& c) {
    if (c) {
        print(serial, *c);
    } else {
        print(serial, "- (none within 100 us)");
    }
}

template <typename Host>
void i2c_ops(const char* const names[6], I2cSpeed speed) {
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}, uint8_t{255}}) {
        run_i2c<Host>(names[0], I2cShape::write, n, speed);
    }
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}, uint8_t{255}}) {
        run_i2c<Host>(names[1], I2cShape::read, n, speed);
    }
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}}) {
        run_i2c<Host>(names[2], I2cShape::wr, n, speed);
    }
    run_i2c<Host>(names[3], I2cShape::probe_ack, 0, speed);
    run_i2c<Host>(names[4], I2cShape::probe_nack, 0, speed);
    // A write to the address nobody answers: the NACK named from the
    // address, the data never sent.
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}}) {
        run_i2c<Host>(names[5], I2cShape::write_nack, n, speed);
    }
}

void ti_i2c() {
    print(serial, "  I2C1 the host on PB8/PB9 (the pump, and DmaTxEngine<1, 2> + "
                  "DmaRxEngine<1, 3>), I2C2 the client at 0x42 on PA11/PA12 from its own vector, "
                  "both kernels on PCLK, 2.2 kOhm to 3V3 on each line",
          crlf);
    // The self-link is two jumpers, not a property of the board, and the
    // same host pads may carry a bus to a peer board whose pull-ups hold
    // them high at rest with nothing of this board's behind them: the wire
    // is asked whether the jumpers are there.
    const bool scl_linked = wire_follows<Pin<'B', 8>, Pin<'A', 11>>();
    const bool sda_linked = wire_follows<Pin<'B', 9>, Pin<'A', 12>>();
    print(serial, "  self-link probe: SCL ", scl_linked, " SDA ", sda_linked, crlf);
    if (!scl_linked || !sda_linked) {
        bench.skip("the self-link's jumpers are absent (PB8 does not move PA11, or PB9 PA12)");
        return;
    }
    // The pads at rest: with the jumpers there, a low line is a missing
    // pull-up, a fault of the link this letter needs.
    Pin<'B', 8>::input();
    Pin<'B', 9>::input();
    (void)delay_us(clock, 20u);
    if (!Pin<'B', 8>::read() || !Pin<'B', 9>::read()) {
        print(serial, "  SCL/SDA read low at rest: the self-link has no pull-ups", crlf);
        bench.verdict("ran", false);
        return;
    }
    const std::optional<uint32_t> scl_rise = rise_cycles<Pin<'B', 8>>();
    const std::optional<uint32_t> sda_rise = rise_cycles<Pin<'B', 9>>();
    const std::optional<uint32_t> floor = rise_cycles<Pin<'B', 8>>(false);   // the same steps, the line already high
    print(serial, "  the rise from a released low: SCL ");
    print_rise(scl_rise);
    print(serial, " cycles, SDA ");
    print_rise(sda_rise);
    print(serial, ", the same steps on a line already high ");
    print_rise(floor);
    print(serial, " (", Ruler::hz() / 1'000'000u, " a microsecond)", crlf);
    (void)target_up();
    // The client answers before anything is measured on it: a probe of
    // 0x42 at 100 kHz through the engineless host.
    I2c<2>::instance_fast_plus(false);
    i2c_bring_up<I2cPump>(I2cMode::pump);
    const bool client_there =
        i2c_run<I2cPump>(i2c_request<I2cPump>(I2cShape::probe_ack, 0, I2cSpeed::standard_100k)) &&
        I2cPump::status() == i2c_ok;
    if (!client_there) {
        print(serial, "  the client at 0x42 did not answer a probe over the self-link", crlf);
        i2c_mode = I2cMode::none;
        I2cPump::release();
        target_live = false;
        I2cTarget::release();
        bench.verdict("ran", false);
        return;
    }
    static const char* const pump_names[6] = {"i2c.write",      "i2c.read",
                                              "i2c.wr",         "i2c.probe",
                                              "i2c.probe.nack", "i2c.write.nack"};
    static const char* const dma_names[6] = {"i2c.write.dma",      "i2c.read.dma",
                                             "i2c.wr.dma",         "i2c.probe.dma",
                                             "i2c.probe.nack.dma", "i2c.write.nack.dma"};
    for (const I2cSpeed speed :
         {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        const bool plus = speed == I2cSpeed::fast_plus_1m;
        I2c<2>::instance_fast_plus(plus);
        i2c_bring_up<I2cDma>(I2cMode::dma);
        I2cDma::fast_plus_drive(plus);
        measure_period(speed);
        i2c_bring_up<I2cPump>(I2cMode::pump);
        i2c_ops<I2cPump>(pump_names, speed);
        i2c_bring_up<I2cDma>(I2cMode::dma);
        i2c_ops<I2cDma>(dma_names, speed);
        i2c_cost_of_engines(speed);
    }
    i2c_mode = I2cMode::none;
    I2cDma::fast_plus_drive(false);
    I2c<2>::instance_fast_plus(false);
    I2cDma::release();
    target_live = false;
    I2cTarget::release();
    bench.verdict("ran", true);
}

void banner() {
    print(serial, crlf, bench_image, " - the benchmark skeleton (util/bench.hpp), clk=", SysClock::hz,
          " Hz, console USART2 ", console_baud, " 8N1 (", Serial::actual_baud(SysClock::pclk_hz),
          " baud), ruler SysTick cycles", crlf);
    print(serial, "  the drivers' hot paths run from ", hot_in, crlf);
    print_acr();   // the condition the plain letters run under
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
// USART2's line is USART2_LPUART2_IRQHandler on the G0B1 and
// USART2_IRQHandler on the G071/G031: the name the reserve derives from
// the header's presence macros is what an app on three boards binds.
extern "C" void BRIO_STM32G0_USART2_HANDLER() {
    usart_meter.enter();
    (void)Serial::isr();
    usart_meter.leave();
}
extern "C" void DMA1_Channel1_IRQHandler() {
    dma_meter.enter();
    copy_vector();
    dma_meter.leave();
}
extern "C" void DMA1_Channel2_3_IRQHandler() {
    dma_meter.enter();
    bool edge = false;
    switch (loop_mode) {
        case LoopMode::tx_engined:
            (void)TxEngined::dma_isr();
            break;
        case LoopMode::rx_plain:
            (void)RxPlain::dma_isr();
            break;
        case LoopMode::rx_engined:
            edge = RxEngined::dma_isr();
            break;
        default:
            if (spi_live && SpiHw::dma_isr()) {
                spi_done = true;
            } else if (i2c_mode == I2cMode::dma && I2cDma::dma_isr()) {
                i2c_done = true;
            }
            break;
    }
    dma_meter.leave();
    if (edge) {
        edge_at = Ruler::now();
        edge_count = edge_count + 1u;
    }
}
/// SPI1's own line, the engined host's error body: a frame its receive
/// channel lost ends the block there (stm32g0/spi.hpp, error_isr()).
extern "C" void SPI1_IRQHandler() {
    dma_meter.enter();
    if (SpiHw::error_isr() && spi_live) {
        spi_done = true;
    }
    dma_meter.leave();
}
/// Letter u's loop. The switch picks the transport the letter brought up;
/// the edge's stamp is taken after the meter's, outside the metered body.
extern "C" void USART1_IRQHandler() {
    loop_meter.enter();
    bool edge = false;
    switch (loop_mode) {
        case LoopMode::tx_plain:
            edge = TxPlain::isr();
            break;
        case LoopMode::tx_engined:
            edge = TxEngined::isr();
            break;
        case LoopMode::rx_plain:
            edge = RxPlain::isr();
            break;
        case LoopMode::rx_engined:
            edge = RxEngined::isr();
            break;
        default:
            // Nothing of ours is up: silence the line rather than re-enter
            // for ever on a condition nobody clears.
            Nvic::disable(Usart<1>::irq());
            break;
    }
    loop_meter.leave();
    if (edge) {
        edge_at = Ruler::now();
        edge_count = edge_count + 1u;
    }
}
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() {
    dma_meter.enter();
    paced_vector();
    dma_meter.leave();
}
/// Letter i's host: whichever task the letter brought up.
extern "C" void I2C1_IRQHandler() {
    i2c_meter.enter();
    bool done = false;
    switch (i2c_mode) {
        case I2cMode::pump:
            done = I2cPump::isr();
            break;
        case I2cMode::dma:
            done = I2cDma::isr();
            break;
        default:
            Nvic::disable(I2c<1>::irq());
            break;
    }
    i2c_meter.leave();
    if (done) {
        i2c_done = true;
    }
}
/// Letter i's client (I2C2 and I2C3 share this line where the part has an
/// I2C3; the reserve spells the name).
extern "C" void BRIO_STM32G0_I2C2_HANDLER() {
    target_meter.enter();
    if (target_live) {
        target_service();
    } else {
        Nvic::disable(I2c<2>::irq());
    }
    target_meter.leave();
}
extern "C" void SysTick_Handler() {
    tick_meter.enter();
    brio::Ticker::tick();
    tick_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();   // HSI16 -> PLL -> 64 MHz, two wait states, prefetch on
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset, 1/16/256 bytes and the largest the SRAM holds twice",
                 tm_memory);
    bench.letter('p', "a print of 1/16/256/4096 bytes through the console", tp_print);
    bench.letter('t', "the tick's floor: one second of idle", tt_tick);
    bench.letter('d', "the DMA: copy and fill, a paced block, the engined SPI host", td_dma);
    bench.letter('e', "the SPI host above the wire: polled, refused, a request's fixed cost, "
                      "the two ways' fixed costs",
                 te_host);
    bench.letter('f', "the prefetch: the costs, m, p and t with PRFTEN off, then on", tf_prefetch);
    bench.letter('u', "the serial transport on USART1's own loop: tx, rx, the edge", tu_uart);
    bench.letter('i', "the I2C host on the self-link: write, read, register read, probe; pump "
                      "and engines at 100 k, 400 k, 1 M",
                 ti_i2c);

    if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL64" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " DEV_ID ", brio::hex(idcode.dev_id),
                    " REV_ID ", brio::hex(idcode.rev_id), brio::crlf);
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
