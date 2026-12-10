// bench_samc - the benchmark skeleton on the SAM C21 (docs/design/
// benchmark.md, util/bench.hpp): seven letters that print NUMBERS, one
// `bench` line per operation and size, in the grammar every family
// prints. NOT A TEST: a letter's one verdict is "ran" - it ran, and
// every run it measured began on a silent console -, except letter r,
// whose verdicts judge the ruler every other line is read with, and
// letter i, whose verdict judges its tenures (and which fails on "no peer
// answered" when no peer answers; it runs by name only, never under `z`).
//
// NOTHING TO WIRE BUT LETTER I's BUS (PA22/PA23 to the peer board's
// node, its file header below). The console is the board's CH340 bridge on PB30 (TX)
// / PB31 (RX) = SERCOM5 PAD[0]/PAD[1] under function D, 115200 8N1 - the
// binding of console.cpp and test_samc_platform.cpp, with the latter's
// TestBench frame and polled prompt loop. Letter e drives PA16 and PA19
// (SERCOM1's MOSI and SCK), PA17 (its select) and PB23 (its D/C), and
// leaves PA18 (MISO) floating, and letter u makes PA18 a UART's loop (its
// TxD and its RxD): nothing may drive those four pads but this board - a
// far board wired to them runs its dark console. NO
// KERNEL AND NO AO: the letters are plain functions and the idle path is
// called by hand, masked, as the kernel's loop calls it - what is measured
// is the transports, the runtime, the DMA transmit engine and the idle
// path, never a dispatch.
//
// THE CLOCK: OSC48M undivided, 48 MHz on GCLK0 (samc21/clock.hpp), the
// flash at 2 wait states (DS60001479M table 45-41) behind NVMCTRL's
// 64-byte cache in its reset mode, NO_MISS_PENALTY (27.6.7, 27.8.2) - the
// rate test_samc_platform runs at.
//
// WHERE THE VECTORS RUN. SERCOM5_Handler and SysTick_Handler (and letter
// u's SERCOM1_Handler and DMAC_Handler, and letter i's SERCOM3_Handler)
// are bound through BENCH_PLACEMENT, and the SPI host and
// letter u's transmit engine take their placement from HotSpi and
// HotEngine (util/placement.hpp). In this file all of it is the flash:
// the vectors, the ISR bodies they inline, the SPI host's polled
// transaction. bench_samc_ram.cpp is this same file with the vectors in
// `.fast_text` (BENCH_VECTORS_IN_SRAM: the input section samc21/ld/
// samc21j18a.ld puts first in .data and the crt copies to SRAM,
// single-cycle at full speed, 9.1) and the SPI host InRam
// (BENCH_SPI_IN_RAM: its polled transaction one instance in SRAM) - this
// family's two ways to place a path, each where
// it reaches (docs/samc21/platform.md, "A handler in SRAM").
// BENCH_HOT_IN_RAM, which no committed image defines, gives the transmit
// engine InRam too, the vectors left in the flash: the document's InRam
// column for the two drivers that take a placement. Letter r's `stamp` loop carries
// the vectors' placement, so in each image it is the cost of a stamp pair
// where the vectors' stamps run. Every letter of the two images is the
// comparison.
//
// THE RULER is `Ruler`: the kernel ticker read as cycles (cortexm/
// ticker.hpp's BasicTicker::cycles() - SysTick's position in its 1 ms
// period composed with the tick count and the pending flag by util/
// cycle_count.hpp), so it counts CLK_CPU cycles and hz() is SysClock::hz,
// 48 000 000. now() is always_inline AND flatten: the whole read - SysTick
// LOAD, the tick count, ICSR, VAL, ICSR, the tick count again, and the
// compose - lands inline in every vector and every loop that stamps, with
// no call (the debug preset's -fno-inline switches flatten off: only the
// release image is the instrument).
//
// THE PLATFORM the idle path runs on is brio::BenchIdle<SamPlatform,
// Ruler> (`Idle`): every idle turn is a masked call of Idle::idle(),
// which stamps the window around the platform's DSB and WFI.
//
// THE METERS: one IsrMeter per bound vector. SERCOM5's (`sercom_meter`)
// runs on Ruler. SysTick's (`tick_meter`) runs on `TickRuler`, SysTick's
// position in its period (period - 1 - VAL) and NOT on Ruler: inside the
// SysTick handler, before Ticker::tick() has counted, the exception is
// active and no longer pending, so cycles() reads one whole period low
// there (cortexm/ticker.hpp's comment on cycles()) and a meter on it
// would charge every tick 48 000 cycles. Both stamps of the tick vector
// fall inside one period (the handler starts some tens of cycles after
// the reload that pended it and lasts under a hundred; no masked section
// of this app approaches a millisecond), so the position alone gives
// their difference exactly, in one load.
//
// What each letter prints:
//
//   r  THE RULER'S SELF-CHECK. delay_us(clock, 999) read on the ruler:
//      verdicts "at least the due cycles" (hz x 999 us = 47 952) and
//      "under the due cycles + 5 per cent". 999 and not 1000:
//      cortexm/delay.hpp refuses a wait of one SysTick period or more,
//      and a period is one millisecond here (the line printed shows the
//      refusal of 1000). Then the instrument's cost, bench lines with n=0
//      and wire=0, each run on a console drained first (letter p's
//      drain), three of them the AVERAGE of the run named, every field
//      divided by the units and rounded to the nearest (the raw totals on
//      the line above each):
//        ruler     one Ruler::now(), over 1000 reads in a loop (the
//                  loop's increment, test, branch and the volatile store
//                  of the value are in it);
//        stamp     one enter()+leave() pair of a bare IsrMeter on Ruler
//                  with nothing between, over 1000 pairs, a compiler
//                  barrier between pairs so each loads and stores the
//                  meter's sums as a handler does, the loop placed where
//                  the vectors are: irq=1, and isr = what the meter
//                  charges an EMPTY body - the floor under SERCOM5's isr
//                  (the tick meter's own floor is one VAL load and a
//                  subtract);
//        window    one idle turn with nothing pending but the tick (the
//                  masked call, the window's two stamps, the WFI, the
//                  tick handler that ends it, the loop's test on the
//                  ruler) over the turns of 100 ms: wall is one tick
//                  period, irq=1, and isr is the TICK HANDLER's cycles -
//                  it ran inside the window, so busy holds it, and busy -
//                  isr is the turn's own cost;
//      and one the BEST of 8, as letter m's lines are:
//        interval  an empty measured interval, start() then stop() with
//                  nothing between (the counters' snapshot and the
//                  ruler's read under the guard at each end, below): the
//                  floor every wall of letters m, p and t holds beyond
//                  its operation.
//   m  memcpy and memset (brio/rt/rt.cpp, the word path) of 1, 16, 256
//      and 4096 bytes between two word-aligned static buffers in SRAM,
//      each the BEST of 8 measured intervals, the length read from a
//      volatile so the call is the runtime's and not an inlined copy, the
//      console drained before each size (a line still leaving would put a
//      SERCOM5 interrupt in the run). No idle and no interrupt expected:
//      busy = wall, irq and isr whatever tick landed in the best run.
//      Then the copy at 60 bytes (a printed line's run) and across
//      alignments - memcpy.d1s0, memcpy.d0s1 and memcpy.d1s2, the
//      destination and the source that many bytes past a word - at every
//      size and at 60, against the same floor; then strlen and memchr (the
//      NUL within 64 bytes, as print() asks, or within n + 1 past that)
//      over strings of 15, 50 and 4096 bytes starting on a word and one
//      past it (strlen.s1, memchr.s1), against a load a word, 4 bytes a
//      cycle.
//      The transport's copy is letter u's uart.copy.
//   p  a print of 1, 16, 256 and 4096 bytes - print(serial, s) with s a
//      static string in flash of that length (rows of 62 digits and a
//      CRLF; the 1-byte one is the last LF) - then the DRAIN: util/
//      test_wait.hpp's console_drain() on Serial::tx_idle(), which
//      answers for the ring and for the resource's INTFLAG.TXC alike - TXC
//      is what writing DATA clears and only the last stop bit's departure
//      with nothing new in DATA sets (31.6.2.5, 31.8.8) -, bounded on the
//      ruler, a bound that runs out printed. Counters read before the
//      print and after the drain. busy = wall (the print and the drain
//      spin); irq and isr are the transport's shape: print hands the
//      transport runs (write_bulk arms DRE once a run), and SERCOM5's
//      handler feeds one byte an entry.
//   t  the tick's floor: one second (hz cycles on the ruler) of masked
//      Idle::idle() turns with the console drained - no kernel loop, none
//      runs here. wall = the second, irq = the ticks, isr = the tick
//      handler's cycles, busy = the floor. n=0, wire=0.
//   e  THE SPI HOST ABOVE THE WIRE (samc21/spi.hpp, docs/samc21/spi.md):
//      SpiHost<1> on PA16 (MOSI), PA19 (SCK) and PA18 (MISO, FLOATING: the
//      time is the wire's, the bytes are not judged) - test_samc_spi's
//      host pads - the polled loop on the host with no engines, then the
//      engined host's two ways. Every line the
//      BEST of 8 by wall; the two rates are BAUD 1 (12 MHz, f_ref/4) and
//      BAUD 7 (3 MHz, f_ref/16); a frame is eight bits on this family:
//        spi.poll  a POLLED WRITE data phase (tx set, rx null - the
//                  display's bulk shape) of 16 and 256 frames, no command
//                  phase, no select: wall against the wire's cycles is the
//                  loop's shape; STATUS.BUFOVF is cleared before and read
//                  after every run and the line after counts the runs it
//                  stood - the overrun the two-level receive buffer raises
//                  if a loop ever leaves more unread than it holds;
//        spi.poll.rx  the same, the RECEIVE shape (tx and rx both set);
//        spi.req   THE FIXED COST OF A REQUEST, the price of a DCS command:
//                  a polled request of 1, 3 and 16 bytes (cmd_len 1, len 0,
//                  2 and 15, the D/C scripted) at 3 MHz, the select on PA17
//                  (SERCOM1's SS pad, which a software-select host leaves
//                  an ordinary GPIO) and the D/C on PB23 (the board's LED):
//                  two real pads, two real edges each. The line after prints
//                  wall minus the wire's cycles (128 a byte at 3 MHz) - the
//                  instrument's `interval` of letter r is inside it;
//        spi.async THE TWO WAYS' FIXED COSTS on the ENGINED host (the pair,
//                  DMA channels 0 and 1, both vectors bound): 64 frames at
//                  3 MHz, written (spi.async) and read (spi.async.rx) on
//                  the engines - start() and then a masked idle wait for
//                  the end, which the SERCOM's TXC vector reports - and the
//                  same request polled through the same call (spi.e.poll,
//                  spi.e.poll.rx); the closing line prints E, the least busy
//                  of the engines' 8 runs, F, the polled rest above the
//                  wire, and E - F for a read and a write;
//        spi.dma   a write of 1024 frames on the engines at 24 and 12 MHz
//                  (BAUD 0 and 1): the wall against the wire.
//   u  THE UART ON A LOOP (samc21/sercom.hpp, docs/samc21/sercom.md):
//      SERCOM1 with TxD and RxD on one pad, PAD[2] = PA18 under function
//      C - 31.6.3.8's loop-back through the pad, nothing driving it - at
//      115200, 1 Mbaud and 3 Mbaud (f_ref/16, the generator's top), in
//      the Uart's two shapes: interrupt both ways, and the DMA transmit
//      engine (samc21/dmac.hpp's DmaTxEngine, channel 0) beside the
//      interrupt receiver:
//        uart.tx     256 and 4096 bytes through the plain transport (the
//                    thread spins: busy = wall; irq and isr SERCOM1's)
//                    and through the transmit engine (uart.tx.dma: the
//                    thread idles between completions, busy is the CPU's
//                    share; irq and isr the DMAC's); the loop's receive
//                    interrupt disarmed;
//        uart.rx     bursts of 16 and 256 into the interrupt receiver,
//                    sent by the transmit engine (irq and isr SERCOM1's:
//                    the receiver's alone), every burst checked byte for
//                    byte;
//        uart.edge   the cycles (in `wall`) from the sender's TXC - the
//                    thread masks once the transmitter holds the last
//                    byte and stamps TXC's rise - to the receive ring
//                    holding the burst, stamped in SERCOM1's vector: a
//                    burst of four from the plain transport at 115200;
//        uart.copy   write_bulk() of 1 to 1024 bytes on the engined
//                    transport, masked, the source at the four offsets from
//                    a word: the copy into the ring and its crossover.
//   i  THE I2C HOST (samc21/i2c.hpp, docs/samc21/i2c.md): SERCOM3 on PA22
//      (SDA) / PA23 (SCL), function C - test_samc_i2c's pads - on the
//      desk's 5 V node (1.5k pull-ups) against a SECOND BOARD running
//      `twi_peer`, commanded in band over the same wires (twi_link.hpp,
//      included by its relative path): per speed it is told to `serve` at
//      0x2C for 15 s - a client that takes any write and answers a read
//      with one counting stream - and the letter waits the deadline out
//      before the next command. THE PEER IS A POLLED CLIENT: it stretches
//      every byte by its own turnaround, so wall minus wire holds the
//      peer's share beside the host's. The host is the byte pump, then
//      the same SERCOM with the transmit engine on channel 0 for the
//      writes named I2cEngine::dma (DMAC_Handler bound to it then).
//      With no peer answering the first command the letter skips: it
//      sits in both images' `z`, which a desk without the second board
//      runs too.
//      SERCOM3_Handler is bound metered or plain per run (a
//      flag): every op is the BEST of 8 by wall, metered (the thread idles
//      masked between the vector's edges) and
//      plain (`.bare`: the thread spins on the completion edge and no
//      stamp runs in the vector); n counts data bytes:
//        i2c.write       n = 1, 2, 16, 255 bytes after the address;
//        i2c.read        n = 1, 2, 16, 255, every read's bytes checked to
//                        be the peer's consecutive stream;
//        i2c.wr          one byte written, a repeated START, n - 1 = 1, 2,
//                        16 read;
//        i2c.probe       the address alone, ACKed (n=0);
//        i2c.probe.nack  to 0x77, nobody's: i2c_nack_addr;
//        i2c.read.nack   a one-byte READ to 0x77: i2c_nack_addr too;
//        i2c.write.dma   the engined host, I2cEngine::dma: n = 1, 2, 16,
//                        254 on the engine, 255 on the pump (LEN is eight
//                        bits, samc21/i2c.hpp);
//        i2c.wr.dma      one byte written on the engine, a repeated START,
//                        n - 1 = 1, 2, 16 read on the pump;
//        i2c.write.nackdata  after the speeds, the peer told to NACK the
//                        3rd byte it receives: a 16-byte write at 100 kHz
//                        is i2c_nack_data.
//      The line after each prints the wire's cycles and wall minus them,
//      and after a metered line the fewest cycles start() took (one
//      ruler read in them).
//      The letter's verdict: every tenure completed with its status, every
//      read exact. No vendor library is on this desk: the data sheet's
//      own sequence, polled, is the vendor's column, in a scratch program
//      beside this one (the numbers in docs/samc21/i2c.md).
//
// THE WIRES (the `wire` field, bytes per second, and why it is the
// limit):
//   print   115200 baud over the ten bits of an 8N1 frame (a start bit,
//           eight data bits, a stop bit): 11 520 B/s. The arithmetic
//           baud generator makes a rate within a few hundredths of a per
//           cent of it at 48 MHz (31.6.2.3; the banner prints the rate
//           BAUD actually gives); the configured rate is the figure.
//   memcpy  2 bytes a cycle x hz = 96 000 000 B/s. The Cortex-M0+ has ONE
//           AHB-Lite master port for flash, SRAM and peripherals alike
//           (10.1.1), the SRAM answers it in a single cycle at full speed
//           (9.1) and the CPU's QoS out of reset is HIGH, so it pays no
//           extra cycle (10.4.3); LDM and STM take 1+N cycles for N words
//           (the Cortex-M0+ TRM, ARM DDI 0484C 3.3 table 3-1 - the same
//           core's table is also the RP2040 datasheet's 2.4.3.3, table
//           81). A word copied is at least one beat in and one beat
//           out; the +1 per instruction and the loop are the
//           implementation's.
//   memset  4 bytes a cycle x hz = 192 000 000 B/s: one STM beat a word,
//           nothing loaded.
//   spi.poll, spi.poll.rx, spi.req  SCK / 8 bytes a
//           second: one frame of eight bits a byte.
//   uart.*  the loop's rate over the ten bits of an 8N1 frame; uart.edge
//           wire=0 (a latency, not a rate).
//   i2c.*   the tenure's own time on the bus: its SCL rising edges - nine
//           a frame (the address and every data byte with its
//           acknowledge), one for a repeated START, one for the STOP -
//           times the SCL period the register pair in force gives on this
//           node, 10 + BAUD + BAUDLOW + f x T_RISE cycles (33.6.2.4.1),
//           T_RISE the node's 166 ns as the AVR128DA48's TCB meters measure
//           it (test_avr_twi letter b): PA23 cannot be both SERCOM3's pad
//           and an EIC line, so this chip cannot time its own SCL. As n
//           data bytes over that time; the probes wire=0.
//   r and t wire=0: an instrument's cost and an idle second carry no
//           bytes.
//
// THE COUNTERS are read before and after each run as one instant, and
// together with the ruler's read that starts or ends the wall, under
// SamPlatform's guard (snapshot() and Interval below say why).
//
// THE INSTRUMENT'S COST, and how a reader subtracts it: every line is
// RAW, and the figures to subtract are letter r's of the same run. A
// wall holds the `interval` line's wall beyond the operation;
// SERCOM5's isr holds the `stamp` line's isr per interrupt (what an empty
// body is charged) and busy its whole wall per interrupt; an idle turn's
// busy holds the `window` line's busy - isr. Two seams util/bench.hpp
// states are left open: the hardware's entry and exit (the core's
// worst-case entry latency is 15 cycles at zero wait states - the figure
// the RP2040 datasheet's 2.4.3.6.1 gives for the same core) count as idle
// or thread, and a handler landing between the WFI's return and the
// window's close counts in both.
//
// build: boards = c21j
// build: groups = rmpteu,rmpti
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>
#include <cstring>
#include <type_traits>

#include "samc21/clock.hpp"
#include "samc21/delay.hpp"
#include "samc21/dmac.hpp"
#include "samc21/i2c.hpp"
#include "samc21/nvic.hpp"
#include "samc21/platform.hpp"
#include "samc21/sercom.hpp"
#include "samc21/spi.hpp"
#include "samc21/ticker.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// The twi_link wire format the peer speaks: one file, included by its
// relative path from every board that speaks it.
#include "../../../avrxt/src/apps/twi_link.hpp"

// The placement of the bound vectors and of letter r's stamp loop: flash
// here; in bench_samc_ram.cpp, SRAM through the attribute this family's
// binding pattern documents (docs/samc21/platform.md, "A handler in
// SRAM"), spelled as an app spells it on the handler it binds.
#if !defined(BENCH_IMAGE)
#define BENCH_IMAGE "bench_samc"
#endif
constexpr const char* bench_image = BENCH_IMAGE;
#if defined(BENCH_VECTORS_IN_SRAM)
#define BENCH_PLACEMENT [[gnu::section(".fast_text")]]
constexpr const char* vectors_in = "SRAM (.fast_text)";
#else
#define BENCH_PLACEMENT
constexpr const char* vectors_in = "flash";
#endif
// The drivers' placements (util/placement.hpp): the SPI host's (its polled
// transaction) and letter u's transmit engine's (its completion).
// BENCH_SPI_IN_RAM places the first, BENCH_HOT_IN_RAM both.
#if defined(BENCH_HOT_IN_RAM)
using HotSpi = brio::InRam;
using HotEngine = brio::InRam;
constexpr const char* hot_in = "SRAM (InRam: the SPI host, the transmit engine)";
#elif defined(BENCH_SPI_IN_RAM)
using HotSpi = brio::InRam;
using HotEngine = brio::InFlash;
constexpr const char* hot_in = "SRAM for the SPI host (InRam), flash for the transmit engine";
#else
using HotSpi = brio::InFlash;
using HotEngine = brio::InFlash;
constexpr const char* hot_in = "flash (InFlash)";
#endif

// TWO IMAGES, ONE PER OWNER OF CHANNEL 0 (the groups line above): each DMA
// channel has one owner for the whole image (util/dma_owner.hpp). In
// bench_samc-1 both are SERCOM1's - letter e's SPI host on channels 0 and 1,
// letter u's Uart on the same SERCOM's transmit channel, the two transports
// taking it in turn -; in bench_samc-2 channel 0 is SERCOM3's, letter i's
// I2C host. Letters r, m, p and t ride in both, so each image carries the
// instrument's own figures. An engine slot of the other image's transports
// is no engine here (EngineIf), and claims nothing.
constexpr bool i2c_image = brio::test_letter_carried('i') && !brio::test_letter_carried('e');
template <bool on, typename Engine>
using EngineIf = std::conditional_t<on, Engine, brio::NoDmaEngine>;

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;  // rings 64/256 (defaults)
constexpr Serial serial;

constexpr uint32_t console_baud = 115200;

// ---- the rulers ----------------------------------------------------------------

/// The SysTick ticker read as CLK_CPU cycles (the file header).
struct Ruler {
    [[gnu::always_inline, gnu::flatten]] static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The SysTick vector's ruler: SysTick's position in its period, exact for
/// a difference of two reads inside one period (the file header says why
/// the tick vector cannot use Ruler). The period is fixed: no dynamic
/// clock on this family, so LOAD is what Ticker::init() wrote.
struct TickRuler {
    static constexpr uint32_t last = SysClock::hz / Ticker::ticks_per_second - 1u;
    [[gnu::always_inline]] static uint32_t now() { return last - SysTick->VAL; }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<TickRuler>);

using Idle = BenchIdle<SamPlatform, Ruler>;
static_assert(Platform<Idle>);

// One meter per bound vector, and the bare one letter r times.
IsrMeter<Ruler, Idle> sercom_meter;
IsrMeter<TickRuler, Idle> tick_meter;
IsrMeter<Ruler, Idle> empty_meter;
IsrMeter<Ruler, Idle> dmac_meter;
IsrMeter<Ruler, Idle> sercom1_meter;
IsrMeter<Ruler, Idle> sercom3_meter;

/// The counters as ONE instant: read under the platform's guard. The tick
/// is never quiescent, and an interrupt landing between bench_counters()'
/// reads of the cycles and of the count is counted in irq and not in isr
/// (or the other way round) - a line with irq=1 isr=0 is what that looks
/// like. The guard holds a pending tick off for the few tens of cycles
/// the four loads take.
template <typename... Meters>
BenchCounters snapshot(const Meters&... m) {
    SamPlatform::CriticalSection guard;
    return bench_counters<Idle>(m...);
}

/// One measured interval of the two bound vectors' meters: the counters
/// and the Stopwatch read TOGETHER under the guard at each end, so that
/// an interrupt held off by the guard is taken inside the wall and the
/// counters both, or outside both - with the snapshot alone, one pended
/// during it is taken in the gap before start() and counted in irq and
/// isr but not in wall.
class Interval {
public:
    [[gnu::always_inline]] void start() {
        SamPlatform::CriticalSection guard;
        c0_ = bench_counters<Idle>(sercom_meter, tick_meter, dmac_meter, sercom1_meter, sercom3_meter);
        sw_.start();
    }
    [[gnu::always_inline]] uint32_t elapsed() const { return sw_.elapsed(); }
    [[gnu::always_inline]] BenchSample stop() {
        SamPlatform::CriticalSection guard;
        const uint32_t wall = sw_.elapsed();
        return bench_sample(wall, c0_, bench_counters<Idle>(sercom_meter, tick_meter, dmac_meter, sercom1_meter, sercom3_meter));
    }

private:
    BenchCounters c0_{};
    Stopwatch<Ruler> sw_;
};

TestBench<Serial> bench;

// ---- the wires (the file header) ---------------------------------------------

constexpr uint32_t print_wire_bps = console_baud / 10u;
constexpr uint32_t memcpy_wire_bps = 2u * SysClock::hz;
constexpr uint32_t memset_wire_bps = 4u * SysClock::hz;

constexpr std::array<uint32_t, 4> sizes{1u, 16u, 256u, 4096u};
constexpr uint32_t max_size = 4096u;

// ---- the drain ------------------------------------------------------------------

/// Whether every drain since the letter's last verdict let the console
/// fall silent: what the letter's verdict reports (ran()).
bool drains_ok = true;

/// Let the console fall silent: every queued byte off the wire, its last
/// stop bit included (Serial::tx_idle() answers for the ring and TXC
/// alike, the file header's letter p), bounded on the ruler
/// (util/test_wait.hpp's console_drain(), 200 ms: the 256-byte ring is
/// 22 ms at 115200). False on a wedged console, and the letter's verdict
/// is told so.
bool console_drain() {
    const bool idle = brio::console_drain<Ruler, Serial>();
    drains_ok = drains_ok && idle;
    return idle;
}

/// A letter's one verdict: it ran (`ok`), and every run it measured began
/// on a silent console - a line still leaving puts SERCOM5's interrupts
/// in the run.
void ran(bool ok = true) {
    bench.verdict("ran, the console silent before every measured run", ok && drains_ok);
    drains_ok = true;
}

/// A run's numbers divided by its units, rounded to the nearest.
BenchSample per_unit(const BenchSample& s, uint32_t units) {
    const auto avg = [units](uint32_t v) { return (v + units / 2u) / units; };
    return {avg(s.wall), avg(s.busy), avg(s.irq), avg(s.isr)};
}

void print_totals(uint32_t units, const char* what, const BenchSample& s) {
    print(serial, "  over ", units, ' ', what, ": wall=", s.wall, " busy=", s.busy, " irq=", s.irq,
          " isr=", s.isr, crlf);
}

/// The best (shortest wall) of 8 measured intervals of `op`; the barrier
/// after each run keeps what op wrote alive.
template <typename Op>
BenchSample best_of_8(Op op) {
    BenchSample best{};
    Interval iv;
    for (uint8_t run = 0; run < 8u; ++run) {
        iv.start();
        op();
        const BenchSample s = iv.stop();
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
constexpr uint32_t probe_due = SysClock::hz / 1'000'000u * probe_us;   // 47 952
constexpr uint32_t reps = 1000u;

/// The stamp pairs, placed where the vectors are (the file header).
/// noinline, so the placement is this loop's and not its caller's.
BENCH_PLACEMENT [[gnu::noinline]] uint32_t run_stamps() {
    Stopwatch<Ruler> sw;
    sw.start();
    for (uint32_t i = 0; i < reps; ++i) {
        empty_meter.enter();
        empty_meter.leave();
        asm volatile("" ::: "memory");
    }
    return sw.elapsed();
}

void tr_ruler() {
    console_drain();
    (void)delay_us(clock, probe_us);   // the wait's code into the flash cache
    const bool whole_ms_refused = !delay_us(clock, 1000u);

    Stopwatch<Ruler> sw;
    sw.start();
    const bool served = delay_us(clock, probe_us);
    const uint32_t took = sw.elapsed();
    print(serial, "  delay_us(clock, ", probe_us, ") served=", served, ": ", took,
          " cycles on the ruler (due ", probe_due, "); delay_us(clock, 1000) refused=",
          whole_ms_refused, crlf);
    bench.verdict("the ruler reads delay_us(999) at least the due cycles",
                  served && took >= probe_due);
    // The ruler and delay_us() share the core clock, so the span is the due
    // cycles and what lands in it: the poll's last turn and the ruler's
    // reads (tens of cycles) and the 1 kHz tick's handler, at most one in
    // 999 us (a few hundred cycles) - under 1 %, inside the 5 per cent.
    bench.verdict("and under the due cycles + 5 per cent", took <= probe_due + probe_due / 20u);

    // ruler: one read
    {
        console_drain();
        volatile uint32_t sink = 0;
        Interval iv;
        iv.start();
        for (uint32_t i = 0; i < reps; ++i) {
            sink = Ruler::now();
        }
        const BenchSample s = iv.stop();
        (void)sink;
        print_totals(reps, "reads", s);
        bench_line(serial, "ruler", 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // stamp: one enter()+leave() pair, nothing between
    {
        console_drain();
        const BenchCounters c0 = snapshot(sercom_meter, tick_meter, empty_meter);
        const uint32_t wall = run_stamps();
        const BenchSample s =
            bench_sample(wall, c0, snapshot(sercom_meter, tick_meter, empty_meter));
        print_totals(reps, "pairs", s);
        bench_line(serial, "stamp", 0u, per_unit(s, reps), Ruler::hz(), 0u);
    }

    // interval: an empty measured interval, best of 8
    console_drain();
    bench_line(serial, "interval", 0u, best_of_8([] {}), Ruler::hz(), 0u);

    // window: one idle turn with nothing pending but the tick
    {
        console_drain();
        const uint32_t turns0 = Idle::idle_turns();
        Interval iv;
        iv.start();
        while (iv.elapsed() < Ruler::hz() / 10u) {
            disable_interrupts();
            Idle::idle();
        }
        const BenchSample s = iv.stop();
        const uint32_t turns = Idle::idle_turns() - turns0;
        print_totals(turns, "turns", s);
        bench_line(serial, "window", 0u, per_unit(s, turns), Ruler::hz(), 0u);
    }
    ran();
}

// =============================================================================
// m - memcpy and memset
// =============================================================================
alignas(4) uint8_t mem_src[max_size + 4u];
alignas(4) uint8_t mem_dst[max_size + 4u];
volatile uint32_t mem_len = 0;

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
constexpr uint32_t scan_sizes[] = {15, 50, max_size};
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
    console_drain();
    for (const CopyAlignment& a : copy_alignments) {
        for (const uint32_t n : sizes) {
            bench_line(serial, a.op, n, copy_at(n, a.dst, a.src), Ruler::hz(), memcpy_wire_bps);
            console_drain();
        }
        bench_line(serial, a.op, line_run_bytes, copy_at(line_run_bytes, a.dst, a.src), Ruler::hz(), memcpy_wire_bps);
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
            mem_src[off + i] = static_cast<uint8_t>(0x80u | (i * 7u + 1u));
        }
        mem_src[off + n] = 0u;
        const BenchSample a = best_of_8([off] {
            const char* p = reinterpret_cast<const char*>(mem_src + off);
            __asm__ volatile("" : "+r"(p));
            scan_sink = strlen(p);
        });
        bench_line(serial, strlen_op, n, a, Ruler::hz(), scan_wire);
        console_drain();
        const uint32_t bound = n < 64u ? 64u : n + 1u;
        const BenchSample b = best_of_8([off, bound] {
            const void* p = mem_src + off;
            uint32_t len = bound;
            __asm__ volatile("" : "+r"(p), "+r"(len));
            scan_sink = reinterpret_cast<size_t>(memchr(p, 0, len));
        });
        bench_line(serial, memchr_op, n, b, Ruler::hz(), scan_wire);
        console_drain();
    }
}

void tm_memory() {
    for (uint32_t i = 0; i < max_size; ++i) {
        mem_src[i] = static_cast<uint8_t>(i);
    }
    for (const uint32_t n : sizes) {
        mem_len = n;
        const uint32_t len = mem_len;
        console_drain();
        const BenchSample s = best_of_8([len] { std::memcpy(mem_dst, mem_src, len); });
        bench_line(serial, "memcpy", n, s, Ruler::hz(), memcpy_wire_bps);
    }
    for (const uint32_t n : sizes) {
        mem_len = n;
        const uint32_t len = mem_len;
        console_drain();
        const BenchSample s = best_of_8([len] { std::memset(mem_dst, 0x5A, len); });
        bench_line(serial, "memset", n, s, Ruler::hz(), memset_wire_bps);
    }
    copy_alignment_lines();
    scan_lines(0, "strlen", "memchr");
    scan_lines(1, "strlen.s1", "memchr.s1");
    ran();
}

// =============================================================================
// p - a print through the console
// =============================================================================
/// The payload: rows of 62 digits and a CRLF, NUL-terminated; the string
/// of length n is its last n bytes. WORD-ALIGNED, so a string of a length
/// that is a multiple of four starts on a word (max_size is one) and
/// meets a ring run starting on one: the copy measured is the word path
/// whatever the linker's placement (sercom.hpp, copy_run()).
alignas(4) constexpr std::array<char, max_size + 1u> payload = [] {
    std::array<char, max_size + 1u> t{};
    for (uint32_t i = 0; i < max_size; ++i) {
        const uint32_t col = i % 64u;
        t[i] = col == 62u ? '\r' : col == 63u ? '\n' : static_cast<char>('0' + (i / 64u + col) % 10u);
    }
    t[max_size] = '\0';
    return t;
}();

void tp_print() {
    Interval iv;
    for (const uint32_t n : sizes) {
        console_drain();
        const char* text = payload.data() + (max_size - n);
        iv.start();
        print(serial, text);
        const bool drained = console_drain();
        const BenchSample s = iv.stop();
        print(serial, crlf);
        if (!drained) {
            print(serial, "  the drain's bound ran out: the line below is not a drained print", crlf);
        }
        bench_line(serial, "print", n, s, Ruler::hz(), print_wire_bps);
    }
    ran();
}

// =============================================================================
// t - the tick's floor
// =============================================================================
void tt_tick() {
    console_drain();
    Interval iv;
    iv.start();
    while (iv.elapsed() < Ruler::hz()) {
        disable_interrupts();
        Idle::idle();
    }
    const BenchSample s = iv.stop();
    bench_line(serial, "tick", 0u, s, Ruler::hz(), 0u);
    ran();
}

// =============================================================================
// e - the SPI host above the wire: spi.poll, spi.poll.rx, spi.req, spi.async
// =============================================================================
namespace ee {

/// SERCOM1 as an SPI host on PA16 (MOSI), PA19 (SCK), PA18 (MISO, left
/// floating: the bytes are not judged here) - test_samc_spi's host pads.
constexpr SpiPads spi_pads{
    .data_out = SercomPad::pad0,
    .sck = SercomPad::pad3,
    .ss = SercomPad::pad1,
    .data_in = SercomPad::pad2,
    .data_out_pin = {'A', 16, PinFunction::c},
    .sck_pin = {'A', 19, PinFunction::c},
    .ss_pin = {'A', 17, PinFunction::c},
    .data_in_pin = {'A', 18, PinFunction::c},
};

/// The host: the polled loop. It shares SERCOM1 with letter u's loop and
/// the two are never up at once; it arms no interrupt.
using SpiPoll = SpiHost<1, spi_pads, 0, NoDmaEngine, NoDmaEngine, HotSpi>;

uint8_t spi_tx[256];
uint8_t spi_rx[256];

/// The two real pads of spi.req: the select on SERCOM1's SS pad, which a
/// software-select host never claims, and the D/C on the board's LED.
using CsPin = Pin<'A', 17>;
using DcPin = Pin<'B', 23>;

constexpr uint8_t bauds[] = {1, 7};   // 12 MHz (f_ref/4) and 3 MHz (f_ref/16)
constexpr uint16_t sizes_e[] = {16, 256};
constexpr uint8_t req_baud = 7;       // spi.req at 3 MHz: 128 cycles a byte
constexpr uint8_t cmd_byte = 0x2C;    // a DCS memory write, as a command byte

/// A request over the shared buffers, the fields assigned by NAME (the
/// descriptor's order is the host's own business).
template <typename Host>
typename Host::Request request(uint16_t len, bool duplex, uint8_t baud, bool polled) {
    typename Host::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(spi_tx));
    r.rx = duplex ? lend<Lease::reply>(static_cast<uint8_t*>(spi_rx))
                  : Borrowed<uint8_t, Lease::reply>{};
    r.len = len;
    r.baud = baud;
    r.mode = SpiMode::mode0;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    return r;
}

/// The wire's cycles for n frames at this BAUD.
uint32_t wire_cycles(uint32_t n, uint8_t baud) {
    return n * 8u * (SysClock::hz / spi_sck_hz(SysClock::hz, baud));
}

/// spi.poll (the WRITE shape: tx set, rx null) and spi.poll.rx (the
/// RECEIVE shape: tx and rx set), two sizes, two rates, the best of 8;
/// STATUS.BUFOVF cleared before and read after every run.
void poll() {
    for (const bool receive : {false, true}) {
        for (const uint8_t baud : bauds) {
            const uint32_t sck = spi_sck_hz(SysClock::hz, baud);
            for (const uint16_t n : sizes_e) {
                console_drain();
                BenchSample best{};
                uint8_t overruns = 0;
                Interval iv;
                for (uint8_t run = 0; run < 8u; ++run) {
                    SpiPoll::Resource::clear_status(SpiStatus::overflow);
                    const auto r = request<SpiPoll>(n, receive, baud, true);
                    iv.start();
                    (void)SpiPoll::start(r);
                    const BenchSample s = iv.stop();
                    asm volatile("" ::: "memory");
                    if (SpiPoll::Resource::overflow_flag()) {
                        ++overruns;
                    }
                    if (run == 0u || s.wall < best.wall) {
                        best = s;
                    }
                }
                bench_line(serial, receive ? "spi.poll.rx" : "spi.poll", n, best, Ruler::hz(),
                           sck / 8u);
                print(serial, "  ", receive ? "receive (tx and rx)" : "write (rx null)", ", SCK ",
                      sck, " Hz, wire ", wire_cycles(n, baud), " cycles, above it ",
                      best.wall - wire_cycles(n, baud), ", BUFOVF after ", overruns, " of 8 runs",
                      crlf);
            }
        }
    }
}

/// spi.req: the fixed cost of a polled request with a scripted D/C and a
/// real select.
template <typename Host>
void req(const char* op) {
    static constexpr uint16_t lens[] = {0, 2, 15};
    static const uint8_t cmd[1] = {cmd_byte};
    for (const uint16_t len : lens) {
        console_drain();
        const uint32_t bytes = 1u + len;
        const BenchSample s = best_of_8([len] {
            auto r = request<Host>(len, false, req_baud, true);
            r.cs = CsPin::ref();
            r.dc = DcPin::ref();
            r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(cmd));
            r.cmd_len = 1;
            (void)Host::start(r);
        });
        bench_line(serial, op, bytes, s, Ruler::hz(), spi_sck_hz(SysClock::hz, req_baud) / 8u);
        print(serial, "  cmd 1 + data ", len, ", status ", Host::status(), ": fixed = wall - wire = ",
              s.wall - wire_cycles(bytes, req_baud), " cycles", crlf);
    }
}

/// THE TWO WAYS' FIXED COSTS on the engined host (the pair, channels 0 and
/// 1, the host's placement): the same 64-frame request at 3 MHz on the engines
/// and polled through the same call, written and read. E is the least busy of
/// the first's 8 runs - start(), the one TXC vector, the masked idle wait's own
/// turns - and F the rest of the second above the wire; E - F, the ruler's own
/// cycles cancelling, is what the engines cost the core beyond the loop's
/// turn-around, and the page turns it into the length from which they repay.
using SpiDma = SpiHost<1, spi_pads, 0, EngineIf<!i2c_image, DmaTxEngine<0>>,
                       EngineIf<!i2c_image, DmaRxEngine<1>>, HotSpi>;
volatile bool spi_dma_live = false;
volatile bool spi_dma_done = false;

struct TwoWays {
    BenchSample best{};
    uint32_t least_busy = 0;
    bool engined = false;
    bool ok = true;
};

/// The budget of an engined transfer's masked idle wait: 10 ms, fifteen
/// times the longest letter e starts (1024 frames at 12 MHz, 683 us) and
/// ten tick periods.
constexpr uint32_t engine_budget = us_cycles<Ruler>(10'000);

TwoWays two_ways(const char* op, uint16_t n, bool read, uint8_t baud, bool polled) {
    auto r = request<SpiDma>(n, read, baud, polled);
    r.cs = CsPin::ref();
    console_drain();
    TwoWays t{};
    Interval iv;
    for (uint8_t run = 0; run < 8u; ++run) {
        spi_dma_done = false;
        iv.start();
        bool done = SpiDma::start(r);
        const bool went = !done;
        // The masked idle wait, bounded in ruler time on the interval's
        // own start stamp. Not the shared wait_until(): its opening ruler
        // read would land in the busy this line reports. The ruler is read
        // only after a wake that did not finish the transfer, so the
        // common run - one wake, the completion's - reads it never.
        while (!done) {
            disable_interrupts();
            if (spi_dma_done) {
                enable_interrupts();
                done = true;
                break;
            }
            Idle::idle();
            if (!spi_dma_done && iv.elapsed() >= engine_budget) {
                break;
            }
        }
        const BenchSample s = iv.stop();
        asm volatile("" ::: "memory");
        t.ok = t.ok && done && SpiDma::status() == spi_ok;
        t.engined = went;
        if (run == 0u || s.wall < t.best.wall) {
            t.best = s;
        }
        if (run == 0u || s.busy < t.least_busy) {
            t.least_busy = s.busy;
        }
    }
    bench_line(serial, op, n, t.best, Ruler::hz(), spi_sck_hz(SysClock::hz, baud) / 8u);
    print(serial, "  ", read ? "read" : "write", " of ", n, polled ? " polled" : " on the engines",
          ": the wire ", wire_cycles(n, baud), " cycles, the least busy ", t.least_busy,
          ", ended spi_ok every run ", t.ok, crlf);
    return t;
}

void engines() {
    if (!SpiDma::init(clock)) {
        print(serial, "  the engined host did not come up", crlf);
        return;
    }
    spi_dma_live = true;
    uint32_t e[2] = {};
    uint32_t f[2] = {};
    for (uint8_t read = 0; read < 2u; ++read) {
        const TwoWays a = two_ways(read ? "spi.async.rx" : "spi.async", 64, read != 0u, req_baud, false);
        const TwoWays b = two_ways(read ? "spi.e.poll.rx" : "spi.e.poll", 64, read != 0u, req_baud, true);
        const uint32_t wire = wire_cycles(64, req_baud);
        e[read] = a.least_busy;
        f[read] = b.best.wall > wire ? b.best.wall - wire : 0u;
    }
    // The engines at the wire's fastest: a write of 1024 at 24 and 12 MHz.
    for (const uint8_t baud : {0, 1}) {
        (void)two_ways("spi.dma", 1024, false, baud, false);
    }
    spi_dma_live = false;
    SpiDma::release();
    print(serial, "  E (the engines' least busy): read ", e[1], ", written ", e[0],
          "; F (the polled rest above the wire): read ", f[1], ", written ", f[0], "; E - F: read ",
          e[1] > f[1] ? e[1] - f[1] : 0u, ", written ", e[0] > f[0] ? e[0] - f[0] : 0u, crlf);
}

}  // namespace ee

void te_spi_host() {
    for (uint32_t i = 0; i < 256u; ++i) {
        ee::spi_tx[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    ee::CsPin::output();
    ee::CsPin::set();
    ee::DcPin::output();
    ee::DcPin::clear();
    if (!ee::SpiPoll::init(clock)) {
        print(serial, "  the SPI host did not come up", crlf);
        ran(false);
        return;
    }
    ee::poll();
    ee::req<ee::SpiPoll>("spi.req");
    ee::SpiPoll::release();
    ee::engines();
    ee::CsPin::release();
    ee::DcPin::release();
    ran();
}

// =============================================================================
// u - the UART transport on a loop: uart.tx, uart.rx, uart.edge
// =============================================================================
namespace uu {

/// SERCOM1 as a USART whose receiver listens on its own transmitter's pad:
/// TxD and RxD both on PAD[2] (TXPO 0x1, RXPO 0x2), PA18 under function C
/// - the loop-back "through the pad" of 31.6.3.8, no wire of its own.
/// PA18 is letter e's MISO, the pad a far board's receiver meets (an
/// input, never a driver); the two transports below and letter e's SPI
/// host share SERCOM1 and are never up at once (`live`).
constexpr UartPads loop_pads{
    .tx = SercomPad::pad2,
    .rx = SercomPad::pad2,
    .tx_pin = {'A', 18, PinFunction::c},
    .rx_pin = {'A', 18, PinFunction::c},
};

/// The two shapes: the plain transport (a 4096 ring, so a 4096-byte run is
/// queued in one call but its last byte), and the transmit engine beside
/// the interrupt receiver - the Uart's transmit slot (samc21/sercom.hpp),
/// claimed at init() and given back at release().
using LoopIrq = Uart<1, loop_pads, 512, 4096>;
using LoopTxE = Uart<1, loop_pads, 512, 2048, EngineIf<!i2c_image, DmaTxEngine<0>>, NoDmaEngine,
                     std::conditional_t<i2c_image, InFlash, HotEngine>>;

enum class Live : uint8_t { none, irq, txe };
volatile Live live = Live::none;

/// The edge's stamp: when the receive ring first holds `want` bytes, in
/// SERCOM1's vector, which published the last of them.
volatile bool stamping = false;
volatile uint32_t want = 0;
volatile uint32_t edge_at = 0;
volatile bool edge_seen = false;

/// `pending` is asked only while a stamp is wanted: outside letter u's
/// edge line the plain loop's vector pays one flag test for it.
template <typename Pending>
[[gnu::always_inline]] inline void check_edge(Pending pending) {
    if (stamping && !edge_seen && pending() >= want) {
        edge_at = Ruler::now();
        edge_seen = true;
    }
}

constexpr uint32_t rates[] = {115'200u, 1'000'000u, 3'000'000u};

/// A run's counters at one instant: every meter (for busy), and SERCOM1's
/// and the DMAC's apart (the irq and isr a line names), with the ruler.
struct Mark {
    BenchCounters all, s1, dm, s5;
    uint32_t t;
};
[[gnu::always_inline]] inline Mark mark() {
    SamPlatform::CriticalSection guard;
    return {bench_counters<Idle>(sercom_meter, tick_meter, dmac_meter, sercom1_meter),
            bench_counters<Idle>(sercom1_meter), bench_counters<Idle>(dmac_meter),
            bench_counters<Idle>(sercom_meter), Ruler::now()};
}
struct Run {
    BenchSample all, s1, dm, s5;
};
Run between(const Mark& a, const Mark& b) {
    const uint32_t wall = b.t - a.t;
    return {bench_sample(wall, a.all, b.all), bench_sample(wall, a.s1, b.s1),
            bench_sample(wall, a.dm, b.dm), bench_sample(wall, a.s5, b.s5)};
}
/// The line: the wall and busy of the run, the irq and isr of the vector
/// named.
BenchSample line_of(const BenchSample& all, const BenchSample& vec) {
    return {all.wall, all.busy, vec.irq, vec.isr};
}

const uint8_t* bytes_of(uint32_t n) {
    return reinterpret_cast<const uint8_t*>(payload.data()) + (max_size - n);
}

uint32_t char_cycles(uint32_t baud) { return 10u * SysClock::hz / baud; }

/// The console falls silent (letter p's drain: a line still leaving puts
/// SERCOM5's interrupts in the run) and the loop's line idles four frames
/// (40 bits, rounded up to the microsecond).
void settle(uint32_t baud) {
    console_drain();
    spin_us<Ruler>((40'000'000u + baud - 1u) / baud);
}

/// The per-unit figures under a line: interrupts and handler cycles per
/// byte, in hundredths.
void per_byte(const char* what, const BenchSample& v, uint32_t n) {
    const uint32_t irq100 = v.irq * 100u / n;
    const uint32_t isr100 = v.isr * 100u / n;
    print(serial, "  ", what, ": ", irq100 / 100u, '.', static_cast<char>('0' + irq100 % 100u / 10u),
          static_cast<char>('0' + irq100 % 10u), " interrupts a byte, ", isr100 / 100u, '.',
          static_cast<char>('0' + isr100 % 100u / 10u), static_cast<char>('0' + isr100 % 10u),
          " handler cycles a byte", crlf);
}

template <typename U>
void counters_line() {
    print(serial, "  counters: frame ", U::frame_errors(), " parity ", U::parity_errors(),
          " hw_overrun ", U::hw_overruns(), " rx_overrun ", U::rx_overruns(), crlf);
}

/// uart.tx: n bytes through U, then the wait until the last stop bit
/// (TXC): the plain transport's thread SPINS (busy = wall, the shape is
/// irq and isr), the engined one IDLES between completions (busy is the
/// CPU's share). `handed` says the transport has given the hardware its
/// last byte: DRE disarmed on the plain one, the engine free on the other.
/// The budget of a whole uart.tx run: 1 s, nearly three times the
/// longest (4096 bytes at 115200, 356 ms).
constexpr uint32_t tx_run_budget = us_cycles<Ruler>(1'000'000);
/// The budget of the last stop bit after the last byte is handed over:
/// 1 ms, nearly six times the two frames still in DATA and the shifter at
/// 115200 (174 us).
constexpr uint32_t last_frames_us = 1'000;

template <typename U, bool engined, typename Handed>
Run tx_run(uint32_t n, Handed handed, bool& ok) {
    const uint8_t* p = bytes_of(n);
    const Mark a = mark();
    // Both waits are bounded in ruler time on the run's own start stamp,
    // the ruler read only on a turn that moved nothing: a run that
    // progresses pays no read in its busy, and a stalled one still ends.
    // Not the shared wait_until() for the same reason as letter e's wait.
    bool stalled = false;
    uint32_t done = U::write_bulk(std::span<const uint8_t>(p, n));
    while (done < n) {
        if constexpr (engined) {
            disable_interrupts();
            Idle::idle();
        }
        const uint32_t took = U::write_bulk(std::span<const uint8_t>(p + done, n - done));
        done += took;
        if (took == 0u && Ruler::now() - a.t >= tx_run_budget) {
            stalled = true;
            break;
        }
    }
    while (!stalled) {
        if constexpr (engined) {
            disable_interrupts();
            if (handed()) {
                enable_interrupts();
                break;
            }
            Idle::idle();
            if (handed()) {
                continue;   // asked again, masked, at the loop's top
            }
        } else if (handed()) {
            break;
        }
        if (Ruler::now() - a.t >= tx_run_budget) {
            stalled = true;
        }
    }
    // The thread spins here in both shapes: a ruler read per turn lands in
    // a spin's busy, which is all of its wall anyway.
    const bool last_out =
        !stalled && wait_until<Ruler>([] { return U::Resource::txc_flag(); }, last_frames_us);
    const Mark b = mark();
    ok = done == n && last_out;
    return between(a, b);
}

void tx_lines() {
    for (const uint32_t baud : rates) {
        for (const uint32_t n : {256u, 4096u}) {
            live = Live::irq;
            bool ok = false;
            (void)LoopIrq::init(clock, baud);
            LoopIrq::Resource::enable_rxc_interrupt(false);   // the loop's receiver is not measured here
            settle(baud);
            const Run r = tx_run<LoopIrq, false>(
                n, [] { return (LoopIrq::Resource::armed() & SercomFlag::dre) == 0u; }, ok);
            LoopIrq::release();
            live = Live::none;
            bench_line(serial, "uart.tx", n, line_of(r.all, r.s1), Ruler::hz(), baud / 10u);
            per_byte("SERCOM1", r.s1, n);
            if (!ok) {
                print(serial, "  the run did not complete", crlf);
            }
        }
    }
    for (const uint32_t baud : rates) {
        for (const uint32_t n : {256u, 4096u}) {
            live = Live::txe;
            bool ok = false;
            (void)LoopTxE::init(clock, baud);
            LoopTxE::Resource::enable_rxc_interrupt(false);
            settle(baud);
            const uint32_t turns0 = Idle::idle_turns();
            const Run r =
                tx_run<LoopTxE, true>(n, [] { return !DmaTxEngine<0>::busy(); }, ok);
            const uint32_t idle_turns = Idle::idle_turns() - turns0;
            LoopTxE::release();
            live = Live::none;
            bench_line(serial, "uart.tx.dma", n, line_of(r.all, r.dm), Ruler::hz(), baud / 10u);
            print(serial, "  DMAC ", r.dm.irq, " completions, SERCOM1 ", r.s1.irq,
                  " interrupts, ", idle_turns, " idle turns, console ", r.s5.irq,
                  " interrupts (rx ", Serial::rx_pending(), ", frame ", Serial::frame_errors(),
                  "); CPU share ",
                  r.all.busy * 100u / r.all.wall, " per cent", crlf);
            if (!ok) {
                print(serial, "  the run did not complete", crlf);
            }
        }
    }
}

/// Compare what the ring holds with what was sent, and release it.
template <typename U>
uint32_t check_and_consume(const uint8_t* sent, uint32_t n) {
    uint32_t bad = 0;
    uint32_t seen = 0;
    while (seen < n) {
        const auto run = U::read_span();
        if (run.empty()) {
            break;
        }
        for (uint32_t i = 0; i < run.size() && seen < n; ++i, ++seen) {
            bad += run[i] != sent[seen] ? 1u : 0u;
        }
        U::consume(static_cast<uint32_t>(run.size()));
    }
    return bad + (n - seen);
}

/// uart.rx through the interrupt receiver: the transmit engine sends the
/// burst (its completions are the DMAC's, apart), the thread spins until
/// the ring holds it; irq and isr are SERCOM1's - the receiver's shape,
/// one entry for every byte or for every level the handler takes.
void rx_lines() {
    for (const uint32_t baud : rates) {
        for (const uint32_t n : {16u, 256u}) {
            live = Live::txe;
            (void)LoopTxE::init(clock, baud);
            settle(baud);
            const uint8_t* p = bytes_of(n);
            const Mark a = mark();
            // Whole: 256 bytes at most into a 2048-byte ring, empty after init().
            (void)LoopTxE::write_bulk(std::span<const uint8_t>(p, n));
            // The thread spins until the ring holds the burst: 100 ms,
            // over four times the longest (256 bytes at 115200, 22 ms). A
            // burst that never completes shows as missing bytes below.
            const bool whole =
                wait_until<Ruler>([n] { return LoopTxE::rx_pending() >= n; }, 100'000);
            const Mark b = mark();
            const Run r = between(a, b);
            const uint32_t bad = check_and_consume<LoopTxE>(p, n);
            bench_line(serial, "uart.rx", n, line_of(r.all, r.s1), Ruler::hz(), baud / 10u);
            per_byte("SERCOM1 (the receiver)", r.s1, n);
            print(serial, "  wrong or missing bytes ", bad,
                  whole ? "" : " (the burst did not complete in 100 ms)", crlf);
            counters_line<LoopTxE>();
            LoopTxE::release();
            live = Live::none;
        }
    }
}

/// uart.edge: the cycles from the burst's last stop bit to the receive
/// ring holding the burst's last byte, stamped in SERCOM1's vector.
/// The thread spins until the transmitter holds the burst's last byte
/// (`handed`), then MASKS and spins on its TXC: TXC's rise is stamped
/// exactly, and the receive side's interrupt, pended under the mask,
/// runs the moment it lifts - so the number is the handler's own latency
/// past the last stop bit. The receiver had the byte BEFORE that: it
/// takes the frame at its stop bit's middle sample (31.6.2.6), seven
/// sixteenths of a bit before TXC. The mask lasts the last two frames at
/// most, which the receiver's two levels hold.
template <typename U, typename Handed>
void edge_once(const char* op, uint32_t baud, uint32_t n, Handed handed) {
    settle(baud);
    const uint8_t* p = bytes_of(n);
    want = n;
    edge_seen = false;
    stamping = true;
    // Whole: four bytes into a 4096-byte ring, empty after the loop's init().
    (void)U::write_bulk(std::span<const uint8_t>(p, n));
    // The last byte handed over within 10 ms (four frames at 115200 are
    // 347 us); then, masked, TXC within 500 us - the two frames left, 174
    // us, and under the one tick period a masked ruler can count across
    // (Ticker::cycles() copes with one pending tick); then the vector's
    // stamp within 10 ms. A wait that runs out shows as NOT SEEN below.
    const bool lead = wait_until<Ruler>([&handed] { return handed(); }, 10'000);
    disable_interrupts();
    const bool txc = lead && wait_until<Ruler>([] { return U::Resource::txc_flag(); }, 500);
    const uint32_t t_txc = Ruler::now();
    enable_interrupts();
    (void)wait_until<Ruler>([] { return edge_seen; }, 10'000);   // edge_seen is the answer, printed
    stamping = false;
    const uint32_t bad = check_and_consume<U>(p, n);
    const BenchSample s{edge_seen ? edge_at - t_txc : 0u, 0u, 0u, 0u};
    bench_line(serial, op, n, s, Ruler::hz(), 0u);
    print(serial, "  at ", baud, " baud: the edge ", edge_seen ? "seen" : "NOT SEEN",
          " by the vector, ", static_cast<int32_t>(edge_at - t_txc), " cycles past TXC",
          txc ? "" : " (TXC NOT SEEN)", "; a frame is ", char_cycles(baud),
          " cycles; wrong or missing bytes ", bad, crlf);
}

void edge_lines() {
    // The interrupt receiver's edge: a burst of four from the plain
    // transmitter on the same vector, so no other handler is pended with
    // the receiver's when the mask lifts - DRE disarms as the last byte
    // enters DATA, two frames before its stop bit. ONE RATE: the handler
    // serves a pended RXC at its own latency whatever the rate, and from
    // 1 Mbaud the transmitter's and the receiver's entries leave the thread
    // too little of a frame to mask before the last RXC (the write itself
    // outlasts the four frames), so the stamps cannot be taken apart there.
    for (const uint32_t baud : {115'200u}) {
        live = Live::irq;
        (void)LoopIrq::init(clock, baud);
        edge_once<LoopIrq>("uart.edge", baud, 4u, [] {
            return (LoopIrq::Resource::armed() & SercomFlag::dre) == 0u;
        });
        LoopIrq::release();
        live = Live::none;
    }
}

/// The copy into the ring: write_bulk() of n bytes on the engined
/// transport, freshly brought up and then given a run of 0 to 3 bytes
/// and drained, so that the ring's head stands at each of the four
/// offsets from a word (the ring storage is word-aligned); at each head
/// the source on the same offset (the two ends aligned alike) and on a
/// word (across alignments: at a head of 1 the three head bytes, the
/// dearest case). The call is timed masked, from its entry to its return:
/// the copy and the one pump that launches the block, so the difference
/// of two sizes is the copy alone.
void copy_lines() {
    constexpr uint32_t baud = 3'000'000u;
    for (const uint32_t n : {1u, 4u, 8u, 12u, 16u, 20u, 24u, 32u, 64u, 128u, 256u, 1024u}) {
        uint32_t alike[4] = {};
        uint32_t across[4] = {};
        bool engine_idle = true;
        for (uint32_t head = 0; head < 4u; ++head) {
            for (uint32_t which = 0; which < 2u; ++which) {
                live = Live::txe;
                (void)LoopTxE::init(clock, baud);
                LoopTxE::Resource::enable_rxc_interrupt(false);
                settle(baud);
                // The engine's block ends within 20 ms: six times the longest,
                // 1024 bytes at 3 Mbaud (3.4 ms).
                if (head != 0u) {
                    // Whole: three bytes at most into a 2048-byte ring, empty after init().
                    (void)LoopTxE::write_bulk(std::span<const uint8_t>(bytes_of(max_size), head));
                    engine_idle =
                        wait_until<Ruler>([] { return !DmaTxEngine<0>::busy(); }, 20'000) &&
                        engine_idle;
                }
                const uint8_t* p = bytes_of(max_size) + (which == 0u ? head : 0u);
                disable_interrupts();
                const uint32_t t0 = Ruler::now();
                // One call is what is timed: 1024 bytes at most into a 2048-byte ring, the head's
                // block out.
                (void)LoopTxE::write_bulk(std::span<const uint8_t>(p, n));
                const uint32_t w = Ruler::now() - t0;
                enable_interrupts();
                engine_idle = wait_until<Ruler>([] { return !DmaTxEngine<0>::busy(); }, 20'000) &&
                              engine_idle;
                LoopTxE::release();
                live = Live::none;
                (which == 0u ? alike : across)[head] = w;
            }
        }
        print(serial, "  uart.copy write_bulk n=", n, ": aligned alike ", alike[0], ' ', alike[1], ' ',
              alike[2], ' ', alike[3], ", source on a word ", across[0], ' ', across[1], ' ', across[2],
              ' ', across[3], " cycles at ring heads 0..3",
              engine_idle ? "" : " (an engine block did not end in 20 ms)", crlf);
    }
}

}  // namespace uu

void tu_uart() {
    console_drain();
    uu::tx_lines();
    uu::rx_lines();
    uu::edge_lines();
    uu::copy_lines();
    ran();
}

// =============================================================================
// i - the I2C host: i2c.write, i2c.read, i2c.wr, i2c.probe
// =============================================================================
namespace di {

/// SERCOM3 on PA22 (SDA, PAD[0]) / PA23 (SCL, PAD[1]), function C - the
/// pads test_samc_i2c runs on - on the desk's 5 V node with the peer.
constexpr I2cPads bus_pads{
    .sda_pin = {'A', 22, PinFunction::c},
    .scl_pin = {'A', 23, PinFunction::c},
};
/// The host with no engine: every tenure on its byte pump.
using Pump = I2cHost<3, bus_pads>;
/// The same SERCOM with the transmit engine on channel 0: a write named
/// I2cEngine::dma rides the DMA, a read stays on the pump (samc21/i2c.hpp).
/// The two take SERCOM3 in turn (`dma_live`), in the image that gives
/// channel 0 to SERCOM3 (the groups above).
using Dma = I2cHost<3, bus_pads, 0, EngineIf<i2c_image, DmaTxEngine<0>>>;
volatile bool dma_live = false;

/// The bus's rise time, measured on this node by the AVR128DA48's
/// TCB meters (test_avr_twi letter b: the SCL period over the register's
/// floor): 166 ns. The chapter's formula (33.6.2.4.1) with it is the SCL
/// period the wire field charges, and init() is told the same figure.
constexpr uint32_t rise_ns = 166u;
constexpr uint32_t rise_cycles = (SysClock::hz / 1000u * rise_ns + 500'000u) / 1'000'000u;

constexpr uint8_t peer_addr = 0x2C;       ///< the address the peer serves at
constexpr uint8_t absent_addr = 0x77;     ///< nobody's

/// Whether the SERCOM3 vector is metered, and the tenure's edge.
volatile bool metered = false;
volatile bool done = false;

/// Letter e's SPI buffers, reused: the letters run one at a time, and the
/// SRAM-placed twin of this image keeps its room for the stack.
uint8_t (&i2c_tx)[256] = ee::spi_tx;
uint8_t (&i2c_rx)[256] = ee::spi_rx;

template <typename H>
[[gnu::always_inline]] inline void serve_vector() {
    if (H::isr()) {
        done = true;
    }
}
/// The engined host's SERCOM body, called from the vector rather than
/// flattened into it: the pump's body stays the vector's alone, as in a
/// program that binds one host (flattened beside it, the second body
/// measured 26 cycles more on each pumped byte, one image against another -
/// docs/samc21/i2c.md says how far an image's layout alone moves a
/// figure). The call is in the engined write's figures: two of its three
/// entries pass through it.
[[gnu::noinline]] void serve_dma_sercom() { serve_vector<Dma>(); }
/// The engined host's DMAC body: the block's end re-arms the last byte's
/// MB, a transfer error ends the tenure.
[[gnu::always_inline]] inline void serve_dma_vector() {
    if (Dma::dma_isr()) {
        done = true;
    }
}

/// One tenure on the pump, spun to its completion, bounded: the command
/// channel's own tenures.
uint8_t link(uint8_t addr, const uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn) {
    Pump::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = txn;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rxn;
    r.speed = I2cSpeed::standard_100k;
    done = false;
    if (Pump::start(r)) {
        return Pump::status();
    }
    // 300 ms: a command frame of at most max_payload + 4 bytes at 100 kHz
    // is a few milliseconds, the peer's stretching included.
    if (!wait_until<Ruler>([] { return done; }, 300'000)) {
        (void)Pump::recover();
        return 0xEE;
    }
    return Pump::status();
}

/// The command channel's frame and answer, in letter m's buffers (free
/// while this letter runs: the SRAM twin's room is tight).
uint8_t (&frame_buf)[twilink::max_payload + 4] =
    reinterpret_cast<uint8_t (&)[twilink::max_payload + 4]>(mem_src);
uint8_t (&resp_buf)[twilink::response_bytes] =
    reinterpret_cast<uint8_t (&)[twilink::response_bytes]>(mem_dst);

/// One command frame to the peer and its ack collected (twi_link.hpp).
bool command(twilink::Op op, const uint8_t* p, uint8_t len) {
    for (uint8_t k = 0; k < 3u; ++k) {
        uint8_t n = 0;
        twilink::write_frame(
            [&](uint8_t b) {
                if (n < sizeof frame_buf) frame_buf[n++] = b;
            },
            op, p, len);
        if (link(twilink::command_addr, frame_buf, n, nullptr, 0) == i2c_ok) {
            spin_us<Ruler>(2'000);
            if (link(twilink::command_addr, nullptr, 0, resp_buf, twilink::response_bytes) == i2c_ok) {
                twilink::Decoder dec;
                for (const uint8_t b : resp_buf) {
                    if (dec.feed(b) == twilink::Decoder::Result::frame) {
                        const twilink::Frame& f = dec.frame();
                        if (f.op == twilink::Op::ack && f.len == 2 && f.data[0] == twilink::byte_of(op)) {
                            spin_us<Ruler>(twilink::arm_ms * 1000u);
                            return true;
                        }
                    }
                }
            }
        }
        spin_us<Ruler>(400'000);
    }
    return false;
}

/// The peer becomes a client at peer_addr for `ms` milliseconds, serving
/// 0, 1, 2, ... to a read and taking any write.
bool serve(uint16_t ms) {
    twilink::Params a{};
    a.addr = peer_addr;
    a.count = 0;
    a.ms = ms;
    uint8_t p[twilink::params_size];
    twilink::put_params(p, a);
    return command(twilink::Op::serve, p, twilink::params_size);
}

struct Speed {
    I2cSpeed speed;
    const char* name;
};
constexpr Speed speeds[] = {{I2cSpeed::standard_100k, "100 kHz"},
                            {I2cSpeed::fast_400k, "400 kHz"},
                            {I2cSpeed::fast_plus_1m, "1 MHz (Fm+)"}};
constexpr uint8_t lengths[] = {1u, 2u, 16u, 255u};
constexpr uint8_t wr_lengths[] = {1u, 2u, 16u};

/// SCL rising edges in a tenure: nine a frame, one for a repeated START,
/// one for the STOP.
constexpr uint32_t rises(uint8_t tx, uint8_t rx, bool probe) {
    if (probe) {
        return 10u;
    }
    uint32_t r = 1u;
    if (tx != 0u) {
        r += 9u * (1u + tx);
    }
    if (rx != 0u) {
        r += 9u * (1u + rx) + (tx != 0u ? 1u : 0u);
    }
    return r;
}

/// The SCL period the register pair in force produces on this node, in
/// CLK_CPU cycles: 10 + BAUD + BAUDLOW + f x T_RISE (33.6.2.4.1).
template <typename H>
uint32_t period(I2cSpeed s) {
    const I2cBaud b = H::baud_of(s);
    return 10u + b.baud + (b.baudlow != 0u ? b.baudlow : b.baud) + rise_cycles;
}

/// One tenure, the best of 8 by wall: metered, the thread idles masked
/// between the vector's edges as the kernel's loop does; plain, it spins
/// on the edge and no stamp runs. Bounded at 100 ms.
/// The fewest cycles a metered run's start() took, from just before the
/// call to its return - one ruler read included (letter r's `ruler`).
uint32_t launch_min = 0;

template <typename H>
BenchSample best_tenure(const typename H::Request& r, uint8_t expect, bool spin, bool& ok) {
    BenchSample best{};
    Interval iv;
    ok = true;
    launch_min = 0xFFFFFFFFu;
    for (uint8_t run = 0; run < 8u; ++run) {
        done = false;
        iv.start();
        bool finished = false;
        if (spin) {
            finished = H::start(r);
        } else {
            const uint32_t t0 = Ruler::now();
            finished = H::start(r);
            const uint32_t launch = Ruler::now() - t0;
            launch_min = launch < launch_min ? launch : launch_min;
        }
        while (!finished) {
            if (spin) {
                if (done) {
                    finished = true;
                } else if (iv.elapsed() >= SysClock::hz / 10u) {
                    break;
                }
                continue;
            }
            disable_interrupts();
            if (done) {
                enable_interrupts();
                finished = true;
                break;
            }
            if (iv.elapsed() >= SysClock::hz / 10u) {
                enable_interrupts();
                break;
            }
            Idle::idle();
        }
        const BenchSample smp = iv.stop();
        ok = ok && finished && H::status() == expect;
        if (run == 0u || smp.wall < best.wall) {
            best = smp;
        }
        (void)delay_us(clock, 100);   // the STOP on the wire, outside the next wall
    }
    return best;
}

template <typename H>
bool op(const char* name, const char* bare, I2cSpeed s, uint8_t addr, uint8_t tx, uint8_t rx,
        bool probe, uint8_t expect, I2cEngine engine = I2cEngine::interrupt) {
    typename H::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_tx));
    r.tx_len = tx;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(i2c_rx));
    r.rx_len = rx;
    r.speed = s;
    r.engine = engine;
    const uint32_t wire = rises(tx, rx, probe) * period<H>(s);
    const uint32_t n = probe ? 0u : static_cast<uint32_t>(tx) + rx;
    const uint32_t wire_bps =
        n == 0u ? 0u : static_cast<uint32_t>((static_cast<uint64_t>(n) * SysClock::hz + wire / 2u) / wire);
    bool all = true;
    for (const bool m : {true, false}) {
        console_drain();
        metered = m;
        bool ok = false;
        for (uint8_t& b : i2c_rx) {
            b = 0xEE;
        }
        const BenchSample smp = best_tenure<H>(r, expect, !m, ok);
        metered = false;
        // The peer serves one counting stream for its whole action (its
        // index is not reset at an address): a read is exact when its bytes
        // are consecutive.
        bool exact = true;
        if (expect == i2c_ok) {
            for (uint8_t k = 1; k < rx; ++k) {
                exact = exact && i2c_rx[k] == static_cast<uint8_t>(i2c_rx[0] + k);
            }
        }
        bench_line(serial, m ? name : bare, n, smp, SysClock::hz, wire_bps);
        print(serial, "  wire ", wire, " cycles (", rises(tx, rx, probe), " SCL rises x ",
              period<H>(s), "): above the wire ", static_cast<int32_t>(smp.wall - wire));
        if (m) {
            print(serial, ", start() ", launch_min, " cycles");
        }
        print(serial, ok ? "" : " - STATUS OR COMPLETION WRONG", exact ? "" : " - READ NOT EXACT", crlf);
        all = all && ok && exact;
    }
    return all;
}

/// Every op at one speed.
bool ops(I2cSpeed s) {
    bool all = true;
    for (const uint8_t n : lengths) {
        all = op<Pump>("i2c.write", "i2c.write.bare", s, peer_addr, n, 0, false, i2c_ok) && all;
    }
    for (const uint8_t n : lengths) {
        all = op<Pump>("i2c.read", "i2c.read.bare", s, peer_addr, 0, n, false, i2c_ok) && all;
    }
    for (const uint8_t n : wr_lengths) {
        all = op<Pump>("i2c.wr", "i2c.wr.bare", s, peer_addr, 1, n, false, i2c_ok) && all;
    }
    all = op<Pump>("i2c.probe", "i2c.probe.bare", s, peer_addr, 0, 0, true, i2c_ok) && all;
    all = op<Pump>("i2c.probe.nack", "i2c.probe.nack.bare", s, absent_addr, 0, 0, true,
                   i2c_nack_addr) && all;
    all = op<Pump>("i2c.read.nack", "i2c.read.nack.bare", s, absent_addr, 0, 1, true,
                   i2c_nack_addr) && all;
    return all;
}

/// The engined host's writes at one speed: I2cEngine::dma for n = 1, 2, 16,
/// 254 (the longest the engine carries), the write-then-read with its write
/// half on the engine, and n = 255 under dma (the pump's, LEN being eight
/// bits).
constexpr uint8_t dma_lengths[] = {1u, 2u, 16u, 254u};
bool dma_ops(I2cSpeed s) {
    bool all = true;
    for (const uint8_t n : dma_lengths) {
        all = op<Dma>("i2c.write.dma", "i2c.write.dma.bare", s, peer_addr, n, 0, false, i2c_ok,
                      I2cEngine::dma) && all;
    }
    all = op<Dma>("i2c.write.dma", "i2c.write.dma.bare", s, peer_addr, 255, 0, false, i2c_ok,
                  I2cEngine::dma) && all;
    for (const uint8_t n : wr_lengths) {
        all = op<Dma>("i2c.wr.dma", "i2c.wr.dma.bare", s, peer_addr, 1, n, false, i2c_ok,
                      I2cEngine::dma) && all;
    }
    return all;
}

}  // namespace di

void ti_i2c() {
    using namespace di;
    for (uint16_t i = 0; i < 256u; ++i) {
        i2c_tx[i] = static_cast<uint8_t>(i * 7u + 3u);
    }
    (void)GclkChannel::connect(Sercom<3>::gclk_slow_id(), 0);
    if (!Pump::init(clock, rise_ns)) {
        print(serial, "  the I2C host did not come up", crlf);
        bench.verdict("the I2C host comes up", false);
        drains_ok = true;
        return;
    }
    bool all = true;
    bool first = true;
    for (const Speed& sp : speeds) {
        (void)Pump::init(clock, rise_ns);
        if (!serve(15000u)) {
            if (first) {
                // No second board on the bus: no peer, a failure.
                Pump::release();
                drains_ok = true;
                bench.verdict("no peer answered on ", "the I2C wires (0x6B: twi_peer on PA22/PA23)", false);
                return;
            }
            print(serial, "  THE PEER STOPPED ANSWERING on 0x6B", crlf);
            all = false;
            break;
        }
        first = false;
        // The peer serves for 15 s from its ack; the next command waits
        // that out (and 100 ms more) on this stopwatch.
        Stopwatch<Ruler> serving;
        serving.start();
        print(serial, "-- ", sp.name, ": BAUD ", Pump::baud_of(sp.speed).baud, '/',
              Pump::baud_of(sp.speed).baudlow, ", SCL period ", period<Pump>(sp.speed),
              " cycles (", SysClock::hz / period<Pump>(sp.speed), " Hz) with the node's ", rise_ns,
              " ns rise; the peer is twi_peer serving 0x2C", crlf);
        all = ops(sp.speed) && all;
        // The engined host for the same speed, inside the same serve.
        Pump::release();
        dma_live = true;
        if (!Dma::init(clock, rise_ns)) {
            print(serial, "  the engined I2C host did not come up", crlf);
            all = false;
        } else {
            all = dma_ops(sp.speed) && all;
        }
        Dma::release();
        dma_live = false;
        const uint32_t spent_us = serving.elapsed() / (Ruler::hz() / 1'000'000u);
        print(serial, "  (", spent_us / 1000u, " ms with the peer serving)", crlf);
        if (spent_us < 15'100'000u) {
            spin_us<Ruler>(15'100'000u - spent_us);
        }
    }
    // A DATA NACK: the peer refuses the 3rd byte it receives, and a
    // 16-byte write is i2c_nack_data, the pump's on its MB with RXNACK.
    {
        (void)Pump::init(clock, rise_ns);
        twilink::Params a{};
        a.addr = peer_addr;
        a.ms = 3000;
        a.nack_at = 3;
        uint8_t p[twilink::params_size];
        twilink::put_params(p, a);
        if (!command(twilink::Op::serve, p, twilink::params_size)) {
            print(serial, "  THE PEER DID NOT TAKE THE NACKING SERVE", crlf);
            all = false;
        } else {
            all = op<Pump>("i2c.write.nackdata", "i2c.write.nackdata.bare", I2cSpeed::standard_100k,
                           peer_addr, 16, 0, false, i2c_nack_data) && all;
            spin_us<Ruler>(3'100'000);
            (void)Pump::init(clock, rise_ns);
        }
    }
    Pump::release();
    bench.verdict("every tenure completed with its status, every read byte-exact, the console "
                  "silent before every run",
                  all && drains_ok);
    drains_ok = true;
}

void banner() {
    print(serial, crlf, bench_image, " - the benchmark skeleton (util/bench.hpp), clk=", SysClock::hz,
          " Hz, console SERCOM5 ", console_baud, " 8N1 (BAUD gives ",
          Serial::actual_baud(SysClock::hz), "), ruler SysTick cycles, vectors in ", vectors_in, ", hot paths in ", hot_in,
          crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
// One meter per vector; the placement is the file header's.
extern "C" BENCH_PLACEMENT void SERCOM5_Handler() {
    sercom_meter.enter();
    (void)Serial::isr();
    sercom_meter.leave();
}
// Letter u's transmit engine and letter e's engined SPI host take the DMAC's
// vector in turn in the first image, letter i's engined I2C host in the second,
// each live alone.
extern "C" BENCH_PLACEMENT void DMAC_Handler() {
    dmac_meter.enter();
    if (di::dma_live) {
        di::serve_dma_vector();
    } else if (ee::spi_dma_live) {
        if (ee::SpiDma::dma_isr()) {
            ee::spi_dma_done = true;
        }
    } else {
        (void)uu::LoopTxE::dma_isr();
    }
    dmac_meter.leave();
}
extern "C" BENCH_PLACEMENT void SERCOM1_Handler() {
    sercom1_meter.enter();
    if (ee::spi_dma_live && ee::SpiDma::dma_isr()) {
        ee::spi_dma_done = true;
    }
    switch (uu::live) {
        case uu::Live::irq:
            (void)uu::LoopIrq::isr();
            uu::check_edge([] { return uu::LoopIrq::rx_pending(); });
            break;
        case uu::Live::txe: (void)uu::LoopTxE::isr(); break;
        default: break;
    }
    sercom1_meter.leave();
}
extern "C" BENCH_PLACEMENT void SERCOM3_Handler() {
    if (di::metered) {
        sercom3_meter.enter();
    }
    if (di::dma_live) {
        di::serve_dma_sercom();
    } else {
        di::serve_vector<di::Pump>();
    }
    if (di::metered) {
        sercom3_meter.leave();
    }
}
extern "C" BENCH_PLACEMENT void SysTick_Handler() {
    tick_meter.enter();
    brio::Ticker::tick();
    tick_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();       // OSC48M -> GCLK0 -> 48 MHz
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset, 1/16/256/4096 bytes", tm_memory);
    bench.letter('p', "a print of 1/16/256/4096 bytes through the console", tp_print);
    bench.letter('t', "the tick's floor: one second of idle", tt_tick);
    bench.letter('e', "the SPI host above the wire: spi.poll, spi.poll.rx, spi.req, spi.async",
                 te_spi_host);
    bench.letter('u', "the UART on a loop: uart.tx, uart.rx, uart.edge", tu_uart);
    bench.letter('i', "the I2C host against the peer: i2c.write, i2c.read, i2c.wr, i2c.probe (by name: it needs "
                      "the peer board)",
                 ti_i2c, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "OSC48M" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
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
