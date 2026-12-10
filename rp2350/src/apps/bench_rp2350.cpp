// bench_rp2350 - the benchmark skeleton on an RP2350 (docs/design/benchmark.md),
// FROM ONE SOURCE ON BOTH ARCHITECTURES: the Cortex-M33 pair and the
// Hazard3 pair each build it from their own preset, and nothing below asks
// which one runs - every difference between the two cores is a name from
// rp2350/core.hpp, and the one word printed differently for each comes from
// `core_kind`, a value.
//
// NOT A TEST. Every letter prints its numbers as bench lines in the grammar
// of util/bench.hpp,
//
//   bench <op> n=<bytes> wall=<cycles> busy=<cycles> irq=<count> isr=<cycles> rate=<B/s> wire=<B/s> x=<wall/wire>
//
// and closes with one verdict, "ran", so that bin/brio reads its ALL: line.
// Letter r judges something, because a ruler that is wrong makes every other
// line wrong; and letters d, e and i judge what their lines print beside the
// numbers - every block completed and its bytes exact (d), no request
// stalled, no overrun and every receive proof exact (e), every tenure's
// status and bytes as the far end serves them (i).
//
// THE CLOCK is test_rp2350_platform's: the 12 MHz crystal through the
// system PLL to clk_sys = 150 MHz, clk_peri = clk_sys (the UART's clock),
// clk_ref = the crystal undivided.
//
// THE RULER is TIMER1 with its SOURCE on clk_sys (rp2350/timer.hpp, datasheet
// 12.8.1.1): the system timer taken off the microsecond tick and onto the
// system clock, so its counter advances once a clk_sys cycle on both
// architectures - one ruler for two instruction sets, which no core counter
// of this chip is (SysTick exists on the Arm half alone). `Ruler::now()` is
// the counter's raw low word, ONE LOAD THROUGH THE APB BRIDGE (datasheet
// 2.2.4: TIMER1 sits in the APB segment, whose reads take three cycles at
// least); `Ruler::hz()` is clk_sys.
// It is hardware, so it counts through a masked window, and 2^32 of its
// cycles are 28.6 s - every operation here is far under that. TIMER0 is left
// alone, and the RISC-V platform timer stays what it is on this target: the
// ruler of delay_us on both halves and the kernel timebase on Hazard3.
//
// THE CONSOLE is UART0 on GP0 (TX) / GP1 (RX) under function 2 at 115200
// 8N1, the Debug Probe's bridge, bound as rp2350/src/apps/console.cpp binds
// it: `Uart<0, console_pins>` with its 64/256 rings, `isr_uart0` and
// `isr_systick` bound BY NAME - a vector-table slot on the M33, a dispatch
// entry of the crt on Hazard3, one source either way.
//
// NO KERNEL, NO ACTIVE OBJECT. The prompt loop and letters r and t idle
// through `Idle::idle()` directly - `BenchIdle<Rp2350Platform<>, Ruler>`,
// called with interrupts masked after the check, the kernel loop's own
// shape - so every idle turn of the program is a measured window.
//
// THE METERS: one `IsrMeter<Ruler, Idle>` per bound vector, `uart_meter` on
// isr_uart0 and `tick_meter` on isr_systick, enter() the handler's first
// statement and leave() its last, the driver's ISR body between them. WHAT
// THE STAMPS DO NOT SEE is the way into and out of the handler and the
// handler's own prologue and epilogue: on the M33 the exception entry and
// return, which are the hardware's (the basic frame stacked, the vector
// fetched); on Hazard3 the crt's dispatch, which is software
// (rp2350/src/glue/startup_rp2350_riscv.S: the trap table's jump, seventeen
// instructions to save the caller-saved registers, the meinext loop and the
// call, seventeen to restore, mret - forty-five instructions an external
// interrupt, thirty-seven a timer one). That path is counted as idle when
// the interrupt ended a window and as busy-but-not-isr when it preempted the
// thread, so `isr` is the bodies' cycles and not the interrupt's whole
// price, and the difference is the larger on Hazard3.
//
// What each letter prints:
//   r  THE RULER'S SELF-CHECK and the instrument's cost.
//      `delay_us(clock, 999)` timed on the ruler, judged AT LEAST 999 us of
//      clk_sys cycles and under 5 per cent more. 999 and not 1000: this
//      target's delay REFUSES a request of one kernel tick or more and spends
//      no time on it (rp2350/delay.hpp, delay_us_cap). The wait counts the
//      platform timer's microsecond, which is clk_ref - the crystal - and the
//      ruler counts clk_sys off the PLL, so the verdicts compare two clocks;
//      the delay's documented price is up to one microsecond late, far inside
//      the 5 per cent. Then three bench lines with n=0 and wire=0:
//        ruler   one Ruler::now(): 1000 PAIRS of back-to-back reads under the
//                mask, the mean difference of a pair - the time one read
//                takes, with no loop in it;
//        stamp   one enter()+leave() of a meter that is no vector's, with a
//                compiler fence after each pair (so the meter's fields are
//                loaded and stored as a handler does): a loop of 1000 turns
//                of one pair and the same loop with two pairs a turn, under
//                the mask, whose difference is 1000 pairs with no loop in it
//                - what a stamp pair adds to a handler's run. Not an empty
//                loop subtracted: on Hazard3 a loop whose body is one 16-bit
//                instruction runs a cycle slower a turn when that body lands
//                word-aligned (datasheet 3.8.7.10.1), and both loops here
//                have bodies the branch predictor serves alike;
//        window  100 ms of idle turns with nothing pending but the tick,
//                every field divided by the turns: one turn's wall, busy, irq
//                and isr - IT HOLDS THE TICK HANDLER, whose cycles are its
//                isr and part of its busy.
//      A plain line beside each carries its raw totals; the stamp's also
//      carries the meter's own reading of an empty body (the cost, below).
//   m  memcpy and memset of 1, 16, 256 and 4096 bytes between two static
//      word-aligned buffers (rt.cpp's word path), through VOLATILE FUNCTION
//      POINTERS so that the call is the runtime's and not a builtin the
//      compiler expanded in place (brio/rt/selftest.hpp's reason); each the
//      best of 8 runs by wall on a Stopwatch, interrupts on: busy = wall,
//      irq and isr whatever the tick took in the run kept.
//      THE WIRE is the core's load/store floor. Each core reaches the bus
//      through one 32-bit port for loads and stores, which performs one
//      access a cycle (datasheet chapter 3's opening, "Processor subsystem":
//      "each core can perform one instruction fetch and one load or store
//      access per cycle"), and the SRAM answers with no wait state (2.1.4:
//      the AHB5 fabric "offers zero-wait-state accesses everywhere"). On
//      Hazard3 the core's own table agrees: lw and sw are one cycle each
//      (3.8.7.1). The Cortex-M33 Technical Reference Manual publishes no
//      instruction timing, so the port is the floor stated for both cores. A
//      copy moves a word with one read and one write: 2 bytes a cycle, 300
//      MB/s at 150 MHz. A fill moves it with one write: 4 bytes a cycle,
//      600 MB/s.
//      Then the copy at 60 bytes (a printed line's run) and across
//      alignments - memcpy.d1s0, memcpy.d0s1 and memcpy.d1s2, the
//      destination and the source that many bytes past a word - at every
//      size and at 60, against the same floor; then strlen and memchr (the
//      NUL within 64 bytes, as print() asks, or within n + 1 past that)
//      over strings of 15, 50 and 4096 bytes starting on a word and one
//      past it (strlen.s1, memchr.s1), against a load a word, 4 bytes a
//      cycle.
//      The transport's copy table is letter u's.
//   p  print(serial, ...) of 1, 16, 256 and 4096 bytes - prefixes of one
//      static 4096-byte string, 62 characters and a CRLF in every 64 so the
//      capture stays legible - then a spin on Serial::tx_idle(), the
//      transport's own verb for "the ring is empty and the shifter has sent
//      the last stop bit" (UARTFR.BUSY clear). Counters before the print and
//      after the drain. THE WIRE is 115200 baud over the ten bits of an 8N1
//      frame: 11520 B/s. busy is wall (print spins on a full ring, the drain
//      spins on the flag); irq and isr are the transport's SHAPE
//      (pl011/uart.hpp: from an idle transmitter the first FIFO-depth bytes
//      go straight into the FIFO, then one handler per refill as the FIFO
//      falls through its level; a byte the full ring refuses writes
//      nothing) plus the ticks that landed in the print, so a plain line
//      under each splits them: the console's vector, and the tick's.
//   t  the tick's floor: one second of Idle::idle() turns with nothing to
//      do, counters before and after: wall = the second, irq = the ticks,
//      isr = the tick handler's cycles, busy = the floor.
//   d  THE DMA (rp2350/dma.hpp, datasheet 12.6), four operations:
//        copy   DmaCopyEngine moving 16, 256 and 4096 bytes as WORDS between
//               the two static buffers, polled: wall = the start to BUSY
//               falling, busy = wall, each the best of 8. THE WIRE is the
//               controller's own rate, one read and one write of up to 32
//               bits every clock (12.6's opening): 4 bytes a cycle, 600 MB/s.
//               A plain line beside each: the fixed cost, wall less one
//               cycle a word.
//        fill   the same sizes written from one word cell: the same wire.
//        paced  256 words from a table into ONE CELL, one a microsecond, the
//               request a DMA pacing timer's (DmaTimer<0>, X 1 / Y 150 of
//               clk_sys), the block's completion on line 0 - the core idles
//               through it, so busy is what the block cost the CPU and irq
//               the interrupts it took; the second of two runs, the first
//               running the handler and the idle path cold. THE WIRE is the pace, 4 MB/s. Then
//               the same block again with the core STAMPING THE RULER at
//               every step of the channel's count - a polled loop of a few
//               cycles a turn, which bounds the resolution - and the plain
//               line gives the 255 intervals against the 150-cycle pace:
//               the mean, how many lie within one polling turn of it, and
//               the extremes.
//        spi.dma  SPI0 as a host on its two engines (DmaTxEngine<4,
//               uint16_t>, DmaRxEngine<5, uint16_t>), 16 and 256 frames of
//               8 and of 16 bits at clk_peri / 2 (75 MHz) and clk_peri / 8
//               (18.75 MHz), on the loop-back host's pads the pair plan
//               leaves it (rp2350_pair.hpp: GP18/GP19/GP16 with GP17 as
//               the select on the WeAct RP2350B, GP18/GP19 with no
//               receive pad and GP26 as the select on the WeAct RP2350A)
//               and NOTHING ON THE WIRE: MISO floats and the time is the wire's
//               and the engines', the data unjudged (the suite's loop-back
//               judges it, test_rp2350_spi letter d). Wall = start() to the
//               completion on line 0, the core idling between, the best of
//               five after one thrown away (which runs cold out of the flash
//               and applies the new rate to the block). THE WIRE is
//               the SCK rate over eight bits a byte. The plain line beside
//               each gives the transaction's fixed cost - wall less the
//               wire's own cycles - which is the number this round is
//               judged by; another, per rate and width, the cycles a byte
//               by the difference of the two sizes. Then the same
//               transactions on the PL022's loop-back (LBM), plain lines
//               only, the cycles a byte beside the wire's: the instrument the
//               SPI suite's letter d judges the data on. And 256 bytes at
//               each rate with the core AWAKE while the engines run -
//               spinning on the RAM flag the handler sets, then spinning on
//               the ruler, a register behind the APB bridge the engines'
//               accesses to SSPDR cross too - beside the same block with the
//               core asleep.
//   e  THE SPI HOST ABOVE THE WIRE (brio/pl022/spi.hpp over SPI0 on the same
//      pads and select, GP22 the D/C line, MISO floating as in d):
//      what the host's own code costs around and between the frames, on a
//      host WITHOUT engines so the polled loop is what runs.
//        spi.poll  a polled WRITE (no in buffer: a display's pixel path) of
//               16 and 256 frames at clk_peri / 2 (75 MHz), / 4 (37.5 MHz)
//               and / 16 (9.375 MHz), IN MODE 0 AND IN MODE 3 - the mode is an axis because
//               the block itself keeps 1.5 SCK periods between the frames of
//               a continuous transfer with SPH = 0 and none with SPH = 1
//               (12.3.4.10, and letter d's measurement), so mode 3 is where
//               the loop's own pace shows against the nominal wire. Wall =
//               start() to its return, busy = wall. The plain line beside
//               each pair: the cycles a frame by the difference of the two
//               sizes, against the wire's and the wire's with the gap.
//        spi.poll.rx  the same requests as a RECEIVE (the in buffer set),
//               the host's other polled shape.
//        spi.poll16, spi.poll16.rx  both shapes in 16-bit frames.
//        spi.frame  the polled loops' frame against the wire at every named
//               divisor, 8 and 16 bits, modes 0 and 1, both shapes, under the
//               mask, measured first and printed after (rp2040/src/apps/
//               rp_spi_frame.hpp, which says how).
//               Then THE RECEIVE SHAPE'S PROOF: 100 receive requests of 256
//               frames on the loop-back at each rate with the tick's handler
//               stretched to 1500 cycles - past eight frame times at both
//               rates - each judged exact and the overrun flag read after
//               each: the frames in flight never exceed the receive FIFO's
//               depth, so a handler that holds the loop off cannot overrun
//               it.
//      The block's RECEIVE OVERRUN flag (SSPRIS.RORRIS) is read after every
//      run of every op - an overrun would be more frames in flight than the
//      receive FIFO holds; the write shape raises it by design and clears
//      it at its tail, so a RAISED here is a defect of the host.
//        spi.req  THE PRICE OF A DCS COMMAND: a polled request of a command
//               byte and 0, 2 and 15 data bytes (1, 3 and 16 bytes on the
//               wire), D/C low for the command and high for the data,
//               nothing read back, at 9.375 MHz: wall less the wire's
//               cycles is the host's fixed cost per request. Then the same three requests on letter d's
//               ENGINED host, plain lines: what a short polled request costs
//               on a host whose engines exist for the long ones.
//        spi.cold  THE SAME THREE-BYTE REQUEST WITH ITS CODE COLD: the
//               host's very first request after init() - as a program
//               meets it - and then the request with EVERY LINE of the XIP
//               cache invalidated first (Xip::invalidate_all(): the
//               repeatable reading, and the worst a program meets after a
//               phase that walked the flash), each with its warm repeat
//               right behind it and the cache's misses beside each (Xip's
//               two counters around the start). The bench line is the
//               invalidated one; the plain lines carry all four. Run FIRST
//               in the letter, before any other transaction of the host, so
//               that the first request is the first.
//      Each the best of five after one thrown away (cold out of the flash),
//      spi.cold apart - there the one run IS the measurement.
//      THE WIRE is the SCK rate over eight bits a byte, as in d.
//   u  THE SERIAL TRANSPORT ON A LOOP OF ITS OWN (pl011/uart.hpp's
//      Pl011Transport): UART1 on GP4/GP5 under UARTCR.LBE (GP4 a link
//      wire to the desk partner, whose rail the letter reads first:
//      rp2350/src/apps/pair_power.hpp), its vector
//      metered apart (`loop_meter`), DMA channels 2 and 3 for its
//      engines. uart.tx: 256 and 4096 bytes through write_bulk() at
//      115200, 1 Mbaud and UARTCLK / 16, the receiver's two interrupts
//      masked through the resource, through the interrupt transmitter
//      and the transmit engine, to the last stop bit (BUSY falling);
//      busy is the transport's share, the thread's wait being a spin.
//      uart.rx: bursts of 16 and 256, the transmitter on its engine so
//      UART1's vector is the receiver's, through the interrupt receiver
//      and the receive engine (harvest() publishing the engine's run as
//      the ring is read). uart.edge: a burst of 17 with the consumer
//      draining on every edge, the last edge against BUSY falling,
//      signed; the engine's edge is harvest() asked from the tick, its
//      owner's poll. Then the receive time-out probed under the engine
//      (UARTRIS read raw after ten frames of silence), and the copy into
//      the ring: write_bulk's byte loop against the runtime's memcpy.
//   i  THE I2C HOST ABOVE THE WIRE (dw_apb_i2c/i2c.hpp over rp2350/i2c.hpp)
//      against THE DESK PARTNER: I2C0 on the pair plan's pads (GP16 SDA /
//      GP17 SCL on the A, GP36 / GP37 on the B), the pair's I2C wires to
//      the WeAct RP2040, which runs `twi_peer` and is commanded over
//      the same bus (avrxt/src/apps/twi_link.hpp): one `serve` a speed at
//      twilink's dut_addr (0x2C), every read answered with one fixed byte
//      given a FIFO ahead, so the far end's own pace is the wire's and
//      nothing of it runs on this core. The letter runs BY NAME ONLY,
//      outside z: it needs the partner on twi_peer, and without it says
//      so and fails. 0x43 is nobody. At 100 kHz, 400 kHz and 1 MHz:
//      i2c.write of 1, 2, 16 and 255 bytes, i2c.read of the same, i2c.wr
//      (one byte written, a repeated START, 1, 2 and 16 read), i2c.probe
//      (an ACK - a one-byte read on this block) and i2c.probe.nack,
//      i2c.write.readdr (a one-byte write right after a probe of 0x43, so
//      its start() finds another address in the block), then on the
//      engined host (DmaTxEngine<6, uint16_t>, DmaRxEngine<7>), every
//      Request naming `dma`, i2c.read.dma of 1, 2, 16 and 255 and
//      i2c.wr.dma of 1 + 16 and i2c.write.dma of 3, 16 and 255; then
//      i2c.cost, the same read and write on the engined
//      host under `interrupt` and under `dma` at 1, 2, 3, 4, 8, 9, 12, 16,
//      64 and 255 bytes read, and at 1, 2, 3, 4, 8, 12 to 17, 32, 64 and 255
//      written, the core cycles of each (start() and the two vectors),
//      and i2c.engines, the fit: E, F, b and the first length at which
//      `dma` costs the core less (i2c_cost_of_engines()). Each the best
//      of five after one thrown away, every run judged: its status, and
//      every byte read the serve's fixed byte. Under each line: fixed =
//      wall less the wire's time, start = the thread inside start() (a
//      vector landing inside it excluded: the meters count it), the
//      XIP cache's misses over the tenure and the longest host entry.
//      Where the host's code and its vector run is the image's (the
//      placement, below): a warm line reads the code, and letter c's cold
//      one what the XIP cache's fill adds to it.
//      THE WIRE is the tenure's own time on the bus at the MEASURED SCL
//      period (the 255- and the 16-byte writes' walls apart, over the
//      9 x 239 periods between them), in tenths of a period: nine a byte
//      with its acknowledge, the address one of them; 1.4 for the START's
//      hold and the STOP together and 1.4 for a repeated START (12.2.14's
//      counts: tHD;STA and tSU;STO are high counts, a STOP or a repeated
//      START also takes a low); 9.4 for a refused address, whose abort is
//      raised at the NACK. The sum was measured on the RP2040's same block
//      (a START_DET and a STOP_DET on the ruler, a one-byte write 19.4
//      periods at the three speeds). x is wall over that time and wall
//      less it is the tenure's fixed cost.
//   c  COLD (not in z): a switch, toggled - every timed run of letters d,
//      e, u and i then begins with every line of the XIP cache dropped,
//      so their lines read the paths cold; the default reads them warm.
//
// THE INSTRUMENT'S COST, and how a reader takes it out. Every number is RAW.
//  - A Stopwatch frames an operation between two ruler reads, inline, so
//    `wall` holds one read's latency beside the operation: subtract the
//    `ruler` figure.
//  - A stamp pair stretches the handler it sits in by the `stamp` figure:
//    `busy` holds that once per `irq`.
//  - The meter's own reading of an empty body (the plain line under `stamp`)
//    is what `isr` holds per `irq` beyond the bodies: isr - irq x that
//    figure is the bodies alone.
//  - `window`'s busy minus its isr is one idle turn's own cost - the loop's
//    check (a Stopwatch read here), the mask, the window's two stamps, the
//    sleep's entry and exit and the way into and out of the tick's handler -
//    which the tick's floor in `t` pays once a tick.
//
// The bench lines of a run carry the board's numbers and nothing else: the
// core, the clock, the ruler and the console's rate are one line printed by
// the banner and again at the head of letter r, so a capture of `z` has it.
//
// build: boards = weact2350b,weact2350b-rv,weact2350a,weact2350a-rv
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstring>
#include <string_view>
#include <type_traits>

#include "rp2350/clock.hpp"
#include "rp2350/core.hpp"
#include "rp2350/delay.hpp"
#include "rp2350/dma.hpp"
#include "rp2350/flash.hpp"
#include "rp2350/i2c.hpp"
#include "rp2350/mtime.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/platform.hpp"
#include "rp2350/spi.hpp"
#include "rp2350/ticker.hpp"
#include "rp2350/timer.hpp"
#include "rp2350/uart.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: letter i commands the partner's
// twi_peer through it.
#include "../../../avrxt/src/apps/twi_link.hpp"

#include "pair_power.hpp"
#include "rp2350_pair.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;
constexpr SysClock clock;
using P = brio::Rp2350Platform<>;

/// THE RULER (the file header): TIMER1 counting clk_sys. always_inline
/// because it is the stamps' one read: a call here would be inside every
/// measurement it takes.
///
/// AND A COMPILER BARRIER ON EITHER SIDE OF THE READ. The read is volatile,
/// which orders it against other volatile accesses and nothing else, so the
/// compiler is free to schedule a handler body's plain loads and stores
/// across a stamp - and does: without the fences the release image computes
/// the tick handler's counter increment ABOVE enter()'s read. The fences
/// emit no instruction; they make a read of the ruler a point the
/// program's memory accesses cannot cross.
struct Ruler {
    using Counter = brio::Timer<1>;
    [[gnu::always_inline]] static uint32_t now() {
        std::atomic_signal_fence(std::memory_order_seq_cst);
        const uint32_t t = Counter::now_low();
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return t;
    }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(brio::CycleRuler<Ruler>);

using Idle = brio::BenchIdle<P, Ruler>;
static_assert(brio::Platform<Idle>);

namespace {

using namespace brio;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;   // rings 64/256 (defaults)
constexpr Serial serial;

constexpr uint32_t console_baud = 115200;
constexpr uint32_t frame_bits = 10;     // 8N1: start, eight data, stop

// ---- the placement ------------------------------------------------------------

// WHERE THE MEASURED PATHS RUN FROM (docs/rp2350/platform.md, "A handler in
// SRAM"). This file defines neither switch, so every line reads the default
// image: every driver InFlash, every vector in the flash. BENCH_HOT_IN_RAM
// gives the drivers of letters d, e, u and i util/placement.hpp's InRam (one
// instance a hot path in `.fast_text.brio`); BENCH_VECTORS_IN_SRAM puts the
// four vectors those letters bind - UART1's, DMA_IRQ_0's, I2C0's, SPI0's -
// in `.fast_text`, flattened, so a body inline in them (InFlash's) runs from
// SRAM with no call; on Hazard3 the crt's dispatch in front of them stays in
// the flash. bench_rp2350_ram.cpp defines both; each alone is a define away.
// The console (UART0) and the tick stay as they are in every image.
#if !defined(BENCH_IMAGE)
#define BENCH_IMAGE "bench_rp2350"
#endif
constexpr const char* bench_image = BENCH_IMAGE;
#if defined(BENCH_HOT_IN_RAM)
using HotPath = InRam;
#else
using HotPath = InFlash;
#endif
#if defined(BENCH_VECTORS_IN_SRAM)
#define BENCH_VECTOR [[gnu::section(".fast_text"), gnu::flatten]]
constexpr bool vectors_in_sram = true;
#else
#define BENCH_VECTOR
constexpr bool vectors_in_sram = false;
#endif

/// LETTER c's switch: when set, every timed run of letters d, e, u and i
/// begins with every line of the XIP cache invalidated
/// (Xip::invalidate_all()), so a line reads the path COLD - what a
/// program meets after init() or once other code has evicted it - where
/// the default reads it warm (every op of those letters throws a run
/// away first, or takes the best of several).
bool xip_cold = false;
[[gnu::always_inline]] inline void cold_point() {
    if (xip_cold) {
        Xip::invalidate_all();
    }
}

TestBench<Serial, 9> bench;

// One meter per bound vector (the file header).
IsrMeter<Ruler, Idle> uart_meter;
IsrMeter<Ruler, Idle> tick_meter;
IsrMeter<Ruler, Idle> dma_meter;
IsrMeter<Ruler, Idle> spi_meter;
IsrMeter<Ruler, Idle> loop_meter;   // letter u: UART1's vector

// A meter no vector carries: letter r's stamp pair is measured on it, so
// the two above count interrupts and nothing else.
IsrMeter<Ruler, Idle> stamp_probe;

/// What every number of a run is relative to: the core, the clock, the
/// ruler as it stands (SOURCE read back) and the console's rate. Printed by
/// the banner and again at the head of letter r, so that a capture of `z`
/// carries it.
void identity() {
    print(serial, "  on ", core_kind == CoreKind::hazard3 ? "Hazard3" : "Cortex-M33",
          ": clk_sys ", SysClock::hz, " Hz, ruler TIMER1 counting ",
          Ruler::Counter::source() == TimerSource::sysclk ? "clk_sys" : "THE TICK (SOURCE lost)",
          " at ", Ruler::hz(), " Hz, console UART0 ", console_baud, " 8N1", crlf);
}

/// The counters at one instant. Each is a word this core moves in one
/// access, but the tick runs on through every letter, so the set is read
/// under the mask: a handler that lands between two of the reads would
/// leave a snapshot whose count and cycles belong to different instants.
/// Outside every measured span.
BenchCounters counters() {
    P::CriticalSection masked;
    return bench_counters<Idle>(uart_meter, tick_meter, dma_meter, spi_meter, loop_meter);
}

/// Let the console fall silent before a measurement, so its interrupts are
/// not inside what is measured: util/test_wait.hpp's console_drain() over
/// tx_idle(), which answers for the ring and for the last frame's stop bit
/// (UARTFR.BUSY). Bounded on the ruler at a tenth of a second, the full
/// 256-byte ring at the wire being 22 ms; false = it gave up. The bench
/// lines' runs drop the answer (a wedged console only lengthens the run
/// after it, and the line prints what it measured); letter r's verdicts and
/// letter p's line act on it.
[[nodiscard]] bool console_drain() { return brio::console_drain<Ruler, Serial>(100'000u); }

/// One idle turn the way the kernel's loop takes it: masked, then idle(),
/// which sleeps and unmasks.
void idle_turn() {
    disable_interrupts();
    Idle::idle();
}

/// A sample with every field divided by `turns`, rounded to the nearest.
BenchSample per_turn(const BenchSample& s, uint32_t turns) {
    if (turns == 0u) {
        return s;
    }
    const auto div = [turns](uint32_t v) { return (v + turns / 2u) / turns; };
    return {div(s.wall), div(s.busy), div(s.irq), div(s.isr)};
}

// =============================================================================
// r - the ruler's self-check and the instrument's cost
// =============================================================================
constexpr uint32_t delay_request_us = 999;   // delay_us_cap - 1 (the file header)
constexpr uint32_t instrument_reps = 1000;

void tr_ruler() {
    identity();

    const bool quiet = console_drain();
    Stopwatch<Ruler> sw;
    sw.start();
    const bool served = delay_us(clock, delay_request_us);
    const uint32_t took = sw.elapsed();
    const uint32_t floor_cycles =
        static_cast<uint32_t>(static_cast<uint64_t>(Ruler::hz()) * delay_request_us / 1'000'000u);
    print(serial, "  delay_us(clock, ", delay_request_us, ") = ", took, " ruler cycles; ",
          delay_request_us, " us of clk_sys is ", floor_cycles, crlf);
    if (quiet) {
        bench.verdict("delay_us(clock, 999) is served and lasts AT LEAST 999 us of the ruler's "
                      "clk_sys cycles - the platform timer on the crystal against TIMER1 on the "
                      "PLL",
                      served && took >= floor_cycles);
        bench.verdict("and under 5 per cent more: the delay's documented price is one "
                      "microsecond late (rp2350/delay.hpp)",
                      took < floor_cycles + floor_cycles / 20u);
    } else {
        bench.skip("the console did not drain: the timed wait would carry its interrupt");
    }

    // ruler: pairs of back-to-back reads, the mean difference of a pair.
    uint32_t pair_sum = 0;
    {
        P::CriticalSection masked;
        for (uint32_t i = 0; i < instrument_reps; ++i) {
            const uint32_t a = Ruler::now();
            const uint32_t b = Ruler::now();
            pair_sum += b - a;
        }
    }
    print(serial, "  ruler: ", instrument_reps, " pairs of reads, ", pair_sum,
          " cycles between the two reads in all", crlf);
    const uint32_t read_cycles = (pair_sum + instrument_reps / 2u) / instrument_reps;
    bench_line(serial, "ruler", 0, {read_cycles, read_cycles, 0, 0}, Ruler::hz(), 0);

    // stamp: pairs on a meter no vector carries - a loop with one pair a
    // turn and the same loop with two, whose difference is 1000 pairs and
    // no loop. The fence makes the compiler load and store the meter's
    // fields every pair, as a handler that runs once does.
    uint32_t one_a_turn = 0;
    uint32_t two_a_turn = 0;
    const uint32_t probe_before = stamp_probe.cycles();
    {
        P::CriticalSection masked;
        Stopwatch<Ruler> loop;
        loop.start();
        for (uint32_t i = 0; i < instrument_reps; ++i) {
            stamp_probe.enter();
            stamp_probe.leave();
            std::atomic_signal_fence(std::memory_order_seq_cst);
        }
        one_a_turn = loop.elapsed();
        loop.start();
        for (uint32_t i = 0; i < instrument_reps; ++i) {
            stamp_probe.enter();
            stamp_probe.leave();
            std::atomic_signal_fence(std::memory_order_seq_cst);
            stamp_probe.enter();
            stamp_probe.leave();
            std::atomic_signal_fence(std::memory_order_seq_cst);
        }
        two_a_turn = loop.elapsed();
    }
    constexpr uint32_t probe_pairs = 3u * instrument_reps;
    const uint32_t probe_reading = stamp_probe.cycles() - probe_before;
    const uint32_t pair_cycles =
        two_a_turn > one_a_turn
            ? (two_a_turn - one_a_turn + instrument_reps / 2u) / instrument_reps
            : 0u;
    print(serial, "  stamp: ", instrument_reps, " turns of one pair in ", one_a_turn,
          " cycles, of two pairs in ", two_a_turn, "; the meter's own reading of an empty body ",
          probe_reading, " over ", probe_pairs, " pairs = ",
          (probe_reading + probe_pairs / 2u) / probe_pairs, " a pair", crlf);
    bench_line(serial, "stamp", 0, {pair_cycles, pair_cycles, 0, 0}, Ruler::hz(), 0);

    // window: 100 ms of idle turns, per turn. It holds the tick handler.
    (void)console_drain();
    const BenchCounters before = counters();
    const uint32_t turns0 = Idle::idle_turns();
    Stopwatch<Ruler> span;
    span.start();
    while (span.elapsed() < Ruler::hz() / 10u) {
        idle_turn();
    }
    const uint32_t wall = span.elapsed();
    const BenchCounters after = counters();
    const uint32_t turns = Idle::idle_turns() - turns0;
    const BenchSample total = bench_sample(wall, before, after);
    print(serial, "  window: 100 ms = ", turns, " turns, wall ", total.wall, " busy ", total.busy,
          " irq ", total.irq, " isr ", total.isr, " (the tick handler is inside every turn)",
          crlf);
    bench_line(serial, "window", 0, per_turn(total, turns), Ruler::hz(), 0);
    bench.verdict("ran", true);
}

// =============================================================================
// m - the runtime's memcpy and memset against the load/store floor
// =============================================================================
constexpr uint32_t sizes[] = {1, 16, 256, 4096};
constexpr uint32_t copy_bytes_per_cycle = 2;   // a word read and a word write per word
constexpr uint32_t fill_bytes_per_cycle = 4;   // a word write per word

alignas(4) uint8_t source_buffer[4096 + 4];
alignas(4) uint8_t destination_buffer[4096 + 4];

// Called through volatile copies, so that the runtime's own symbols run
// (the file header).
void* (*volatile copy_fn)(void*, const void*, std::size_t) = &::memcpy;
void* (*volatile fill_fn)(void*, int, std::size_t) = &::memset;

template <typename Op>
BenchSample best_of_8(Op op) {
    BenchSample best{};
    for (uint8_t run = 0; run < 8u; ++run) {
        const BenchCounters before = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        op();
        const uint32_t wall = sw.elapsed();
        const BenchCounters after = counters();
        const BenchSample s = bench_sample(wall, before, after);
        if (run == 0u || s.wall < best.wall) {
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

/// One copy of `n` bytes from source_buffer + so to destination_buffer + dof.
BenchSample copy_at(uint32_t n, uint32_t dof, uint32_t so) {
    return best_of_8([n, dof, so] {
        uint8_t* d = destination_buffer + dof;
        const uint8_t* s = source_buffer + so;
        uint32_t len = n;
        __asm__ volatile("" : "+r"(len), "+r"(d), "+r"(s));   // a run-time call, never a builtin's expansion
        (void)memcpy(d, s, len);
    });
}

/// The copy at 60 bytes and across the three alignments, at every size
/// and at 60.
void copy_alignment_lines() {
    bench_line(serial, "memcpy", line_run_bytes, copy_at(line_run_bytes, 0, 0), Ruler::hz(), copy_bytes_per_cycle * Ruler::hz());
    (void)console_drain();
    for (const CopyAlignment& a : copy_alignments) {
        for (const uint32_t n : sizes) {
            bench_line(serial, a.op, n, copy_at(n, a.dst, a.src), Ruler::hz(), copy_bytes_per_cycle * Ruler::hz());
            (void)console_drain();
        }
        bench_line(serial, a.op, line_run_bytes, copy_at(line_run_bytes, a.dst, a.src), Ruler::hz(), copy_bytes_per_cycle * Ruler::hz());
        (void)console_drain();
    }
}

/// strlen and memchr over a string of n bytes starting `off` past a word:
/// bytes above 0x7F and a NUL at n. memchr is asked for the NUL within 64
/// bytes, as print() asks it, or within n + 1 past that.
void scan_lines(uint32_t off, const char* strlen_op, const char* memchr_op) {
    const uint32_t scan_wire = 4u * Ruler::hz();   // a load a word: 4 bytes a cycle
    for (const uint32_t n : scan_sizes) {
        for (uint32_t i = 0; i < n; ++i) {
            source_buffer[off + i] = static_cast<uint8_t>(0x80u | (i * 7u + 1u));
        }
        source_buffer[off + n] = 0u;
        const BenchSample a = best_of_8([off] {
            const char* p = reinterpret_cast<const char*>(source_buffer + off);
            __asm__ volatile("" : "+r"(p));
            scan_sink = strlen(p);
        });
        bench_line(serial, strlen_op, n, a, Ruler::hz(), scan_wire);
        (void)console_drain();
        const uint32_t bound = n < 64u ? 64u : n + 1u;
        const BenchSample b = best_of_8([off, bound] {
            const void* p = source_buffer + off;
            uint32_t len = bound;
            __asm__ volatile("" : "+r"(p), "+r"(len));
            scan_sink = reinterpret_cast<size_t>(memchr(p, 0, len));
        });
        bench_line(serial, memchr_op, n, b, Ruler::hz(), scan_wire);
        (void)console_drain();
    }
}

void tm_memory() {
    for (uint32_t i = 0; i < sizeof(source_buffer); ++i) {
        source_buffer[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    (void)console_drain();
    for (const uint32_t n : sizes) {
        const BenchSample s = best_of_8([n] { (void)copy_fn(destination_buffer, source_buffer, n); });
        bench_line(serial, "memcpy", n, s, Ruler::hz(), copy_bytes_per_cycle * Ruler::hz());
        (void)console_drain();
    }
    for (const uint32_t n : sizes) {
        const BenchSample s = best_of_8([n] { (void)fill_fn(destination_buffer, 0x5A, n); });
        bench_line(serial, "memset", n, s, Ruler::hz(), fill_bytes_per_cycle * Ruler::hz());
        (void)console_drain();
    }
    copy_alignment_lines();
    scan_lines(0, "strlen", "memchr");
    scan_lines(1, "strlen.s1", "memchr.s1");
    bench.verdict("ran", true);
}

// =============================================================================
// p - the console's per-byte path at its rate
// =============================================================================
constexpr std::array<char, 4096> make_payload() {
    constexpr char glyphs[] = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    std::array<char, 4096> text{};
    for (uint32_t i = 0; i < text.size(); ++i) {
        const uint32_t column = i % 64u;
        text[i] = column == 62u ? '\r' : column == 63u ? '\n' : glyphs[column];
    }
    return text;
}
constexpr std::array<char, 4096> payload = make_payload();

/// The counters with the console's own meter beside them, read at one
/// instant: a print lasts long enough for the tick to land in it, and the
/// line's irq and isr sum both vectors.
struct PrintCounters {
    BenchCounters all;
    uint32_t uart_irq;
    uint32_t uart_isr;
};
PrintCounters print_counters() {
    P::CriticalSection masked;
    return {bench_counters<Idle>(uart_meter, tick_meter, dma_meter, spi_meter), uart_meter.count(),
            uart_meter.cycles()};
}

void tp_print() {
    for (const uint32_t n : sizes) {
        (void)console_drain();
        const PrintCounters before = print_counters();
        Stopwatch<Ruler> sw;
        sw.start();
        print(serial, std::string_view{payload.data(), n});
        // The wire's end, bounded: 4096 bytes are 356 ms at 115200, and the
        // budget a second. The drain's poll turn - tx_idle() and the
        // ruler's one load - stands where the bare tx_idle() loop stood, so
        // the end is seen at most one such turn late.
        const bool drained = brio::console_drain<Ruler, Serial>(1'000'000u);
        const uint32_t wall = sw.elapsed();
        const PrintCounters after = print_counters();
        const BenchSample s = bench_sample(wall, before.all, after.all);
        const uint32_t uart_irq = after.uart_irq - before.uart_irq;
        const uint32_t uart_isr = after.uart_isr - before.uart_isr;
        print(serial, crlf);
        bench_line(serial, "print", n, s, Ruler::hz(), console_baud / frame_bits);
        print(serial, "  of which the console's vector irq ", uart_irq, " isr ", uart_isr,
              ", the tick's irq ", s.irq - uart_irq, " isr ", s.isr - uart_isr, crlf);
        if (!drained) {
            print(serial, "  (the drain gave up: the line above is not a measurement)", crlf);
        }
    }
    bench.verdict("ran", true);
}

// =============================================================================
// t - the tick's floor
// =============================================================================
void tt_tick() {
    (void)console_drain();
    const BenchCounters before = counters();
    Stopwatch<Ruler> sw;
    sw.start();
    while (sw.elapsed() < Ruler::hz()) {
        idle_turn();
    }
    const uint32_t wall = sw.elapsed();
    const BenchCounters after = counters();
    bench_line(serial, "tick", 0, bench_sample(wall, before, after), Ruler::hz(), 0);
    bench.verdict("ran", true);
}

// =============================================================================
// d - the DMA: copy and fill, a paced block, the SPI engines
// =============================================================================
using Copy = DmaCopyEngine<8>;
using Paced = DmaTxEngine<9, uint32_t>;
// The channel's owner, pacing timer 0: the DREQ is handed at arm(), so the
// bench makes the claim (docs/design/dma.md, "The ownership rule").
static_assert(dma_claim<DmaSlotId<0, 9>, DmaOwner<DmaPeriph::tim, 0, DmaSignal::update>>);
using Pace = DmaTimer<0>;
constexpr uint32_t dma_bytes_per_cycle = 4;   // one 32-bit read and write a clock (12.6)
constexpr uint32_t paced_words = 256;
constexpr uint16_t pace_cycles = 150;         // Y / X: one request a microsecond at 150 MHz

constexpr SpiPins spi_pins = rp2350pair::loop_host_pins;
using Spi = SpiHost<0, spi_pins, DmaTxEngine<4, uint16_t>, DmaRxEngine<5, uint16_t>, HotPath>;
using SpiSelect = Pin<rp2350pair::loop_select>;

alignas(4) uint32_t paced_table[paced_words];
volatile uint32_t paced_cell = 0;
uint32_t pace_stamps[paced_words];
volatile bool paced_done = false;
volatile bool spi_done = false;
volatile bool spi_live = false;
volatile uint32_t spi_irq_at = 0;   // the ruler at the DMA line's entry, a transaction's completion

/// What letter d's one verdict judges: every block started and ended, and
/// its bytes exact (a give-up or a mismatch below clears it).
bool d_clean = true;

/// A copy or a fill and its wait on BUSY, timed: the best of 8. A refused
/// start or a block that did not end clears d_clean.
///
/// THE WAIT IS A TURN COUNT, not util/test_wait.hpp's wait_until(): its
/// poll turn is inside the wall the copy's fixed cost is read from (52
/// cycles for 16 bytes), and a ruler read in every turn - a load through
/// the APB bridge, three cycles at least, and its compare - would move
/// that figure by a third. The count adds one decrement and its branch to
/// the bare BUSY poll; 2^20 turns are milliseconds, the longest block (4096
/// bytes, a word a cycle) 7 us.
template <typename Op>
BenchSample best_dma_of_8(Op op) {
    bool ok = true;
    const BenchSample best = best_of_8([&op, &ok] {
        const bool started = op();
        uint32_t turns = uint32_t{1} << 20;
        while (Copy::busy() && --turns != 0u) {
        }
        ok = ok & started & (turns != 0u);   // no branch inside the wall
    });
    d_clean = d_clean && ok;
    return best;
}

void dma_memory() {
    Copy::arm(DmaReport::errors);   // polled: the channel on no line
    auto* const to = reinterpret_cast<uint32_t*>(destination_buffer);
    const auto* const from = reinterpret_cast<const uint32_t*>(source_buffer);
    static uint32_t cell = 0x5A5A5A5Au;   // in SRAM: a const one would be read through the XIP cache
    for (uint32_t i = 0; i < sizeof(source_buffer); ++i) {
        source_buffer[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    (void)console_drain();
    for (const uint32_t n : {16u, 256u, 4096u}) {
        const BenchSample s = best_dma_of_8([=] { return Copy::copy(to, from, n / 4u); });
        const bool exact = std::memcmp(destination_buffer, source_buffer, n) == 0;
        bench_line(serial, "copy", n, s, Ruler::hz(), dma_bytes_per_cycle * Ruler::hz());
        d_clean = d_clean && exact;
        print(serial, "  copy ", n, ": fixed cost ", s.wall - n / 4u, " cycles over one a word, ",
              exact ? "exact" : "WRONG", crlf);
        (void)console_drain();
    }
    for (const uint32_t n : {16u, 256u, 4096u}) {
        const BenchSample s = best_dma_of_8([=] { return Copy::fill(to, &cell, n / 4u); });
        bool exact = true;
        for (uint32_t i = 0; i < n / 4u; ++i) {
            exact = exact && to[i] == cell;
        }
        bench_line(serial, "fill", n, s, Ruler::hz(), dma_bytes_per_cycle * Ruler::hz());
        d_clean = d_clean && exact;
        print(serial, "  fill ", n, ": fixed cost ", s.wall - n / 4u, " cycles over one a word, ",
              exact ? "exact" : "WRONG", crlf);
        (void)console_drain();
    }
    Copy::stop();
}

void dma_paced() {
    for (uint32_t i = 0; i < paced_words; ++i) {
        paced_table[i] = i * 0x01010101u;
    }
    Pace::set(1, pace_cycles);
    Paced::arm(&paced_cell, Pace::dreq());   // a completion on line 0
    // Twice, the first thrown away: it runs the handler and the idle path
    // cold out of the flash.
    BenchSample paced{};
    uint32_t banked = 0;
    for (uint8_t run = 0; run < 2u; ++run) {
        (void)console_drain();
        paced_done = false;
        banked = DmaChannel<Paced::channel>::debug_credits();
        const BenchCounters before = counters();
        Stopwatch<Ruler> sw;
        sw.start();
        (void)Paced::start(paced_table, paced_words);
        while (!paced_done && sw.elapsed() < Ruler::hz() / 10u) {
            idle_turn();
        }
        const uint32_t wall = sw.elapsed();
        const BenchCounters after = counters();
        paced = bench_sample(wall, before, after);
        d_clean = d_clean && paced_done;   // the loop above gives up after 100 ms
    }
    d_clean = d_clean && paced_cell == paced_table[paced_words - 1u];
    bench_line(serial, "paced", paced_words * 4u, paced, Ruler::hz(),
               4u * (Ruler::hz() / pace_cycles));
    print(serial, "  paced: the cell holds ", hex(paced_cell), " (the table's last word ",
          hex(paced_table[paced_words - 1u]), "); the channel held ", banked,
          " request credits from the timer when the block started", crlf);

    // The jitter: the same block, the core stamping the ruler each time
    // the channel's count steps.
    (void)console_drain();
    Paced::arm(&paced_cell, Pace::dreq(), false, DmaReport::errors);
    uint32_t turns = 0;
    uint32_t start_at = 0;
    uint32_t banked_now = 0;
    {
        P::CriticalSection masked;
        uint32_t seen = paced_words;
        uint32_t k = 0;
        banked_now = DmaChannel<Paced::channel>::debug_credits();
        const uint32_t t0 = Ruler::now();
        start_at = t0;
        (void)Paced::start(paced_table, paced_words);
        while (k < paced_words && Ruler::now() - t0 < Ruler::hz() / 10u) {
            const uint32_t left = DmaChannel<Paced::channel>::count();
            const uint32_t now = Ruler::now();
            ++turns;
            while (seen > left && k < paced_words) {
                pace_stamps[k++] = now;
                --seen;
            }
        }
        (void)Paced::complete();
        d_clean = d_clean && k == paced_words;   // the loop above gives up after 100 ms
    }
    const uint32_t span = pace_stamps[paced_words - 1u] - pace_stamps[0];
    const uint32_t turn = span / (turns != 0u ? turns : 1u);   // the instrument's resolution
    uint32_t lo = 0xFFFFFFFFu;
    uint32_t hi = 0;
    uint32_t inside = 0;
    for (uint32_t i = 1; i < paced_words; ++i) {
        const uint32_t d = pace_stamps[i] - pace_stamps[i - 1u];
        lo = d < lo ? d : lo;
        hi = d > hi ? d : hi;
        if (d + turn >= pace_cycles && d <= pace_cycles + turn) {
            ++inside;
        }
    }
    print(serial, "  paced, the pace against the ruler: ", span, " cycles over 255 steps = ",
          (span + 127u) / 255u, " a step (", pace_cycles, " asked); ", inside,
          " of the 255 intervals within one polling turn (", turn, " cycles) of it, the "
          "extremes ", lo, " and ", hi, "; ", banked_now, " credits banked at the start, the "
          "first step seen ", pace_stamps[0] - start_at, " cycles after it and the last ",
          pace_stamps[paced_words - 1u] - start_at, crlf);
    Pace::stop();
    Paced::stop();
}

/// A transaction's numbers, and where its wall went: start() returning,
/// and the completion's handler entered, both from the first stamp.
struct SpiRun {
    BenchSample sample;
    uint32_t launch;
    uint32_t to_irq;
};

/// How the core waits for a transaction's completion: asleep (the idle
/// turn, the default), spinning on the RAM flag the handler sets, or
/// spinning on a read of the ruler - a register behind the APB bridge, as
/// the SPI's own data register is.
enum class SpiWait : uint8_t { sleep, spin_ram, spin_apb };

/// One engined transaction of `frames` frames, timed start() to the
/// completion on line 0 with the core idling between.
SpiRun spi_once(uint16_t frames, SpiClock rate, SpiDataSize bits, SpiWait wait = SpiWait::sleep) {
    Spi::Request r{};
    r.engine = SpiEngine::dma;
    r.cs = SpiSelect::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    r.cmd_len = 0;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(source_buffer));
    r.rx = lend<Lease::reply>(destination_buffer);
    r.len = frames;
    r.clock = rate;
    r.mode = SpiMode::mode0;
    r.bits = bits;
    (void)console_drain();
    spi_done = false;
    spi_irq_at = 0;
    cold_point();
    const BenchCounters before = counters();
    const uint32_t t0 = Ruler::now();
    if (Spi::start(r)) {
        spi_done = true;
    }
    const uint32_t launched = Ruler::now();
    if (wait == SpiWait::spin_ram) {
        // A TURN COUNT, not util/test_wait.hpp's wait: this shape spins on
        // the RAM flag ALONE, the ruler's APB read being what the next
        // shape adds; the idle loop below bounds whatever is left.
        for (uint32_t spins = 1'000'000u; !spi_done && spins != 0u; --spins) {
        }
    } else if (wait == SpiWait::spin_apb) {
        while (!spi_done && Ruler::now() - t0 < Ruler::hz() / 10u) {
        }
    }
    while (!spi_done && Ruler::now() - t0 < Ruler::hz() / 10u) {
        idle_turn();
    }
    const uint32_t wall = Ruler::now() - t0;
    const BenchCounters after = counters();
    d_clean = d_clean && spi_done;   // the loops above give up after 100 ms
    return {bench_sample(wall, before, after), launched - t0, spi_irq_at - t0};
}

/// The best of five by wall, after one run thrown away: the first of a
/// configuration runs its code cold out of the flash and applies the new
/// rate or width to the block, which are the cache's cost and the
/// reconfiguration's, not the engines'.
uint32_t spi_cold_wall = 0;   // the very first transaction's wall: the code cold out of the flash

SpiRun spi_transaction(uint16_t frames, SpiClock rate, SpiDataSize bits) {
    const SpiRun thrown = spi_once(frames, rate, bits);
    if (spi_cold_wall == 0u) {
        spi_cold_wall = thrown.sample.wall;
    }
    SpiRun best{};
    for (uint8_t run = 0; run < 5u; ++run) {
        const SpiRun s = spi_once(frames, rate, bits);
        if (run == 0u || s.sample.wall < best.sample.wall) {
            best = s;
        }
    }
    return best;
}

void dma_spi() {
    (void)SpiSelect::output(true);
    (void)Spi::init(clock);
    spi_live = true;
    spi_cold_wall = 0;
    struct Rate { SpiClock clock; const char* name; };
    constexpr Rate rates[] = {{SpiClocks::div2, "75 MHz"}, {SpiClocks::div8, "18.75 MHz"}};
    for (const Rate& rate : rates) {
        const uint32_t sck = Spi::sck_hz(rate.clock);
        for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
            const uint32_t frame_bytes = bits == SpiDataSize::bits16 ? 2u : 1u;
            uint32_t walls[2] = {0, 0};
            uint8_t k = 0;
            for (const uint16_t frames : {static_cast<uint16_t>(16), static_cast<uint16_t>(256)}) {
                const SpiRun run = spi_transaction(frames, rate.clock, bits);
                const BenchSample& s = run.sample;
                const uint32_t n = frames * frame_bytes;
                const uint32_t wire_cycles =
                    static_cast<uint32_t>(static_cast<uint64_t>(n) * 8u * Ruler::hz() / sck);
                walls[k++] = s.wall;
                bench_line(serial, "spi.dma", n, s, Ruler::hz(), sck / 8u);
                const uint32_t fixed = s.wall > wire_cycles ? s.wall - wire_cycles : 0u;
                print(serial, "  spi.dma ", frames, " frames of ", spi_data_bits(bits), " bits at ",
                      rate.name, ": the wire ", wire_cycles, " cycles, the transaction's fixed "
                      "cost ", fixed, " cycles = ", fixed * 1000u / (Ruler::hz() / 1'000'000u),
                      " ns; start() returned at ", run.launch, ", the completion's handler "
                      "entered at ", run.to_irq, crlf);
            }
            const uint32_t per_byte_x100 =
                walls[1] > walls[0] ? (walls[1] - walls[0]) * 100u / (240u * frame_bytes) : 0u;
            print(serial, "  spi.dma at ", rate.name, ", ", spi_data_bits(bits),
                  "-bit frames: ", per_byte_x100 / 100u, '.', per_byte_x100 % 100u / 10u,
                  per_byte_x100 % 10u, " cycles a byte by the difference of the two sizes, the "
                  "wire's ", 8u * Ruler::hz() / sck, crlf);
            if (k == 2u && rate.clock == SpiClocks::div2 && bits == SpiDataSize::bits8) {
                print(serial, "  spi.dma, the very first transaction (16 frames, its code cold "
                      "out of the flash and the rate applied to the block): ", spi_cold_wall,
                      " cycles", crlf);
            }
        }
    }
    // THE SAME TRANSACTIONS ON THE LOOP-BACK (LBM), plain lines and not
    // bench lines: the cycles a byte by the difference of two sizes, the
    // instrument test_rp2350_spi's letter d uses - for the reader who
    // compares the two.
    Spi::loopback(true);
    for (const Rate& rate : rates) {
        const uint32_t sck = Spi::sck_hz(rate.clock);
        for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
            const uint32_t frame_bytes = bits == SpiDataSize::bits16 ? 2u : 1u;
            const SpiRun small = spi_transaction(16, rate.clock, bits);
            const SpiRun large = spi_transaction(256, rate.clock, bits);
            const uint32_t per_byte_x100 =
                large.sample.wall > small.sample.wall
                    ? (large.sample.wall - small.sample.wall) * 100u / (240u * frame_bytes)
                    : 0u;
            print(serial, "  spi.dma ON THE LOOP-BACK at ", rate.name, ", ", spi_data_bits(bits),
                  "-bit frames: 16 frames in ", small.sample.wall, " cycles, 256 in ",
                  large.sample.wall, ", irq ", large.sample.irq, "; ", per_byte_x100 / 100u, '.',
                  per_byte_x100 % 100u / 10u, per_byte_x100 % 10u,
                  " cycles a byte by the difference, the wire's ", 8u * Ruler::hz() / sck, crlf);
        }
    }
    Spi::loopback(false);

    // AND THE SAME 256 BYTES WITH THE CORE AWAKE: spinning on the flag in
    // RAM, then spinning on the ruler, whose every read crosses the APB
    // bridge the DMA's accesses to SSPDR cross too.
    for (const Rate& rate : rates) {
        const uint32_t sck = Spi::sck_hz(rate.clock);
        uint32_t walls[3] = {0, 0, 0};
        const SpiWait waits[3] = {SpiWait::sleep, SpiWait::spin_ram, SpiWait::spin_apb};
        for (uint8_t w = 0; w < 3u; ++w) {
            (void)spi_once(256, rate.clock, SpiDataSize::bits8, waits[w]);
            uint32_t best = 0;
            for (uint8_t run = 0; run < 5u; ++run) {
                const uint32_t wall = spi_once(256, rate.clock, SpiDataSize::bits8, waits[w]).sample.wall;
                best = run == 0u || wall < best ? wall : best;
            }
            walls[w] = best;
        }
        print(serial, "  spi.dma 256 bytes at ", rate.name, " (the wire ",
              256u * 8u * (Ruler::hz() / sck), " cycles): the core asleep ", walls[0],
              ", spinning on a RAM flag ", walls[1], ", spinning on the APB ruler ", walls[2],
              " cycles", crlf);
    }
    spi_live = false;
    Spi::release();
}

void td_dma() {
    d_clean = true;
    dma_memory();
    dma_paced();
    dma_spi();
    bench.verdict("ran: every block started and ended, every copy and fill exact, the paced cell "
                  "holding the table's last word",
                  d_clean);
}

// =============================================================================
// e - the SPI host above the wire: the polled loop, a request's price
// =============================================================================
using Plain = SpiHost<0, spi_pins, NoDmaEngine, NoDmaEngine, HotPath>;   // no engines: the polled loop alone
using SpiDc = Pin<22>;
#include "../../../rp2040/src/apps/rp_spi_frame.hpp"
uint8_t dcs_command = 0x2C;   // in SRAM, as a client's command byte would be

/// What letter e's one verdict judges: no request stalled, no overrun
/// raised, every receive proof exact (a line that says otherwise clears
/// it).
bool e_clean = true;

struct SpiRate { SpiClock clock; const char* name; };
constexpr SpiRate e_rates[] = {{SpiClocks::div2, "75 MHz"}, {SpiClocks::div4, "37.5 MHz"}, {SpiClocks::div16, "9.375 MHz"}};

/// One request's numbers: the bench sample, the SPI vector's own entries and
/// cycles inside it, and the block's overrun flag read after the run.
struct SpiReqRun {
    BenchSample sample;
    uint32_t spi_irq;
    uint32_t spi_isr;
    bool overrun;
};

/// One request on host H: a command phase of `cmd_len` frames when asked
/// (D/C scripted), a data phase of `frames`, polled, or asynchronous on an
/// engined host. Wall from the first stamp to the completion, the core
/// idling through one on the engines.
template <typename H>
SpiReqRun e_once(uint8_t cmd_len, uint16_t frames, SpiClock rate, SpiMode mode, SpiDataSize bits,
                 bool polled, bool with_rx) {
    typename H::Request r{};
    r.cs = SpiSelect::ref();
    if (cmd_len != 0u) {
        r.dc = SpiDc::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(&dcs_command));
    }
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(source_buffer));
    r.rx = lend<Lease::reply>(with_rx ? destination_buffer : nullptr);
    r.len = frames;
    r.clock = rate;
    r.mode = mode;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    (void)console_drain();
    H::Resource::clear_pending(SpiInterrupt::overrun);
    spi_done = false;
    const uint32_t irq0 = spi_meter.count();
    const uint32_t isr0 = spi_meter.cycles();
    cold_point();
    const BenchCounters before = counters();
    const uint32_t t0 = Ruler::now();
    bool done = H::start(r);
    // The wait is the kernel loop's shape: the flag read UNDER THE MASK and
    // the sleep entered from there, so a completion that lands between the
    // read and the sleep cannot be lost - read outside it, a handler that
    // fires in that window leaves the core asleep until the tick, which the
    // first version of this letter measured as a stall of exactly one tick.
    while (!done) {
        disable_interrupts();
        done = spi_done;
        if (done || Ruler::now() - t0 >= Ruler::hz() / 10u) {
            enable_interrupts();
            break;
        }
        Idle::idle();
    }
    const uint32_t wall = Ruler::now() - t0;
    const BenchCounters after = counters();
    const bool overrun = (H::Resource::raw_pending() & SpiInterrupt::overrun) != 0u;
    if (!done) {
        e_clean = false;
        // A transaction that never completed: the block's state, for the reader.
        print(serial, "  STALLED: SSPSR ", hex(H::Resource::flags()), " SSPRIS ",
              hex(H::Resource::raw_pending()), " SSPIMSC ", hex(H::Resource::interrupts()),
              " spi irq ", spi_meter.count() - irq0, crlf);
        (void)H::recover();
    }
    return {bench_sample(wall, before, after), spi_meter.count() - irq0,
            spi_meter.cycles() - isr0, overrun};
}

/// The best of five by wall after one thrown away, the overrun flag OR-ed
/// over every run.
template <typename H>
SpiReqRun e_best(uint8_t cmd_len, uint16_t frames, SpiClock rate, SpiMode mode, SpiDataSize bits,
                 bool polled, bool with_rx = true) {
    bool overrun = e_once<H>(cmd_len, frames, rate, mode, bits, polled, with_rx).overrun;
    SpiReqRun best{};
    for (uint8_t run = 0; run < 5u; ++run) {
        const SpiReqRun s = e_once<H>(cmd_len, frames, rate, mode, bits, polled, with_rx);
        overrun = overrun || s.overrun;
        if (run == 0u || s.sample.wall < best.sample.wall) {
            best = s;
        }
    }
    best.overrun = overrun;
    return best;
}

/// The wire's cycles for `bytes` at `sck`.
uint32_t e_wire_cycles(uint32_t bytes, uint32_t sck) {
    return static_cast<uint32_t>(static_cast<uint64_t>(bytes) * 8u * Ruler::hz() / sck);
}
/// Mode 0's gaps in a phase of `frames`, 1.5 SCK periods between two frames
/// (letter d's measurement, 12.3.4.10): none at a phase's last frame, so none
/// in a command phase of one byte. spi.poll's sixteen frames, mode 0 less mode
/// 3, read fifteen of them and the last frame's half period.
uint32_t e_gap_cycles(uint32_t frames, uint32_t sck) {
    return frames > 1u ? (frames - 1u) * (3u * Ruler::hz() / (2u * sck)) : 0u;
}

void e_print_per_frame(const char* op, const SpiRate& rate, SpiDataSize bits, SpiMode mode,
                       uint32_t sck, const uint32_t walls[2]) {
    const uint32_t frame_bytes = bits == SpiDataSize::bits16 ? 2u : 1u;
    const uint32_t per_frame_x100 = walls[1] > walls[0] ? (walls[1] - walls[0]) * 100u / 240u : 0u;
    const uint32_t wire_frame = 8u * frame_bytes * Ruler::hz() / sck;
    print(serial, "  ", op, " at ", rate.name, ", ", spi_data_bits(bits), "-bit frames, mode ",
          static_cast<uint8_t>(mode), ": ", per_frame_x100 / 100u, '.', per_frame_x100 % 100u / 10u,
          per_frame_x100 % 10u, " cycles a frame by the difference of the two sizes, the wire's ",
          wire_frame, mode == SpiMode::mode0 ? " and with the block's gap " : " (no gap in mode 3)",
          mode == SpiMode::mode0 ? wire_frame + 3u * Ruler::hz() / (2u * sck) : 0u, crlf);
}

/// The op's name: the width, and the polled request's SHAPE - the write
/// with no in buffer, or the receive.
const char* e_op(SpiDataSize bits, bool with_rx) {
    const bool wide = bits == SpiDataSize::bits16;
    if (with_rx) {
        return wide ? "spi.poll16.rx" : "spi.poll.rx";
    }
    return wide ? "spi.poll16" : "spi.poll";
}

/// THE RECEIVE SHAPE UNDER A LONG HANDLER: the frames in flight are never
/// more than the receive FIFO holds, so no handler that holds the loop
/// off can overrun it - the claim, and this is its measurement. The tick
/// handler is stretched to `tick_stretch` cycles (past eight frame times
/// at both rates), 100 receive requests of 256 frames run on the
/// loop-back, each judged exact, the overrun flag read after each.
volatile uint32_t tick_stretch = 0;
constexpr uint32_t rx_proof_runs = 100;

void e_rx_proof() {
    Plain::loopback(true);
    for (const SpiRate& rate : e_rates) {
        uint32_t exact = 0;
        uint32_t overruns = 0;
        (void)console_drain();
        // The meter is written by the handler and read here: a fence on
        // either side of the loop, so the compiler reloads what it cannot
        // see change.
        std::atomic_signal_fence(std::memory_order_seq_cst);
        const uint32_t ticks0 = tick_meter.count();
        tick_stretch = 1500;
        for (uint32_t run = 0; run < rx_proof_runs; ++run) {
            for (uint32_t i = 0; i < 256u; ++i) {
                source_buffer[i] = static_cast<uint8_t>(i * 7u + run);
                destination_buffer[i] = 0xEE;
            }
            Plain::Resource::clear_pending(SpiInterrupt::overrun);
            Plain::Request r{};
            r.cs = SpiSelect::ref();
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(source_buffer));
            r.rx = lend<Lease::reply>(destination_buffer);
            r.len = 256;
            r.clock = rate.clock;
            r.mode = SpiMode::mode3;
            r.engine = SpiEngine::polled;
            (void)Plain::start(r);
            if (std::memcmp(source_buffer, destination_buffer, 256) == 0) {
                ++exact;
            }
            if ((Plain::Resource::raw_pending() & SpiInterrupt::overrun) != 0u) {
                ++overruns;
            }
        }
        tick_stretch = 0;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        const uint32_t ticks = tick_meter.count() - ticks0;
        e_clean = e_clean && exact == rx_proof_runs && overruns == 0u;
        print(serial, "  spi.poll.rx under a tick handler of ", 1500, " cycles (eight frames at ",
              rate.name, " are ", 8u * (8u * Ruler::hz() / Plain::sck_hz(rate.clock)), "): ",
              rx_proof_runs, " requests of 256 frames on the loop-back, ", exact, " exact, ",
              overruns, " overruns, ", ticks, " ticks landed", crlf);
    }
    Plain::loopback(false);
}

/// THE COLD REQUEST (spi.cold): the price of a DCS command when the XIP
/// cache has not got the host's code. spi.req's three-byte request - a
/// command byte with D/C low and two data bytes, polled, nothing read
/// back, at 9.375 MHz - run four times from here, the first of them the
/// host's VERY FIRST transaction after init(): (1) cold as a program meets
/// it, (2) its repeat, warm; (3) with every line of the cache invalidated
/// first (Xip::invalidate_all(), the maintenance by set and way of
/// 4.4.1.1: the repeatable reading, nothing of the image warm, which is
/// also the worst a program meets after a phase that walked the flash)
/// and (4) its repeat. Each timed as e_once times a request, with the
/// cache's misses beside it - Xip::accesses() less Xip::hits(), the
/// counters cleared right before the start and read right after the wall
/// - so a warm repeat's misses are the lines the request's own code and
/// the glue around it still fetch from the flash. The bench line is (3).
struct ColdRun {
    BenchSample sample;
    uint32_t misses;
};

ColdRun e_cold_once(bool invalidate) {
    Plain::Request r{};
    r.cs = SpiSelect::ref();
    r.dc = SpiDc::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(&dcs_command));
    r.cmd_len = 1;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(source_buffer));
    r.len = 2;
    r.clock = e_rates[2].clock;
    r.mode = SpiMode::mode0;
    r.bits = SpiDataSize::bits8;
    r.engine = SpiEngine::polled;
    (void)console_drain();
    Plain::Resource::clear_pending(SpiInterrupt::overrun);
    const BenchCounters before = counters();
    if (invalidate) {
        Xip::invalidate_all();
    }
    // UNDER THE MASK: a polled request needs no interrupt, and a tick
    // landing inside this one run - one shot, no best of five - would
    // add its handler's wall and, after the invalidate, its handler's
    // own cold lines, which are not the host's.
    disable_interrupts();
    Xip::reset_counters();
    const uint32_t t0 = Ruler::now();
    (void)Plain::start(r);
    const uint32_t wall = Ruler::now() - t0;
    // Exact to one line: the reset is two stores a fetch apart, so one
    // hit can land between them and leave the hit count a line ahead.
    const uint32_t hits = Xip::hits();
    const uint32_t accesses = Xip::accesses();
    enable_interrupts();
    const uint32_t misses = accesses > hits ? accesses - hits : 0u;
    const BenchCounters after = counters();
    return {bench_sample(wall, before, after), misses};
}

void e_cold() {
    const SpiRate& rate = e_rates[2];
    const uint32_t sck = Plain::sck_hz(rate.clock);
    const uint32_t wire = e_wire_cycles(3, sck);
    const uint32_t gap = e_gap_cycles(2, sck);   // the command byte's phase has none
    const ColdRun first = e_cold_once(false);
    const ColdRun repeat = e_cold_once(false);
    const ColdRun cold = e_cold_once(true);
    const ColdRun warm = e_cold_once(false);
    bench_line(serial, "spi.cold", 3, cold.sample, Ruler::hz(), sck / 8u);
    print(serial, "  spi.cold: a command byte and 2 data bytes at ", rate.name,
          " with every line of the XIP cache invalidated first: wall ", cold.sample.wall,
          " cycles (the wire ", wire, ", ", wire + gap, " with the gap), ", cold.misses,
          " XIP misses; the same request right after, warm: ", warm.sample.wall, " cycles, ",
          warm.misses, " misses", crlf);
    print(serial, "  spi.cold: the host's first request after init(): ", first.sample.wall,
          " cycles, ", first.misses, " XIP misses; its repeat ", repeat.sample.wall, " cycles, ",
          repeat.misses, " misses", crlf);
}

void te_host() {
    e_clean = true;
    (void)SpiSelect::output(true);
    (void)SpiDc::output(true);
    (void)Plain::init(clock);
    for (uint32_t i = 0; i < sizeof(source_buffer); ++i) {
        source_buffer[i] = static_cast<uint8_t>(i * 7u + 1u);
    }
    e_cold();   // FIRST: its first request must be the host's first
    (void)console_drain();
    rp_spi_frame::measure_and_print(source_buffer, destination_buffer);

    // spi.poll (the write) and spi.poll.rx (the receive): rates x widths x
    // modes x sizes.
    struct Shape { bool polled; bool with_rx; };
    constexpr Shape shapes[] = {{true, false}, {true, true}};
    for (const Shape& shape : shapes) {
        for (const SpiRate& rate : e_rates) {
            const uint32_t sck = Plain::sck_hz(rate.clock);
            for (const SpiDataSize bits : {SpiDataSize::bits8, SpiDataSize::bits16}) {
                const char* const op = e_op(bits, shape.with_rx);
                const uint32_t frame_bytes = bits == SpiDataSize::bits16 ? 2u : 1u;
                for (const SpiMode mode : {SpiMode::mode0, SpiMode::mode3}) {
                    uint32_t walls[2] = {0, 0};
                    uint8_t k = 0;
                    for (const uint16_t frames : {static_cast<uint16_t>(16), static_cast<uint16_t>(256)}) {
                        const SpiReqRun run =
                            e_best<Plain>(0, frames, rate.clock, mode, bits, shape.polled, shape.with_rx);
                        const uint32_t n = frames * frame_bytes;
                        walls[k++] = run.sample.wall;
                        e_clean = e_clean && !run.overrun;
                        bench_line(serial, op, n, run.sample, Ruler::hz(), sck / 8u);
                        print(serial, "  ", op, " ", frames, " frames of ", spi_data_bits(bits),
                              " bits at ", rate.name, ", mode ", static_cast<uint8_t>(mode),
                              ": overrun flag ", run.overrun ? "RAISED" : "clear", crlf);
                    }
                    e_print_per_frame(op, rate, bits, mode, sck, walls);
                }
            }
        }
    }
    e_rx_proof();

    // spi.req: the price of a DCS command on the plain host - a command
    // byte with D/C low, then data bytes with it high, nothing read back
    // (the display's shape).
    const SpiRate& req_rate = e_rates[2];
    const uint32_t req_sck = Plain::sck_hz(req_rate.clock);
    for (const uint16_t len : {static_cast<uint16_t>(0), static_cast<uint16_t>(2), static_cast<uint16_t>(15)}) {
        const SpiReqRun run =
            e_best<Plain>(1, len, req_rate.clock, SpiMode::mode0, SpiDataSize::bits8, true, false);
        const uint32_t n = 1u + len;
        const uint32_t wire = e_wire_cycles(n, req_sck);
        const uint32_t gap = e_gap_cycles(len, req_sck);   // the command byte's phase has none
        e_clean = e_clean && !run.overrun;
        bench_line(serial, "spi.req", n, run.sample, Ruler::hz(), req_sck / 8u);
        print(serial, "  spi.req: a command byte and ", len, " data bytes at ", req_rate.name,
              ": the wire ", wire, " cycles (", wire + gap, " with the gap), the fixed cost ",
              run.sample.wall > wire ? run.sample.wall - wire : 0u, " cycles = ",
              (run.sample.wall > wire ? run.sample.wall - wire : 0u) * 1000u / (Ruler::hz() / 1'000'000u),
              " ns (", run.sample.wall > wire + gap ? run.sample.wall - wire - gap : 0u,
              " over the wire with the gap); overrun flag ", run.overrun ? "RAISED" : "clear", crlf);
    }
    Plain::release();

    // The same three requests on the ENGINED host of letter d.
    (void)Spi::init(clock);
    spi_live = true;
    for (const uint16_t len : {static_cast<uint16_t>(0), static_cast<uint16_t>(2), static_cast<uint16_t>(15)}) {
        const SpiReqRun run =
            e_best<Spi>(1, len, req_rate.clock, SpiMode::mode0, SpiDataSize::bits8, true, false);
        const uint32_t n = 1u + len;
        const uint32_t wire = e_wire_cycles(n, req_sck);
        print(serial, "  spi.req on the engined host: a command byte and ", len, " data bytes at ",
              req_rate.name, ": wall ", run.sample.wall, ", busy ", run.sample.busy, ", irq ",
              run.sample.irq, ", the fixed cost ", run.sample.wall > wire ? run.sample.wall - wire : 0u,
              " cycles", crlf);
    }
    spi_live = false;
    Spi::release();
    bench.verdict("ran: no request stalled, the overrun flag never raised, every receive proof "
                  "exact under the stretched tick",
                  e_clean);
}

// =============================================================================
// u - the serial transport on a loop of its own: UART1 under LBE
//     (pl011/uart.hpp's Pl011Transport over design/serial.md)
// =============================================================================
/// UART1 on its first pin pair under function 2, its transmitter fed into
/// its receiver by UARTCR.LBE (the RX pad ignored while on). The TRANSMIT
/// ops mask the receiver's two interrupts through the resource, so the
/// line serves the transmitter alone (the receive FIFO fills and overruns,
/// unread); the RECEIVE ops put the transmitter on its engine, so the
/// line serves the receiver alone.
constexpr UartPins loop_pins = rp2350pair::uart_pins;
using LoopTx = DmaTxEngine<2>;
using LoopRx = DmaRxEngine<3>;
using TxPlain = Uart<1, loop_pins, 16, 256, NoDmaEngine, NoDmaEngine, HotPath>;
using TxEngined = Uart<1, loop_pins, 16, 256, LoopTx, NoDmaEngine, HotPath>;
using RxPlain = Uart<1, loop_pins, 512, 256, LoopTx, NoDmaEngine, HotPath>;
using RxEngined = Uart<1, loop_pins, 512, 256, LoopTx, LoopRx, HotPath>;

enum class LoopMode : uint8_t { none, tx_plain, tx_engined, rx_plain, rx_engined };
volatile LoopMode loop_mode = LoopMode::none;   // read by the vectors
volatile uint32_t edge_at = 0;                  // the ruler at the last edge a vector reported
volatile uint32_t edge_count = 0;

/// The rates: the console's, about 1 Mbaud, and the loop's top rate,
/// UARTCLK / 16 (the divisor's integer floor of one).
constexpr std::array<uint32_t, 3> loop_rates{115200u, 1'000'000u, static_cast<uint32_t>(SysClock::hz / 16u)};

struct LoopSnap {
    uint32_t uart_irq, uart_isr, dma_irq, dma_isr;
};
LoopSnap loop_snap() {
    const Idle::CriticalSection cs;
    return {loop_meter.count(), loop_meter.cycles(), dma_meter.count(), dma_meter.cycles()};
}
void print_loop(const LoopSnap& a, const LoopSnap& b) {
    print(serial, "  uart1: irq=", b.uart_irq - a.uart_irq, " isr=", b.uart_isr - a.uart_isr,
          "  dma: irq=", b.dma_irq - a.dma_irq, " isr=", b.dma_isr - a.dma_isr, crlf);
}

std::span<const uint8_t> payload_bytes(uint32_t from, uint32_t n) {
    return {reinterpret_cast<const uint8_t*>(payload.data()) + from, n};
}

/// One frame of 8N1 at `baud`, in whole microseconds rounded up.
constexpr uint32_t frame_us(uint32_t baud) { return (10'000'000u + baud - 1u) / baud; }

template <typename T>
bool loop_up(LoopMode mode, uint32_t baud, bool receiver) {
    loop_mode = mode;   // the vector serves T from its init on
    const bool ok = T::init(clock, baud, {}, UartRx::loopback);
    if (!receiver) {
        T::Resource::interrupts(UartInterrupt::rx | UartInterrupt::rx_timeout, false);
    }
    spin_us<Ruler>(4u * frame_us(baud));
    // NOTHING SHOULD BE HERE: the loop-back is chosen at the bring-up, so
    // the receiver's first sample is the transmitter's idle line (measured
    // on the RP2350: none in 30 bring-ups on each half, where a bring-up
    // on the pad switched to the loop-back after left a 0xFC or a 0xFF in
    // 8 of 60 - docs/pl011/README.md). Four frames waited and the receive
    // side drained all the same - under an engine a byte would sit in the
    // run until harvest() published it - so no letter measures one.
    (void)T::harvest();
    uint8_t junk = 0;
    while (T::read_byte(junk)) {
    }
    T::clear_errors();
    return ok;
}

template <typename T>
void loop_down() {
    T::release();
    loop_mode = LoopMode::none;
}

/// uart.tx: n bytes of the payload through write_bulk(), refused runs
/// retried, then the wire to its last stop bit (BUSY falling). busy is the
/// TRANSPORT'S share - every write_bulk() call that took bytes and the
/// handlers - because the thread here waits by spinning, which a program
/// with a kernel would spend idle.
template <typename T>
void run_uart_tx(const char* op, LoopMode mode, uint32_t baud, uint32_t n) {
    (void)console_drain();
    if (!loop_up<T>(mode, baud, false)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    Stopwatch<Ruler> sw;
    cold_point();
    const BenchCounters c0 = counters();
    const LoopSnap v0 = loop_snap();
    uint32_t thread = 0;
    sw.start();
    uint32_t sent = 0;
    const uint32_t budget = SysClock::hz / (baud / 10u) * n * 2u + SysClock::hz / 100u;
    while (sent < n && sw.elapsed() < budget) {
        const uint32_t a = Ruler::now();
        const uint32_t k = T::write_bulk(payload_bytes(4096u - n + sent, n - sent));
        if (k != 0u) {
            thread += Ruler::now() - a;
            sent += k;
        }
    }
    while (!T::tx_idle() && sw.elapsed() < budget) {
    }
    const uint32_t wall = sw.elapsed();
    const LoopSnap v1 = loop_snap();
    BenchSample s = bench_sample(wall, c0, counters());
    s.busy = thread + (v1.uart_isr - v0.uart_isr) + (v1.dma_isr - v0.dma_isr);
    const uint32_t actual = T::actual_baud(SysClock::hz);
    loop_down<T>();
    print(serial, "  ", op, " at ", baud, " baud (", actual, "), sent ", sent,
          ", the thread's write_bulk ", thread, crlf);
    bench_line(serial, op, n, s, Ruler::hz(), baud / 10u);
    print_loop(v0, v1);
}

/// uart.rx: a burst of n bytes round the loop, the transmitter on its
/// engine; wall from the first byte queued to the last one in the receive
/// ring, the data checked after.
template <typename T>
void run_uart_rx(const char* op, LoopMode mode, uint32_t baud, uint32_t n) {
    (void)console_drain();
    if (!loop_up<T>(mode, baud, true)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    Stopwatch<Ruler> sw;
    cold_point();
    const BenchCounters c0 = counters();
    const LoopSnap v0 = loop_snap();
    sw.start();
    uint32_t sent = 0;
    const uint32_t budget = SysClock::hz / (baud / 10u) * n * 2u + SysClock::hz / 100u;
    while (sent < n && sw.elapsed() < budget) {
        sent += T::write_bulk(payload_bytes(sent, n - sent));
    }
    // The ring read as it fills; harvest() publishes an engine's run (and
    // is free without one).
    uint8_t got[256];
    uint32_t read = 0;
    while (read < n && sw.elapsed() < budget) {
        (void)T::harvest();
        read += T::read_bulk({got + read, n - read});
    }
    const uint32_t wall = sw.elapsed();
    const LoopSnap v1 = loop_snap();
    const BenchSample s = bench_sample(wall, c0, counters());
    uint32_t wrong = 0;
    for (uint32_t i = 0; i < read; ++i) {
        if (got[i] != static_cast<uint8_t>(payload[i])) {
            ++wrong;
        }
    }
    print(serial, "  ", op, " at ", baud, " baud: ", read, " of ", n, " back, ", wrong,
          " wrong, OE ", T::hw_overruns(), " FE ", T::frame_errors(), " ring overruns ",
          T::rx_overruns(), crlf);
    if (wrong != 0u) {
        print(serial, "    got ", hex(got[0]), " ", hex(got[1]), " ", hex(got[2]), " ", hex(got[3]),
              " ... ", hex(got[read - 1u]), ", sent ", hex(static_cast<uint8_t>(payload[0])), " ",
              hex(static_cast<uint8_t>(payload[1])), " ", hex(static_cast<uint8_t>(payload[2])),
              " ", hex(static_cast<uint8_t>(payload[3])), " ... ",
              hex(static_cast<uint8_t>(payload[n - 1u])), crlf);
    }
    loop_down<T>();
    bench_line(serial, op, n, s, Ruler::hz(), baud / 10u);
    print_loop(v0, v1);
}

/// uart.edge: a burst of 17 bytes - one past a receive level of sixteen,
/// so the tail is the edge's to deliver - with the consumer draining on
/// every edge a vector reports; wall = the ruler at the LAST edge minus
/// the ruler at the burst's last stop bit (tx_idle() turning true: BUSY
/// falling), signed.
template <typename T>
void run_uart_edge(const char* op, LoopMode mode, uint32_t baud) {
    constexpr uint32_t n = 17u;
    (void)console_drain();
    if (!loop_up<T>(mode, baud, true)) {
        print(serial, "  ", op, ": init refused at ", baud, crlf);
        return;
    }
    const uint32_t frame = SysClock::hz / (baud / 10u);
    edge_count = 0;
    uint32_t seen = 0;
    uint32_t got = 0;
    uint32_t wrong = 0;
    bool idle_seen = false;
    uint32_t idle_at = 0;
    // Whole: 17 bytes into a 256-byte ring at least, empty after loop_up().
    (void)T::write_bulk(payload_bytes(0, n));
    const uint32_t t0 = Ruler::now();
    const uint32_t settle = 8u * frame + SysClock::hz / 250u;   // 4 ms past the tail
    for (;;) {
        if (!idle_seen && T::tx_idle()) {
            idle_at = Ruler::now();
            idle_seen = true;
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
        if ((idle_seen && now - idle_at > settle) || now - t0 > SysClock::hz / 10u) {
            break;
        }
    }
    loop_down<T>();
    const int32_t latency = static_cast<int32_t>(edge_at - idle_at);
    print(serial, "  ", op, " at ", baud, " baud: ", got, " of ", n, " bytes (", wrong,
          " wrong) on ", edge_count, " edges; the last edge ", latency, " cycles after the "
          "last stop bit = ", latency * 100 / static_cast<int32_t>(frame), "/100 of a frame",
          idle_seen ? "" : " (BUSY NEVER FELL)", crlf);
    print(serial, "bench ", op, " n=", n, " wall=", latency, " busy=- irq=", edge_count,
          " isr=- rate=- wire=- x=-", crlf);
}

/// THE QUESTION THE ENGINE'S EDGE STANDS ON: does the receive time-out
/// rise while a channel keeps the FIFO empty? 17 bytes under the receive
/// engine, then ten frames of silence: UARTRIS read raw (RTRIS, RXRIS),
/// the FIFO's emptiness and what the channel took.
void probe_rt_under_engine(uint32_t baud) {
    (void)console_drain();
    (void)loop_up<RxEngined>(LoopMode::rx_engined, baud, true);
    // Whole: 17 bytes into a 256-byte ring, empty after loop_up().
    (void)RxEngined::write_bulk(payload_bytes(0, 17));
    // The burst's last stop bit, at most 40 frames (the line printed below
    // says what landed either way), then ten frames of silence.
    (void)wait_until<Ruler>([] { return RxEngined::tx_idle(); }, 40u * frame_us(baud));
    spin_us<Ruler>(10u * frame_us(baud));
    const uint32_t ris = Pl011<1>::raw_pending();
    const bool empty = Pl011<1>::rx_empty();
    (void)RxEngined::harvest();
    uint8_t got[32];
    const uint32_t landed = RxEngined::read_bulk(got);
    loop_down<RxEngined>();
    print(serial, "  the receive time-out under the engine at ", baud, ": UARTRIS ", hex(ris),
          " (RTRIS ", (ris & UartInterrupt::rx_timeout) != 0u, ", RXRIS ",
          (ris & UartInterrupt::rx) != 0u, "), the FIFO ", empty ? "empty" : "NOT empty", ", ",
          landed, " of 17 bytes in the ring", crlf);
}

/// write_bulk()'s copy: its byte loop against the runtime's memcpy, at
/// the lengths a run takes, with the two ends sharing their word
/// alignment and not: the cycles of one copy, over 64 copies, the empty
/// loop's own taken out.
alignas(4) uint8_t copy_src[136];
alignas(4) uint8_t copy_dst[136];
volatile uint32_t copy_len = 0;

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
    (void)console_drain();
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
    print(serial, "  UART1 under LBE (512/256 rings): the transmit ops with the receiver's "
          "interrupts masked, the receive ops with the transmitter on DmaTxEngine<2>, the "
          "receive engine DmaRxEngine<3>", crlf);
    for (const uint32_t baud : loop_rates) {
        for (const uint32_t n : {256u, 4096u}) {
            run_uart_tx<TxPlain>("uart.tx", LoopMode::tx_plain, baud, n);
            run_uart_tx<TxEngined>("uart.tx.dma", LoopMode::tx_engined, baud, n);
        }
    }
    for (const uint32_t baud : loop_rates) {
        for (const uint32_t n : {16u, 256u}) {
            run_uart_rx<RxPlain>("uart.rx", LoopMode::rx_plain, baud, n);
            run_uart_rx<RxEngined>("uart.rx.dma", LoopMode::rx_engined, baud, n);
        }
    }
    for (const uint32_t baud : {115200u, 1'000'000u}) {
        run_uart_edge<RxPlain>("uart.edge", LoopMode::rx_plain, baud);
        run_uart_edge<RxEngined>("uart.edge.dma", LoopMode::rx_engined, baud);
    }
    probe_rt_under_engine(115200u);
    probe_rt_under_engine(1'000'000u);
    bench.verdict("ran", true);
}

// =============================================================================
// i - the I2C host above the wire (dw_apb_i2c/i2c.hpp over rp2350/i2c.hpp),
//     against the partner's twi_peer
// =============================================================================
constexpr I2cPins i2c_host_pins = rp2350pair::i2c_pins;
using I2cPump = I2cHost<0, i2c_host_pins, NoDmaEngine, NoDmaEngine, HotPath>;
using I2cEngined = I2cHost<0, i2c_host_pins, DmaTxEngine<6, uint16_t>, DmaRxEngine<7>, HotPath>;
constexpr uint8_t i2c_peer_addr = twilink::dut_addr;
constexpr uint8_t i2c_nobody = 0x43;
/// What the far end answers every read with (twilink's pattern_fixed).
constexpr uint8_t i2c_seed = 0xA5;

/// Which host type owns I2C0's bodies (both are instance 0, each with
/// its own statics: one at a time, each brought up by its own init()).
enum class I2cMode : uint8_t { none, pump, engined };
volatile I2cMode i2c_mode = I2cMode::none;
volatile bool i2c_done = false;
volatile uint8_t i2c_status = 0;
IsrMeter<Ruler, Idle> i2c_meter;    // I2C0's vector: the host
volatile uint32_t i2c_isr_sum = 0;            // the meter's sum after the last entry, for the longest one
volatile uint32_t i2c_isr_max = 0;   // the longest host entry since the op began (stamps included)

uint8_t i2c_out[256];
uint8_t i2c_in[256];
/// What letter i's one verdict judges beside the far end's answer: every
/// line's status and bytes as the far end serves them (a MISMATCH clears
/// it).
bool i2c_all_exact = true;

/// One tenure on the pump for the far end's command channel, waited out
/// on the tick: the status, or 0xFE.
uint8_t link_tenure(const uint8_t* tx, uint8_t tx_len, uint8_t* rx, uint8_t rx_len) {
    I2cPump::Request r{};
    r.addr = twilink::command_addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rx_len;
    i2c_done = false;
    if (I2cPump::start(r)) {
        return I2cPump::status();
    }
    if (!wait_until<Ruler>([] { return i2c_done; }, 100'000u)) {
        (void)I2cPump::recover();
        return 0xFEu;
    }
    return i2c_status;
}

/// The far end told to serve for `ms` (twi_link's `serve`, the frame
/// written and its ack read back, three attempts), then arm_ms waited:
/// true when it acknowledged.
bool far_serve(uint16_t ms) {
    twilink::Params a{};
    a.ms = ms;
    a.addr = i2c_peer_addr;
    a.seed = i2c_seed;
    a.pattern = twilink::pattern_fixed;
    uint8_t p[twilink::params_size];
    twilink::put_params(p, a);
    uint8_t frame[twilink::params_size + 4];
    uint8_t n = 0;
    twilink::write_frame([&](uint8_t b) { frame[n++] = b; }, twilink::Op::serve, p, twilink::params_size);
    for (uint8_t k = 0; k < 3u; ++k) {
        uint8_t answer[twilink::response_bytes] = {};
        if (link_tenure(frame, n, nullptr, 0) == i2c_ok &&
            link_tenure(nullptr, 0, answer, twilink::response_bytes) == i2c_ok) {
            twilink::Decoder dec;
            for (const uint8_t b : answer) {
                if (dec.feed(b) == twilink::Decoder::Result::frame) {
                    if (dec.frame().op == twilink::Op::ack) {
                        spin_us<Ruler>((twilink::arm_ms + 1u) * 1000u);
                        return true;
                    }
                    break;
                }
            }
        }
        spin_us<Ruler>(400'000u);
    }
    return false;
}

/// The host's counters: its own vector and the DMA line, nothing else -
/// the tick lands in the idle windows.
BenchCounters i2c_counters() {
    const Idle::CriticalSection cs;
    return bench_counters<Idle>(i2c_meter, dma_meter);
}

struct I2cOp {
    BenchSample s;
    uint32_t start_cycles;   ///< the thread inside start() alone, a vector landing inside it excluded
    uint32_t xip_miss;       ///< the XIP cache's misses over the tenure, every context (two
                             ///< counters read apart: a count of -1 or -2 is none)
    uint32_t isr_max;        ///< the longest host entry, stamps included
    uint8_t status;
    bool exact;
};

/// One tenure through host H, the core idling to its completion with the
/// flag read under the mask (the kernel loop's shape); then judged: its
/// status, and every byte read the far end's fixed byte.
template <typename H>
I2cOp i2c_once(uint8_t addr, uint8_t tx_len, uint8_t rx_len, I2cSpeed speed,
               I2cEngine engine = I2cEngine::interrupt) {
    typename H::Request r{};
    r.engine = engine;
    r.addr = addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(i2c_out));
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(i2c_in));
    r.rx_len = rx_len;
    r.speed = speed;
    for (uint16_t i = 0; i < rx_len; ++i) {
        i2c_in[i] = 0;
    }
    (void)console_drain();
    i2c_done = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const BenchCounters c0 = i2c_counters();
    i2c_isr_sum = i2c_meter.cycles();
    i2c_isr_max = 0;
    cold_point();
    Xip::reset_counters();
    const uint32_t t0 = Ruler::now();
    const bool sync = H::start(r);
    // A vector that lands inside start() (the DMA line, when a short block
    // of commands ends at once) is the meters' and not start()'s: its
    // cycles come off the thread's figure, so start + the vectors counts
    // each core cycle once. The ruler and the meters are read together
    // under the mask, so a vector arriving after start() returned is in
    // neither.
    uint32_t t1 = 0;
    BenchCounters c_start{};
    {
        const Idle::CriticalSection cs;
        t1 = Ruler::now();
        c_start = bench_counters<Idle>(i2c_meter, dma_meter);
    }
    const uint32_t start_net = (t1 - t0) - (c_start.isr_cycles - c0.isr_cycles);
    bool done = sync;
    while (!done) {
        disable_interrupts();
        done = i2c_done;
        if (done || Ruler::now() - t0 >= Ruler::hz() / 10u) {
            enable_interrupts();
            break;
        }
        Idle::idle();
    }
    const uint32_t wall = Ruler::now() - t0;
    const uint32_t xip_hits = Xip::hits();
    const uint32_t xip_miss = Xip::accesses() - xip_hits;
    const BenchCounters c1 = i2c_counters();
    std::atomic_signal_fence(std::memory_order_seq_cst);
    I2cOp op{bench_sample(wall, c0, c1), start_net, xip_miss, i2c_isr_max, sync ? H::status() : i2c_status, false};
    if (!done) {
        using B = typename H::Resource;
        print(serial, "    STALLED: raw ", hex(B::raw_pending()), " mask ", hex(B::interrupts()), " status ",
              hex(B::flags()), " txflr ", B::tx_count(), " rxflr ", B::rx_count(), " abort ", hex(B::abort_source()),
              " con ", hex(B::con()), " tl ", B::regs().IC_RX_TL, '/', B::regs().IC_TX_TL, " host irq ", i2c_meter.count(), crlf);
        op.status = 0xFEu;
        (void)H::recover();
    }
    bool exact = op.status == (addr == i2c_peer_addr ? i2c_ok : i2c_nack_addr);
    for (uint16_t i = 0; exact && addr == i2c_peer_addr && i < rx_len; ++i) {
        exact = i2c_in[i] == i2c_seed;
    }
    op.exact = exact;
    if (!exact && addr == i2c_peer_addr) {
        print(serial, "    MISMATCH: status ", op.status, " read [", hex(i2c_in[0]), ' ', hex(i2c_in[1]), "] of ",
              rx_len, crlf);
    }
    return op;
}

/// One warm run thrown away, then the best (shortest wall) of five; exact
/// only if every run was. `readdress` puts a probe of an address nobody
/// answers before every run, so the run's start() finds another address
/// standing in the block.
template <typename H>
I2cOp i2c_best(uint8_t addr, uint8_t tx_len, uint8_t rx_len, I2cSpeed speed, bool readdress = false,
               I2cEngine engine = I2cEngine::interrupt) {
    if (readdress) {
        (void)i2c_once<H>(i2c_nobody, 0, 0, speed);
    }
    bool exact = i2c_once<H>(addr, tx_len, rx_len, speed, engine).exact;
    I2cOp best{};
    for (uint8_t run = 0; run < 5u; ++run) {
        if (readdress) {
            (void)i2c_once<H>(i2c_nobody, 0, 0, speed);
        }
        const I2cOp o = i2c_once<H>(addr, tx_len, rx_len, speed, engine);
        exact = exact && o.exact;
        if (run == 0u || o.s.wall < best.s.wall) {
            best = o;
        }
    }
    best.exact = exact;
    return best;
}

/// The SCL periods a tenure holds on the wire, in TENTHS: nine for every
/// byte with its acknowledge (the address one of them); the START's hold
/// (tHD;STA, a high count: 0.4 of a period) and the STOP (a low count,
/// then tSU;STO: 1.0) together 1.4; a repeated START another 1.4 (the
/// low, tSU;STA and tHD;STA). A refused address ends at its NACK - the
/// abort is raised there, before the STOP: 9.4. The probe is a one-byte
/// read on this block. The split of START and STOP is the counts' own
/// (4.3.14.1); the sum was measured on the ruler as the START_DET of a
/// tenure against its STOP_DET at the three speeds - 19.4 periods for a
/// one-byte write, the constant between them the software's.
constexpr uint32_t i2c_periods_x10(uint8_t tx_len, uint8_t rx_len, bool refused) {
    if (refused) {
        return 94u;
    }
    if (tx_len == 0u && rx_len == 0u) {
        rx_len = 1;
    }
    uint32_t p = 14u;
    if (tx_len != 0u) {
        p += 90u * (1u + tx_len);
    }
    if (rx_len != 0u) {
        p += 90u * (1u + rx_len) + (tx_len != 0u ? 14u : 0u);
    }
    return p;
}

/// The line, then what it means: the fixed cost (wall less the wire's
/// time at the measured SCL period), the thread's start(), the client's
/// interrupts and the verdict of the bytes.
void i2c_print(const char* op, uint32_t n, const I2cOp& o, uint32_t periods_x10, uint32_t period_x1000) {
    const uint32_t wire_cycles = static_cast<uint32_t>(static_cast<uint64_t>(periods_x10) * period_x1000 / 10000u);
    const uint32_t wire_bps =
        n == 0u || wire_cycles == 0u ? 0u : static_cast<uint32_t>(static_cast<uint64_t>(n) * Ruler::hz() / wire_cycles);
    bench_line(serial, op, n, o.s, Ruler::hz(), wire_bps);
    i2c_all_exact = i2c_all_exact && o.exact;
    print(serial, "    fixed=", static_cast<int32_t>(o.s.wall - wire_cycles), " (wire ", wire_cycles, " = ", periods_x10 / 10u, '.', periods_x10 % 10u,
          " SCL) start=", o.start_cycles, " xip_miss=", static_cast<int32_t>(o.xip_miss), " isr_max=", o.isr_max, " status=", o.status,
          o.exact ? " exact" : " MISMATCH", crlf);
}

/// One speed on host H: the SCL period measured first (the 255- and the
/// 16-byte writes' walls, the difference over the 9 x 239 periods between
/// them - the bus's own rate, rise time and all), then every op.
template <typename H>
uint32_t i2c_group(I2cSpeed speed) {
    const I2cOp w16 = i2c_best<H>(i2c_peer_addr, 16, 0, speed);
    const I2cOp w255 = i2c_best<H>(i2c_peer_addr, 255, 0, speed);
    const uint32_t period_x1000 =
        static_cast<uint32_t>(static_cast<uint64_t>(w255.s.wall - w16.s.wall) * 1000u / (9u * 239u));
    const I2cTiming t = H::timing_of(speed);
    const uint32_t programmed = (static_cast<uint32_t>(t.hcnt) + t.spklen + 7u) + (static_cast<uint32_t>(t.lcnt) + 1u);
    const uint32_t stretch_x1000 = period_x1000 > programmed * 1000u ? period_x1000 - programmed * 1000u : 0u;
    print(serial, "  ", i2c_speed_hz(speed) / 1000u, " kHz asked: SCL period measured ", period_x1000 / 1000u, '.',
          (period_x1000 % 1000u) / 100u, " cycles = ",
          static_cast<uint32_t>(static_cast<uint64_t>(Ruler::hz()) * 1000u / period_x1000), " Hz; the counts give ",
          programmed, " cycles on an ideal wire, the wire adds ",
          static_cast<uint32_t>(static_cast<uint64_t>(stretch_x1000) * 1'000'000u / Ruler::hz()), " ns a period (SCL's rise to VIH and the synchronizer)",
          crlf);
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}}) {
        i2c_print("i2c.write", n, i2c_best<H>(i2c_peer_addr, n, 0, speed), i2c_periods_x10(n, 0, false), period_x1000);
    }
    i2c_print("i2c.write", 16, w16, i2c_periods_x10(16, 0, false), period_x1000);
    i2c_print("i2c.write", 255, w255, i2c_periods_x10(255, 0, false), period_x1000);
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}, uint8_t{255}}) {
        i2c_print("i2c.read", n, i2c_best<H>(i2c_peer_addr, 0, n, speed), i2c_periods_x10(0, n, false), period_x1000);
    }
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}}) {
        i2c_print("i2c.wr", n, i2c_best<H>(i2c_peer_addr, 1, n, speed), i2c_periods_x10(1, n, false), period_x1000);
    }
    i2c_print("i2c.probe", 1, i2c_best<H>(i2c_peer_addr, 0, 0, speed), i2c_periods_x10(0, 0, false), period_x1000);
    i2c_print("i2c.probe.nack", 0, i2c_best<H>(i2c_nobody, 0, 0, speed), i2c_periods_x10(0, 0, true), period_x1000);
    i2c_print("i2c.write.readdr", 1, i2c_best<H>(i2c_peer_addr, 1, 0, speed, true), i2c_periods_x10(1, 0, false),
              period_x1000);
    return period_x1000;
}

/// The engines' ops at one speed, every Request naming `dma`, on the
/// period the pump's group measured.
void i2c_engined_group(I2cSpeed speed, uint32_t period_x1000) {
    constexpr I2cEngine dma = I2cEngine::dma;
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{16}, uint8_t{255}}) {
        i2c_print("i2c.read.dma", n, i2c_best<I2cEngined>(i2c_peer_addr, 0, n, speed, false, dma),
                  i2c_periods_x10(0, n, false), period_x1000);
    }
    i2c_print("i2c.wr.dma", 16, i2c_best<I2cEngined>(i2c_peer_addr, 1, 16, speed, false, dma),
              i2c_periods_x10(1, 16, false), period_x1000);
    for (const uint8_t n : {uint8_t{3}, uint8_t{16}, uint8_t{255}}) {
        i2c_print("i2c.write.dma", n, i2c_best<I2cEngined>(i2c_peer_addr, n, 0, speed, false, dma),
                  i2c_periods_x10(n, 0, false), period_x1000);
    }
}

/// A tenure of tx_len + rx_len on host H under `engine`: one warm run thrown
/// away, then the least core cycles (start() and the two vectors) of five -
/// the figure the cost lines compare, where i2c_best() keeps the shortest
/// wall; exact only if every run was.
template <typename H>
I2cOp i2c_least_core(uint8_t tx_len, uint8_t rx_len, I2cSpeed speed, I2cEngine engine) {
    bool exact = i2c_once<H>(i2c_peer_addr, tx_len, rx_len, speed, engine).exact;
    I2cOp best{};
    for (uint8_t run = 0; run < 5u; ++run) {
        const I2cOp o = i2c_once<H>(i2c_peer_addr, tx_len, rx_len, speed, engine);
        exact = exact && o.exact;
        if (run == 0u || o.start_cycles + o.s.isr < best.start_cycles + best.s.isr) {
            best = o;
        }
    }
    best.exact = exact;
    return best;
}

/// THE TWO ENGINES' COST TO THE CORE, the figures a program names its
/// engine by: one read on the engined host, its `engine` field the only
/// change between I2cEngine::interrupt (the pump) and I2cEngine::dma (the
/// engines), each side's core cycles start() plus the host's vector plus
/// the DMA line's (the meters' sum; the core's own exception entry and
/// return are outside it, and so is the tick, which the busy figure
/// counts), the least of five (i2c_least_core()), for a read and for a pure
/// write. Then the fit: the pump's F and b from its tenures of 16 and 255
/// (core = F + b x n), the engines' E their tenure of 16, and the shortest
/// length of the list from which `dma` costs the core fewer cycles at every
/// longer one. A write of one or two stays on the pump under `dma`.
template <size_t count>
void i2c_cost_of_engines(I2cSpeed speed, bool write, const uint8_t (&lens)[count], uint8_t k16) {
    const uint8_t k255 = static_cast<uint8_t>(count - 1u);
    uint32_t pump[count] = {};
    uint32_t eng[count] = {};
    uint8_t first_cheaper = 0;
    bool exact = true;
    for (uint8_t k = 0; k < count; ++k) {
        const uint8_t n = lens[k];
        const uint8_t tx_len = write ? n : uint8_t{0};
        const uint8_t rx_len = write ? uint8_t{0} : n;
        const I2cOp p = i2c_least_core<I2cEngined>(tx_len, rx_len, speed, I2cEngine::interrupt);
        const I2cOp e = i2c_least_core<I2cEngined>(tx_len, rx_len, speed, I2cEngine::dma);
        exact = exact && p.exact && e.exact;
        pump[k] = p.start_cycles + p.s.isr;
        eng[k] = e.start_cycles + e.s.isr;
        print(serial, "  i2c.cost ", write ? "write" : "read", " n=", n, " at ", i2c_speed_hz(speed) / 1000u, " kHz: interrupt start ",
              p.start_cycles, " + vectors ", p.s.isr, " (", p.s.irq, " irq) = ", pump[k], "; dma start ",
              e.start_cycles, " + vectors ", e.s.isr, " (", e.s.irq, " irq) = ", eng[k], "; dma - interrupt ",
              static_cast<int32_t>(eng[k] - pump[k]), (p.exact && e.exact) ? "" : "  MISMATCH", crlf);
    }
    // The shortest length of the list from which `dma` is the cheaper at
    // that length and at every longer one.
    for (uint8_t k = count; k != 0u && eng[k - 1u] < pump[k - 1u]; --k) {
        first_cheaper = lens[k - 1u];
    }
    // b in hundredths of a cycle a byte, from the tenures of 16 and 255.
    const uint32_t b_x100 = (pump[k255] - pump[k16]) * 100u / (255u - 16u);
    const int32_t f = static_cast<int32_t>(pump[k16]) - static_cast<int32_t>(b_x100 * 16u / 100u);
    i2c_all_exact = i2c_all_exact && exact;
    print(serial, "  i2c.engines ", write ? "write" : "read", " at ", i2c_speed_hz(speed) / 1000u, " kHz: E=", eng[k16], " F=", f, " b=",
          b_x100 / 100u, '.', b_x100 % 100u / 10u, b_x100 % 10u, " a byte; dma costs the core less from n=",
          first_cheaper, first_cheaper == 0u ? " (never in the list)" : "", exact ? "" : "  MISMATCH", crlf);
}

void ti_i2c() {
    i2c_mode = I2cMode::pump;   // before init(): a stale pending line lands in the idle engine
    const bool host_ok = I2cPump::init(clock);
    for (uint16_t i = 0; i < 256u; ++i) {
        i2c_out[i] = static_cast<uint8_t>(0x11u + 3u * i);
    }
    // One serve a speed, its lines inside it, the rest of it waited out
    // so the far end's command channel is back for the next.
    constexpr uint16_t serve_ms = 3000;
    print(serial,
          rp2350pair::board_a ? "  I2C0 hosts on GP16 (SDA) / GP17 (SCL); the WeAct RP2040's twi_peer serves "
                              : "  I2C0 hosts on GP36 (SDA) / GP37 (SCL); the WeAct RP2040's twi_peer serves ",
          hex(i2c_peer_addr),
          " for ", serve_ms, " ms a speed, every read answered ", hex(i2c_seed), "; ", hex(i2c_nobody),
          " is nobody. init: host=", host_ok, crlf);
    bool ran = host_ok;
    i2c_all_exact = true;
    for (const I2cSpeed speed : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        if (!ran || !far_serve(serve_ms)) {
            print(serial, "  NO FAR END: nothing answered the serve command on ", hex(twilink::command_addr),
                  " - the partner must run twi_peer", crlf);
            ran = false;
            break;
        }
        const uint32_t s0 = Ticker::ticks();
        const uint32_t period = i2c_group<I2cPump>(speed);
        i2c_mode = I2cMode::none;
        I2cPump::release();
        i2c_mode = I2cMode::engined;
        (void)I2cEngined::init(clock);
        i2c_engined_group(speed, period);
        // The reads' list and the writes', each ending at 255, the fit's two
        // points named; the writes' closer around the sixteen a FIFO holds.
        constexpr uint8_t read_lens[] = {1, 2, 3, 4, 8, 9, 12, 16, 64, 255};
        constexpr uint8_t write_lens[] = {1, 2, 3, 4, 8, 12, 13, 14, 15, 16, 17, 32, 64, 255};
        static_assert(read_lens[7] == 16u && write_lens[9] == 16u);
        i2c_cost_of_engines(speed, false, read_lens, 7);
        i2c_cost_of_engines(speed, true, write_lens, 9);
        i2c_mode = I2cMode::none;
        I2cEngined::release();
        i2c_mode = I2cMode::pump;
        (void)I2cPump::init(clock);
        print(serial, "  the serve's lines took ", Ticker::ticks() - s0, " ms of its ", serve_ms, crlf);
        // The rest of the serve and 100 ms, on the tick the serve was
        // counted on; bounded on the ruler 100 ms past that, a give-up
        // ending the run (the far end's command channel would not be back).
        if (!wait_until<Ruler>([s0] { return Ticker::ticks() - s0 >= serve_ms + 100u; },
                               (serve_ms + 200u) * 1000u)) {
            ran = false;
            break;
        }
    }
    bench.verdict("ran: the far end served every speed, every line's status and bytes as it "
                  "serves them",
                  ran && i2c_all_exact);
    i2c_mode = I2cMode::none;
    I2cPump::release();
}

void tc_cold() {
    xip_cold = !xip_cold;
    print(serial, "  every timed run of letters d, e, u and i now reads ", xip_cold ? "COLD" : "warm",
          xip_cold ? " (the XIP cache invalidated before it)" : "", crlf);
    bench.verdict("ran", true);
}

void banner() {
    print(serial, crlf, bench_image, " - drivers ", std::is_same_v<HotPath, InRam> ? "InRam" : "InFlash",
          ", vectors in ", vectors_in_sram ? "SRAM" : "the flash", xip_cold ? ", COLD" : "", crlf);
    identity();
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
//
// ONE NAME, BOTH ARCHITECTURES (the file header), each vector with its
// meter's stamps around the driver's ISR body.
extern "C" void isr_uart0() {
    uart_meter.enter();
    (void)Serial::isr();
    uart_meter.leave();
}
extern "C" void isr_systick() {
    tick_meter.enter();
    brio::Ticker::tick();
    if (tick_stretch != 0u) {
        // Letter e's proof: a handler longer than eight frame times.
        const uint32_t t0 = Ruler::now();
        while (Ruler::now() - t0 < tick_stretch) {
        }
    }
    tick_meter.leave();
    // THE OWNER'S POLL, a TimeEvent's worth: under the receive engine no
    // vector ends a burst on this block (pl011/uart.hpp's dma_isr()), so
    // the burst edge of letter u's engined op is harvest() asked once a
    // tick. OUTSIDE harvest()'s stated context (main only), and safe here
    // for what this one program does: harvest() runs its whole body under
    // the family's critical section, so the tick cannot land inside the
    // main loop's own harvest(); this handler is an interrupt body, over
    // which no other handler nests on any platform brio runs on
    // (docs/design/kernel.md, section 1), so the DMA line's completion cannot land inside
    // this harvest() either; and the ring's consumer side stays main's.
    // A program with a preemptive kernel, or the transport on the other
    // core, keeps harvest() in main context.
    if (loop_mode == LoopMode::rx_engined && RxEngined::harvest()) {
        edge_at = Ruler::now();
        edge_count = edge_count + 1u;
    }
}
extern "C" BENCH_VECTOR void isr_uart1() {
    loop_meter.enter();
    bool edge = false;
    switch (loop_mode) {
        case LoopMode::tx_plain: edge = TxPlain::isr(); break;
        case LoopMode::tx_engined: edge = TxEngined::isr(); break;
        case LoopMode::rx_plain: edge = RxPlain::isr(); break;
        case LoopMode::rx_engined: edge = RxEngined::isr(); break;
        default:
            // Nothing of ours is up: silence the line rather than re-enter
            // for ever on a condition nobody clears.
            brio::Irq::disable(Pl011<1>::irq());
            break;
    }
    loop_meter.leave();
    if (edge) {
        edge_at = Ruler::now();
        edge_count = edge_count + 1u;
    }
}
extern "C" BENCH_VECTOR void isr_dma_0() {
    dma_meter.enter();
    bool edge = false;
    switch (loop_mode) {
        case LoopMode::tx_engined: (void)TxEngined::dma_isr(); break;
        case LoopMode::rx_plain: (void)RxPlain::dma_isr(); break;
        case LoopMode::rx_engined: edge = RxEngined::dma_isr(); break;   // a run's completion
        default: break;
    }
    if (edge) {
        edge_at = Ruler::now();
        edge_count = edge_count + 1u;
    }
    spi_irq_at = Ruler::now();
    if (spi_live && Spi::dma_isr()) {
        spi_done = true;
    }
    if ((Paced::service() & Paced::flag_complete) != 0u) {
        (void)Paced::complete();
        paced_done = true;
    }
    if (i2c_mode == I2cMode::engined && I2cEngined::dma_isr()) {
        i2c_status = I2cEngined::status();
        i2c_done = true;
    }
    dma_meter.leave();
}
extern "C" BENCH_VECTOR void isr_i2c0() {
    i2c_meter.enter();
    bool edge = false;
    switch (i2c_mode) {
        case I2cMode::pump:
            edge = I2cPump::isr();
            if (edge) { i2c_status = I2cPump::status(); }
            break;
        case I2cMode::engined:
            edge = I2cEngined::isr();
            if (edge) { i2c_status = I2cEngined::status(); }
            break;
        default:
            // Nothing of ours is up: silence the block, not the line, so
            // that the next init() finds it as it left it.
            DwApbI2c<0>::interrupts_only(0);
            break;
    }
    if (edge) {
        i2c_done = true;
    }
    i2c_meter.leave();
    const uint32_t sum = i2c_meter.cycles();
    if (sum - i2c_isr_sum > i2c_isr_max) {
        i2c_isr_max = sum - i2c_isr_sum;
    }
    i2c_isr_sum = sum;
}
/// SPI0's own line, an entry counted by its meter (letter e prints the
/// count): the engined host's second vector - a block on its engines arms
/// the receive overrun here, and its error_isr() ends such a block - and for
/// anyone else the sources masked.
extern "C" BENCH_VECTOR void isr_spi0() {
    spi_meter.enter();
    if (spi_live) {
        if (Spi::error_isr()) {
            spi_done = true;
        }
    } else {
        brio::Pl022<0>::interrupts(brio::SpiInterrupt::all, false);
    }
    spi_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool mtime_ok = brio::Mtime::start(clock);   // delay_us's ruler, on both halves
    const bool ruler_ok = Ruler::Counter::init(clock);
    Ruler::Counter::source(brio::TimerSource::sysclk);
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool dma_ok = brio::Dma::init();
    brio::enable_interrupts();

    bench.letter('r', "the ruler's self-check and the instrument's cost", tr_ruler);
    bench.letter('m', "memcpy and memset against the load/store floor", tm_memory);
    bench.letter('p', "a print through the console at its rate", tp_print);
    bench.letter('t', "the tick's floor: one second of idle", tt_tick);
    bench.letter('d', "the DMA: copy, fill, a paced block, the SPI engines", td_dma);
    bench.letter('e', "the SPI host above the wire: the polled loop, a request's price", te_host);
    bench.letter('u', "the serial transport on UART1's own loop: tx, rx, the edge", pair::guarded<bench, clock, tu_uart>);
    bench.letter('i', "the I2C host above the wire, against the partner's twi_peer: a tenure's price",
                 pair::guarded_peer<bench, clock, ti_i2c>, false);
    bench.letter('c', "toggle COLD: every timed run of d, e, u, i after an XIP invalidate", tc_cold, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL150" : "FAILED",
                    " mtime=", mtime_ok ? "1us" : "FAILED", " ruler=",
                    ruler_ok ? "clk_sys" : "FAILED", " tick=", tick_ok ? "1kHz" : "FAILED",
                    " dma=", dma_ok ? "released" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        brio::disable_interrupts();
        if (!Serial::rx_pending()) {
            Idle::idle();
            continue;
        }
        brio::enable_interrupts();
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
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
