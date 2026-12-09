// test_x035_rubato_link - the bench suite of the SPI and UART stacks of the
// CH32X035 under Rubato, the preemptive kernel (kernel/rubato.hpp):
// util/spi_bus.hpp's arbiter over ch32x035/spi.hpp's SpiHost and its DMA
// engines, and util/line_reader.hpp's LineReader over ch32x035/usart.hpp's
// Uart and its receive engine, run against the desk's CH32V006F8U6 and its
// unchanged instruments (ch32v00x/src/apps/spi_peer.cpp, usart_peer.cpp)
// while an object of the highest priority preempts them at moments the
// traffic does not choose. Every verdict is the traffic judged byte-exact,
// as test_x035_spi's and test_x035_usart's two-board letters judge it;
// nothing here changes a driver or a service.
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp)
// that runs inside the kernel it tests, as test_x035_rubato does: the
// program is one Rubato pack of seven objects - Pressure, LineSink, Client,
// SpiArb, Minor, LinePort and Console, from the highest priority down - and
// everything of it that names no register, the pack, the passes, the
// numbered lines, the window client and the UART legs, is the link suites'
// shared body (avrxt/src/apps/rubato_link.hpp, whose header describes each
// object and the passes). What is this chip's is here, each choice from
// the reference manual's chapters (RM 16 the SPI, RM 14 the USART, RM 9
// the DMA, RM 12 the timer) and the driver headers:
//
//   THE SPI HOST. SPI1 on its one column of this package (SCK PA5, MISO
//   PA6, MOSI PA7, the select PA4 a GPIO the Request carries; the peer's
//   is its hardware NSS input), the DMA engines on the instance's own two
//   channels (RM 9.2.3: 2 receives, 3 transmits), half-word beats for
//   16-bit frames, the driver's default placement (InFlash). NO FIFO
//   (16.2.2): one buffer each way, so the polled receive loop keeps one
//   frame in flight at every rate (spi.hpp, SpiHost's comment). A request
//   names the engine that runs it (docs/design/spi-bus.md): POLLED, the
//   loops inside start(), or DMA, the engines at any length - and a 16-bit
//   request at an odd address naming the engines is refused (RM 9.3.6: a wide
//   access ignores the low address bit), so the 16-bit windows from an odd
//   address are polled. So the POLLED LOOP is a window of 8 frames in either
//   width, the ENGINES a window of 32 byte frames, and a window of 5 byte
//   frames on the engines is the ladder's short one, on them at every rung.
//   The polled loop runs inside the arbiter's
//   dispatch: a dispatch above the arbiter holds it off for its whole
//   length, and a 3000-cycle preemption outlasts a frame at /64 and faster.
//   One frame in flight: the clock waits for the read, so that is a gap on
//   the bus and the bound on lost frames is ZERO in every pass.
//   THE ANSWER MODE. The CH32V006's client answers with CPOL = 1 only
//   (its RM 16.2.3; measured, docs/ch32v00x/spi.md: in modes 0 and 1 a
//   window whose first answer bit is 1, the host's MOSI low at the select's
//   fall, slips one bit at both ends), so it serves spi_link's ack, nak,
//   ident and report windows in mode 3, the protocol's alternate answer
//   mode. The shared body's rendezvous finds it so (its need_peer(): a
//   ping in mode 0 fails, the next in mode 3 is answered) and clocks every
//   answer window in mode 3 from there; the command windows stay mode 0,
//   where that client only listens. Every data window is clocked with
//   CPOL = 1: the matrix (o) in modes 2 and 3, the ladders (p) and the
//   arbiter's window (w) in mode 3, the shared body's data mode as this
//   suite's LinkTraits names it.
//   THE UART. USART4 on its default column, PB0 (TX) and PB1 (RX), both
//   engines on the port's channels (RM 9.2.3: 1 transmits, 8 receives) - the
//   receive engine a circular ring of 2048 over the whole storage, never
//   re-armed, the port told at the idle line, at RXNE for a one-frame burst
//   and at the half and full marks of a lap; the transmit engine a block a
//   contiguous run of the ring, write_bulk() pumping it once
//   (docs/ch32x035/usart.md). No receiver time-out on this block. The
//   port's placement the default, InFlash.
//   THE CLOCK. This chip has one clock root, the 48 MHz HSI; the far chip
//   runs 48 MHz from its own HSI's PLL, its WeAct board fitting no crystal
//   (a crystal doubled on a board that fits one). Both divide 48 MHz by one
//   divisor at every rate (BRR 104 at 460800, 52 at 921600), so the two
//   rates differ by the two clocks' ratio alone - which the UART key
//   measures before its legs (x035_link_dut.hpp's calibrate(): the far chip
//   times 3999 gapless frames of this end at 1 Mbaud against its own clock)
//   and judges against the slack the echo has (letters t and v below).
//   THE DMA RELEASE CONTRACT (docs/ch32x035/dma.md, "A released
//   requester"): a raised request outlives its peripheral's release unless
//   the block is reset - so every hand of USART4 between the polled
//   command channel and the Uart task goes through a reset: the command
//   path's u4_open() pulses it before it programs the port, task_up() pulses
//   it with the TX pad parked high across it, and the Uart's init() starts
//   from it; Uart::release() gates the block with no reset. The SPI host raises
//   its requests around the engines and nowhere else (spi.hpp), and letter
//   i reads every channel the image uses disabled and every request enable
//   clear.
//   THE PRESSURE. TIM2's update interrupt, 16 bits on HCLK = 48 MHz at
//   prescaler 0: 97 / 193 / 389 us are 4656 / 9264 / 18672 counts. Its
//   dispatch, a 3000-cycle spin, road 1 (180 to 182 cycles with the
//   scheduler in SRAM, 372 from the flash: docs/ch32x035/platform.md)
//   and the way back,
//   is shorter than the shortest period's 4656 cycles, so no tick finds the
//   last one still queued; at 97 us x 3000 it takes 64 % of the core.
//   TIM2's update request is DMA channel 2's row (dma_engine.hpp), the SPI's
//   receive channel, its channel 3 compare channel 1's (USART4's transmit)
//   and its trigger and COM requests channel 8's (USART4's receive ring):
//   every DMA enable of DMAINTENR (bits 8 to 14, 12.4.4) stays clear, and
//   letter i reads them clear.
//   THE RULER. The kernel ticker's composed cycles() (the tick count and
//   the STK counter's position, ch32x035/ticker.hpp), which the shared
//   body's passes and spans need monotone across a tick; spin() reads the
//   STK counter bare, one load, the restart at the compare folded in.
//   THE PLACEMENT. This image runs the scheduler path from SRAM, the
//   project's default (`// build: scheduler` absent):
//   test_x035_rubato_link_flash is the same source with the path in the
//   flash. What the release map shows the compiler carried into SRAM with
//   activate() is the platform page's ("The drivers under the preemptive
//   kernel", docs/ch32x035/platform.md).
//   THE UART KEY'S COMMAND CHANNEL. USART4 polled at 115200 between legs
//   through x035_link_dut.hpp's reviewed helpers: a character every 87 us,
//   4156 cycles of this end's HSI (some 2600 ppm slow of a crystal,
//   test_x035_usart letter j), into a receiver whose DATAR holds one
//   frame (ch32x035/usart.hpp), so a reply's character is lost when two
//   of the helpers' reads of STATR lie farther apart than that. The
//   longest such gap is a preemption of the Console by Pressure's
//   3000-cycle tick - its vector, road 1, the dispatch and the way back.
//   Measured by an instrumented copy of the helpers (every gap between two
//   reads binned, the instrument's own turn of the loop, 116 to 132
//   cycles, inside each): with the scheduler path in SRAM at most 4122
//   cycles, under the character, no character lost; from the flash up to
//   4788 (one of 9020 in eight runs), 16551 to 22641 gaps a run over the
//   character and 20 to 33 characters overrun. A character lost from a
//   query's reply is the helpers' own retry's (the peer answers again);
//   one lost from an ACTION's ack leaves the peer acting while this end
//   retries into it, so ul::peer_act() waits that action's bound out
//   before commanding again (its comment has the arithmetic).
//   THE SUPPLY at boot: the voltage detector at 3.0 V (pwr.hpp); an image
//   that would drive a link pad from a sagging rail registers no letter
//   and says so.
//
// THE WIRES, fixed on the desk (docs/boards/weact-ch32x035f8.md,
// docs/boards/weact-ch32v006f8.md; test_x035_spi's and test_x035_usart's
// pair, two WeAct boards):
//   SPI    X035 PA5 - V006 PC5 (SCK), PA7 - PC6 (MOSI), PA6 - PC7 (MISO),
//          PA4 - PC0 (the select, the V006's SPI1 on column 1)
//   UART   X035 PB0 (USART4 TX) -> V006 PD3 (USART2 RX, column 3), X035
//          PB1 <- V006 PD2
// Key z runs letter i
// alone, whatever image the peer board runs. The SPI letters, key y
// (util/testbench.hpp, "A second set"), want the peer running `spi_peer`,
// each proving it first (a ping spi_peer alone acknowledges, the shared
// body's sl::peer_answers()); the UART ones, by name, want `usart_peer`,
// each pass proving it by usart_link's ping (ul::ensure()). The two peers
// are two images, which is why the UART letters are in neither key. NOTHING LIT: no letter drives PA0, the project's
// LED pad, or PB12, the WeAct board's LED.
//
// The letters (z: i; y: n o p w, then i; t u v by name), each of y and t u v run as seven passes
// (the shared body's control and six pressures):
//   n  the peer's command channel through the arbiter: a ping, ident (the
//      sanity byte, the CH32V006's kind 0x06 and its label), and ten more
//      pings, every frame on the engines at /256 = 187.5 kHz and its answer
//      decoded by the Client.
//   o  the matrix on the DMA engines (32 frames a window at /32 = 1.5 MHz,
//      against the peer's DMA serve): modes 2 and 3 in 8- and 16-bit frames,
//      LSb first in both widths, and a bit-order mismatch as an exact
//      two-way reversal - byte-exact at both ends; the data windows' bytes
//      over their cycles printed against the control's. Modes 0 and 1 are
//      not in it: the CH32V006's client answers with CPOL = 1 only (THE
//      ANSWER MODE above).
//   p  the ladders through the arbiter, every BR code from /256 to /2: the
//      POLLED LOOP in 16-bit frames (8, from an odd address) and in byte
//      frames (8), FIVE FRAMES ON THE ENGINES (on them at every rung, which
//      way each rung took counted at the DMA vector) and the DMA ENGINES (32
//      byte frames),
//      against the peer's DMA serve, in mode 3. Judged to /2 = 24 MHz,
//      table 3-19's ceiling for both roles, where test_x035_spi's ladder
//      judges both host paths in byte frames. In the control and under
//      pressure alike every rung is byte-exact on every path.
//   w  the arbiter under pressure: the Client above it (20 requests of 6
//      frames, two outstanding, on the engines), Minor below it (10 POLLED
//      requests of 8 frames, one outstanding: the polled loop) and, in a
//      pressure pass, Pressure itself (8
//      requests of 1 frame on the engines, one outstanding), all at
//      /32 = 1.5 MHz in mode 3 inside ONE select window the letter holds -
//      the peer's exchange is one burst - of constant frames. THE RATE IS w's OWN (the
//      shared body's LinkTraits): at /32 a byte frame is 256 cycles, and a
//      preemption of the polled loop is a gap on the bus. Every reply to its requester in its order, every one
//      spi_ok, nothing rejected, the per-bus timeout never firing, the peer
//      counting every frame exact.
//   i  dark: every object idle, TIM2 stopped with its line quiet and its
//      DMA requests off, no time event armed, the SPI host idle with the
//      select high, its requests down and both its channels with nothing
//      left to move (disabled, or enabled with a count of zero: this
//      controller's EN stands after a completed block, docs/ch32x035/dma.md,
//      and the engines' next start clears it), the
//      link port given back (gate closed, pads not outputs, both channels
//      disabled), the LED's pad not an output, the ceiling the Console's
//      own.
//   t  the UART, received: numbered, checked lines written by the Console
//      and turned around by the peer's ECHO at 460800 and 921600, assembled
//      by the LineReader from the receive engine's ring and lent to
//      LineSink: 200 lines a leg, none lost, none out of order, none
//      corrupt, the port's own counters (ring overruns, ORE, FE, PE, NE, DMA
//      faults, line overflows, torn lines) zero, and the peer's count of the
//      bytes it echoed exact. The echo is a polled loop with no FIFO
//      (usart_peer.cpp's run_receive: DATAR read at RXNE, written back at
//      TXE), so it holds two characters of a writer's lead. THE PREMISE,
//      judged first: a lead of L ppm builds L x N / 10^6 characters over N,
//      and a leg is at most 200 lines of 72 = 14400 characters, so the echo
//      holds any lead under 2 / 14400 = 138 ppm, less the lead's wander
//      between its measurement and the leg: up to 454 ppm against a crystal
//      peer (this end's HSI alone: two blasts back to back -454 to +314 ppm
//      apart, docs/ch32x035/usart.md and test_x035_usart's judge_span()), so
//      a lead under -316 ppm - the HSI measured some 2300 to 3000 ppm SLOW
//      of a crystal, the echo never backing up - and up to 1100 ppm against
//      an RC peer (two oscillators wandering), so a lead under -962 ppm
//      there. A lead over
//      the bound is the pair's, not the stack's: the echo legs decline with
//      it printed. On the WeAct pair this end runs 0.35 to 0.54 % FAST of
//      the far HSI, and t and v decline.
//   u  the UART, sent: 300 numbered lines back to back through write_bulk()
//      and the transmit engine into the peer's SINK at 460800 and 921600,
//      judged by the peer's report - the bytes counted, their 16-bit sum,
//      FE, PE and ORE zero - and the wire's time printed against the
//      control's.
//   v  the loan under preemption: t's leg at 921600 with LineSink spinning
//      6000 cycles a line, so Pressure lands inside the borrower's dispatch,
//      and the lines STREAMED - line k written once line k - 20 is back - so
//      that the writer may run ahead of the echo (on this core it does not:
//      the receive side above the writer takes most of a line's wire time,
//      each line goes out as its own burst and the port is told at its idle
//      line; the print of USART4's vector entries shows it, and
//      docs/ch32x035/platform.md has the figures): every line exact, every
//      line lent alone (the sink's queue
//      empty at its entry, the sink never nested in itself), the two
//      buffers strictly alternating, and the lender never reading what the
//      borrower wrote over. The window keeps at most 20 lines of 72 = 1440
//      characters outstanding, inside the ring's 2048, whatever the core's
//      load. t's premise judged first. A pressure pass judges that Pressure
//      landed inside the borrower at least once: the sink's dispatches add
//      up to 200 x 6000 = 1.2 M cycles at least, 64 ticks of the longest
//      period (18672 cycles) on average, so a pass with none has a chance of
//      e^-64.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>
#include <variant>

#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/pwr.hpp"
#include "ch32x035/schedule.hpp"
#include "ch32x035/spi.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/tim.hpp"
#include "ch32x035/usart.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/post.hpp"
#include "kernel/rubato.hpp"
#include "kernel/time_event.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADERS ARE SHARED, NOT COPIED: the far board's two
// instruments compile the same files.
#include "../../../avrxt/src/apps/spi_link.hpp"
#include "../../../avrxt/src/apps/usart_link.hpp"

/// The one clock root, the HSI undivided: HCLK = 48 MHz, every bus's.
using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = Ch32x035RubatoPlatform<>;
constexpr uint32_t core_hz = SysClock::hz;
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// The composed cycle count: monotone across the ticker's restart, a
/// difference exact under 2^32 cycles (89 s at 48 MHz) - the shared
/// body's ruler, and util/test_wait.hpp's for the link helpers' waits.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// The STK counter's period: it counts HCLK and restarts at the ticker's
/// compare every millisecond.
constexpr uint32_t stk_period = SysClock::hz / Ticker::ticks_per_second;

/// A busy wait of `cycles` HCLK cycles: the STK counter read bare, one
/// load a turn, the restart folded in, for a span under half a period; the
/// composed count for a longer one. A preemption longer than a period only
/// lengthens a bare spin.
void spin(uint32_t cycles) {
    if (cycles < stk_period / 2u) {
        const uint32_t t0 = stk()->CNTL;
        for (;;) {
            const uint32_t t = stk()->CNTL;
            const uint32_t d = t >= t0 ? t - t0 : t + stk_period - t0;
            if (d >= cycles) {
                return;
            }
        }
    }
    const uint32_t t0 = Ticker::cycles();
    while (Ticker::cycles() - t0 < cycles) {
    }
}

// ---- the console -------------------------------------------------------------------

/// USART2 on PA2/PA3, the probe's serial, ENGINE-FREE (its channels, 6 and
/// 7, stay unused).
using Serial = Uart<2, P, 64, 128>;
constexpr Serial serial;
TwoKeyTestBench<Serial, 'y'> bench;

// ---- the SPI link ------------------------------------------------------------------

using SpiS = Spi<1>;
/// The instance's own channels, the element a half-word: 16-bit frames ride
/// the engines one DATAR access a frame.
using TxEngine = DmaTxEngine<SpiS::dma_tx_channel, uint16_t>;
using RxEngine = DmaRxEngine<SpiS::dma_rx_channel, uint16_t>;
using Host = SpiHost<1, spi1_default_pins, TxEngine, RxEngine>;
using CsPin = Pin<'A', 4>;
/// The command channel's SCK: /256 of HCLK = 187.5 kHz, 43 us a character
/// (test_x035_spi's link_clock).
constexpr SpiClock link_clock = SpiClock::div256;
constexpr const char* bus_clock_name = "HCLK";

// ---- the UART link -----------------------------------------------------------------

using U4 = Usart<4>;
using Tx4 = Pin<'B', 0>;
using Rx4 = Pin<'B', 1>;
using LinkRxEngine = DmaRxEngine<usart_dma_rx_channel(4)>;
using LinkTxEngine = DmaTxEngine<usart_dma_tx_channel(4)>;
/// A receive ring of 2048: letter v's half lap of 1024 (the file header).
using LinkPort = Uart<4, P, 2048, 256, UartFormat{}, LinkTxEngine, LinkRxEngine>;
using LinkRxChannel = DmaChannel<usart_dma_rx_channel(4)>;
using LinkTxChannel = DmaChannel<usart_dma_tx_channel(4)>;
/// The Uart task owns USART4's vector and its two channels only while a leg
/// runs.
volatile bool link_live = false;
/// The leg's vector entries, USART4's (the idle line, a burst's first frame,
/// the errors) and its two channels' (the ring's half and full marks, a
/// transmit block's end), counted from task_up(): where the port was told.
volatile uint32_t link_irq_entries = 0;
volatile uint32_t link_dma_entries = 0;

/// What a leg's transport counted, read after the leg (init() clears them).
struct PortCounters {
    uint16_t ring_overruns = 0, ore = 0, fe = 0, pe = 0, ne = 0, dma_faults = 0;
    bool clean() const {
        return ring_overruns == 0u && ore == 0u && fe == 0u && pe == 0u && ne == 0u && dma_faults == 0u;
    }
};

// ---- the pressure's clock ----------------------------------------------------------

using Pulse = Tim<2>;
static_assert(tim_clock_hz(SysClock{}) == SysClock::hz, "TIM2 counts HCLK at this clock");
constexpr uint32_t pulse_per_us = SysClock::hz / 1'000'000u;
static_assert(389u * pulse_per_us - 1u <= 0xFFFFu, "the longest period fits TIM2's 16 bits");
constexpr const char* pressure_name = "TIM2";
constexpr const char* peer_name = "the CH32V006F8U6";

// THE LINK'S REVIEWED HELPERS (the UART key's command channel), in their
// own namespace, every call qualified: the shared body below has helpers of
// its own (a wait_until() and a wait_ms() of the kernel's among them).
#include "x035_link_dut.hpp"

/// Letter w's rate and Pressure's length on this host (the file header):
/// /32, one frame in flight, and a request of one frame on the engines; and
/// the data windows' mode.
struct LinkTraits {
    static constexpr SpiClock w_rate = SpiClock::div32;
    static constexpr uint8_t w_press_len = 1;
    /// The data windows in mode 3: the CH32V006's client answers with CPOL =
    /// 1 alone (THE ANSWER MODE above), and mode 3 is the mode its answer
    /// windows already run in, so a data window that follows an answer
    /// window changes nothing on the wire; mode 2 would flip CPHA between
    /// them for no measurement mode 3 lacks (the matrix runs both).
    static constexpr SpiMode data_mode = SpiMode::mode3;
};

/// The DMA vector's completions, counted where it posts (the vectors at the
/// end of this file), and the count at the last window's reply: a window
/// that took the engines moves it, one completed inside start() does not.
volatile uint32_t dma_completions = 0;
uint32_t dma_seen = 0;
/// Did the last data window (sl::xrx's) complete at the DMA vector?
bool data_window_dma = false;

// THE TARGET-FREE HALF IS SHARED, NOT COPIED: every family's link suite
// compiles the same body around its own engines.
#include "../../../avrxt/src/apps/rubato_link.hpp"

// =============================================================================
// What the shared body asks of this family
// =============================================================================

void pressure_arm(uint16_t period_us) {
    Pulse::enable(false);
    Pulse::set_count(0);
    (void)Pulse::set_period(static_cast<uint16_t>(static_cast<uint32_t>(period_us) * pulse_per_us - 1u));
    Pulse::clear_flags(Pulse::update_flag);
    Pulse::interrupts(Pulse::update_interrupt, true);
}
void pressure_go() { Pulse::enable(true); }
void pressure_halt() { Pulse::enable(false); }
void pressure_quiet() {
    Pulse::interrupts(Pulse::update_interrupt, false);
    Pulse::clear_flags(Pulse::update_flag);
    Pfic::clear_pending(Pulse::update_irq());
    spin(20'000u);   // the last tick's dispatch, if it was still running
}

uint32_t rx_stream_position() { return LinkRxChannel::count(); }

/// BR's division of HCLK: two to the code plus one (16.3.1).
uint32_t division(SpiClock c) { return 2u << static_cast<uint8_t>(c); }

/// At every window's reply: whether the DMA vector posted a completion
/// since the reply before - the window's own, the windows being one at a
/// time - latched for the data window (the shared body's sl::xrx is its
/// receive buffer, and no other window's): which way the five-frame window
/// went (letter p).
void client_replied() {
    const uint32_t now = dma_completions;
    if (Client::rx == sl::xrx) {
        data_window_dma = now != dma_seen;
    }
    dma_seen = now;
}

PortCounters read_port_counters() {
    PortCounters c{};
    c.ring_overruns = LinkPort::rx_overruns();
    c.ore = LinkPort::hw_overruns();
    c.fe = LinkPort::frame_errors();
    c.pe = LinkPort::parity_errors();
    c.ne = LinkPort::noise_errors();
    c.dma_faults = LinkPort::dma_faults();
    return c;
}

void print_port(const PortCounters& c) {
    print(serial, "ring overruns ", c.ring_overruns, ", ORE ", c.ore, ", FE ", c.fe, ", PE ", c.pe, ", NE ", c.ne,
          ", DMA faults ", c.dma_faults, "; USART4's vector ", link_irq_entries, " entries, its channels' ",
          link_dma_entries);
}

// =============================================================================
// The UART link: usart_link.hpp on USART4 polled, between legs
// =============================================================================

namespace ul {

/// Find the peer: never a hang. A peer never heard in this boot declines
/// the letter (a skip), one gone silent fails it (x035link::need_peer()).
bool ensure() { return x035link::need_peer(); }

/// USART4 let go: reset, gated off, both pads floating.
void release() { x035link::u4_release(); }

bool peer_report(link::Report& r, uint16_t after_ms) { return x035link::peer_report(r, after_ms); }

/// Command an action from command mode, whatever the last leg left (a
/// released port is gated off); peer_act() leaves settle_ms after the
/// ack, the peer opening its window settle_ms + 2 ms after it.
///
/// THE LOST ACK. Under the heaviest pressure from the flash a character
/// of the peer's ack can be overrun (the file header's command channel):
/// the peer then took the action, and the helpers' three tries fall into
/// it. The peer ends an action at most settle_ms + 2 ms plus the action's
/// bound `a.ms` after its ack and is back in command mode at once
/// (usart_peer.cpp, usart_link.hpp's recovery guarantee); the first try's
/// ack lies at least the three tries' 3 x (80 + 70) ms behind this point,
/// so `a.ms` + settle_ms + 2 ms, a tick of each end's millisecond count
/// and a tick's margin from here covers it, and the command is made
/// again, three times in all. The leg then runs whole, judged as any
/// other; each lost ack is printed.
bool peer_act(link::Op op, const link::Params& a) {
    for (uint8_t k = 0;; ++k) {
        (void)x035link::link_command_mode();
        if (x035link::peer_act(op, a)) {
            return true;
        }
        if (k == 2u) {
            return false;
        }
        print(serial, "    the ack lost: the action's bound waited out before the command is made again", crlf);
        x035link::wait_ms(static_cast<uint32_t>(a.ms) + link::settle_ms + 2u + 3u);
    }
}

}  // namespace ul

// =============================================================================
// The Uart task
// =============================================================================

/// The Uart task up at `rate` on USART4, its vectors live: the TX pad
/// parked high (a USART in reset drives its alternate output low), the
/// block's reset pulsed - whatever the command path left in it goes - then
/// the transport's init() and the RX pad's pull-up.
bool task_up(uint32_t rate) {
    Tx4::output(true);
    U4::bus_clock(true);
    U4::reset();
    link_irq_entries = 0;
    link_dma_entries = 0;
    link_live = true;
    if (!LinkPort::init(clock, rate)) {
        link_live = false;
        return false;
    }
    (void)Rx4::input(PinPull::up);
    return true;
}

/// The transport's release(): the vector off, both engines stopped, the
/// gate closed with no reset (usart.hpp, the release contract), the pads
/// released.
void task_down() {
    LinkPort::release();
    link_live = false;
}

// =============================================================================
// n - the peer's command channel
// =============================================================================

/// The far chip's spi_peer: the sanity byte, the CH32V006's kind, its label.
bool far_spi_peer(const spilink::Ident& d) {
    return d.sanity == spilink::ident_sanity && spilink::peer_kind(d.version) == spilink::peer_ch32v00x &&
           d.label[0] == 'V' && d.label[1] == '0' && d.label[2] == '0' && d.label[3] == '6';
}

void tn_peer_link() {
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        const bool there = sl::need_peer();
        spilink::Ident d{};
        const bool got = there && sl::peer_ident(d);
        uint8_t pings = 0;
        for (uint8_t i = 0; there && i < 10u; ++i) {
            if (sl::command(spilink::Op::ping)) {
                ++pings;
            }
        }
        const PassStats st = pass_end(s);
        print_pass(s, st);
        if (got) {
            print(serial, "    peer: label '");
            for (uint8_t i = 0; i < 8u && d.label[i] != '\0'; ++i) {
                print(serial, d.label[i]);
            }
            print(serial, "' sanity=", hex(d.sanity), " fw=", hex(d.version), "; ", pings, " of 10 pings", crlf);
        }
        bench.verdict(pass_label(s), "ident is spi_peer's (the sanity byte), the CH32V006's (0x06xx)",
                      got && far_spi_peer(d));
        bench.verdict(pass_label(s), "ten more frames answered, every one through the arbiter", pings == 10u);
        judge_pressure(s, st);
    }
}

// =============================================================================
// o - the matrix
// =============================================================================

/// The matrix's rate: /32 of HCLK = 1.5 MHz on the engines (32 frames, the
/// buffers aligned).
constexpr SpiClock matrix_rate = SpiClock::div32;

void to_matrix() {
    uint64_t control_bytes = 0, control_cycles = 0;
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!sl::need_peer()) {
            (void)pass_end(s);
            return;
        }
        uint8_t good = 0, total = 0;
        uint32_t bytes = 0, cycles = 0;
        auto one = [&](sl::Exchange e) {
            e.rate = matrix_rate;
            e.count = 32;
            e.seed_a = static_cast<uint8_t>(0x13u + 7u * total);
            e.seed_b = static_cast<uint8_t>(0x57u + 5u * total);
            const sl::Outcome o = sl::run(e);
            ++total;
            if (sl::exact(e, o)) {
                ++good;
                bytes += e.wide ? 64u : 32u;
                cycles += o.cycles;
            } else {
                sl::print_outcome(e, o);
            }
        };
        // Modes 2 and 3 only: the far client answers with CPOL = 1 (the
        // file header).
        for (const uint8_t m : {uint8_t{2}, uint8_t{3}}) {
            for (uint8_t wide = 0; wide < 2u; ++wide) {
                sl::Exchange e{};
                e.cfg.mode = m;
                e.host_mode = static_cast<SpiMode>(m);
                e.wide = wide != 0u;
                one(e);
            }
        }
        for (uint8_t wide = 0; wide < 2u; ++wide) {
            sl::Exchange e{};   // mode 3, LinkTraits::data_mode
            e.cfg.dord = 1;
            e.host_lsb = true;
            e.wide = wide != 0u;
            one(e);
        }
        {
            sl::Exchange e{};   // mode 3, LinkTraits::data_mode
            e.cfg.dord = 1;   // the peer LSb, this end MSb: each end checks the bit reverse
            one(e);
        }
        const bool ping = sl::command(spilink::Op::ping);
        const PassStats st = pass_end(s);
        print_pass(s, st);
        const uint32_t rate_x10 = cycles != 0u
                                      ? static_cast<uint32_t>(static_cast<uint64_t>(bytes) * SysClock::hz / 100u / cycles)
                                      : 0u;
        if (p == 0u) {
            control_bytes = bytes;
            control_cycles = cycles;
        }
        const uint32_t vs = control_cycles != 0u && cycles != 0u && bytes == control_bytes
                                ? static_cast<uint32_t>(control_cycles * 1000u / cycles)
                                : 0u;
        print(serial, "    ", good, " of ", total, " exchanges exact; the data windows carried ", bytes,
              " bytes in ", cycles / cycles_per_us, " us, ", rate_x10 / 10u, ".", rate_x10 % 10u,
              " kB/s (", vs, " permille of the control's rate)", crlf);
        bench.verdict(pass_label(s), "modes 2 and 3 x two widths, LSb first in both, a DORD mismatch: every "
                                     "window byte-exact at both ends on the DMA engines",
                      good == total);
        bench.verdict(pass_label(s), "the command channel still answers after the matrix", ping);
        judge_pressure(s, st);
    }
}

// =============================================================================
// p - the ladders
// =============================================================================

constexpr SpiClock rungs[] = {SpiClock::div256, SpiClock::div128, SpiClock::div64, SpiClock::div32,
                              SpiClock::div16,  SpiClock::div8,   SpiClock::div4,  SpiClock::div2};
constexpr uint8_t rung_count = sizeof rungs / sizeof rungs[0];

enum class Path : uint8_t { polled16, polled8, short8, engines };
const char* path_name(Path p) {
    switch (p) {
        case Path::polled16: return "polled loop, 16-bit";
        case Path::polled8: return "polled loop, 8-bit";
        case Path::short8: return "the engines, 5 frames";
        default: return "DMA engines";
    }
}
bool path_polled(Path p) { return p == Path::polled16 || p == Path::polled8; }
bool path_wide(Path p) { return p == Path::polled16; }
uint16_t path_frames(Path p) {
    return p == Path::short8 ? 5u : p == Path::engines ? 32u : 8u;
}

/// The five-frame rungs that did not take the engines they named.
uint8_t misrouted = 0;

/// A frame's core cycles at code `c`: its bits at SCK = HCLK over two to the
/// code plus one (16.3.1).
uint32_t frame_cycles(SpiClock c, bool wide) {
    return (wide ? 16u : 8u) * division(c);
}

/// The polled rungs that were not exact over the pass: lost frames, whose
/// bound is zero.
uint8_t polled_not_exact = 0;

/// One ladder on one path: every rung byte-exact, each failure's outcome
/// printed.
bool climb(Path path, uint8_t seed) {
    bool all = true;
    for (uint8_t k = 0; k < rung_count; ++k) {
        const SpiClock c = rungs[k];
        sl::Exchange e{};   // in LinkTraits::data_mode, mode 3
        e.rate = c;
        e.polled = path_polled(path);
        e.wide = path_wide(path);
        e.odd = path_wide(path);
        e.count = path_frames(path);
        e.seed_a = static_cast<uint8_t>(seed + 9u * k);
        e.seed_b = static_cast<uint8_t>(seed + 0x40u + 5u * k);
        const sl::Outcome o = sl::run(e);
        const bool ok = sl::exact(e, o);
        if (path == Path::short8 && !data_window_dma) {
            ++misrouted;
            print(serial, "    the five-frame window at /", division(c), " did not end at the DMA vector", crlf);
        }
        if (!ok) {
            print(serial, "    ", path_name(path), " (a frame ", frame_cycles(c, e.wide), " cycles; the window took ",
                  o.cycles, "):", crlf);
            sl::print_outcome(e, o);
            if (path_polled(path)) {
                ++polled_not_exact;
            }
        }
        all = all && ok;
    }
    return all;
}

void tp_ladders() {
    print(serial, "  one frame in flight at every rate on a polled receive; a frame at ", bus_clock_name,
          "/256 is 2048 cycles (8-bit) and 4096 (16-bit), at /64 512 and 1024", crlf);
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!sl::need_peer()) {
            (void)pass_end(s);
            return;
        }
        polled_not_exact = 0;
        misrouted = 0;
        const bool polled16 = climb(Path::polled16, 0x21);
        const bool polled8 = climb(Path::polled8, 0x2D);
        const bool short8 = climb(Path::short8, 0x35);
        const bool engines = climb(Path::engines, 0x43);
        const bool ping = sl::command(spilink::Op::ping);
        const PassStats st = pass_end(s);
        print_pass(s, st);
        print(serial, "    polled rungs not exact over the pass: ", polled_not_exact, " (the bound: 0)", crlf);
        // The polled loop runs inside the arbiter's dispatch, which every
        // dispatch above the arbiter holds off for its whole length. It keeps
        // one frame in flight, so the clock waits for the read and a
        // preemption longer than a frame is a gap on the bus: zero rungs may
        // lose a frame, in the control and under pressure alike.
        bench.verdict(pass_label(s), "THE POLLED LOOP through the arbiter: 8 16-bit and 8 8-bit frames byte-exact both "
                                     "ways at every code to /2, one frame in flight, a preemption longer than a frame "
                                     "a gap on the bus and no frame lost",
                      polled16 && polled8);
        bench.verdict(pass_label(s), "FIVE FRAMES ON THE ENGINES: byte-exact at every code to /2, every rung ended "
                                     "at the DMA vector",
                      short8 && misrouted == 0u);
        bench.verdict(pass_label(s), "THE DMA ENGINES: 32 frames byte-exact at every code to /2", engines);
        bench.verdict(pass_label(s), "the command channel survives the ladders", ping);
        judge_pressure(s, st);
    }
}

// =============================================================================
// w - the arbiter under pressure
// =============================================================================


void tw_arbiter() {
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        const bool pressing = s.period_us != 0u;
        pass_begin(s);
        if (!sl::need_peer()) {
            (void)pass_end(s);
            return;
        }
        const uint16_t frames = static_cast<uint16_t>(w::client_n * w::client_len + w::minor_n * w::minor_len +
                                                      (pressing ? w::press_n * w::press_len : 0u));
        spilink::Params a{};
        a.cfg = spilink::Cfg{.apply = 1, .mode = sl::mode_number(w::mode), .dord = 0,
                             .regime = spilink::regime_buffer_wait};
        a.count = frames;
        a.ms = 2000;
        a.seed_a = w::seed_a;
        a.seed_b = w::seed_b;
        a.pattern = spilink::pattern_fixed;
        const bool acted = sl::peer_act(spilink::Op::exchange, a);
        for (auto& r : w::client_rx) for (uint8_t& b : r) b = w::untouched;
        for (auto& r : w::minor_rx) for (uint8_t& b : r) b = w::untouched;
        for (auto& r : w::press_rx) for (uint8_t& b : r) b = w::untouched;
        w::clear(w::client);
        w::clear(w::minor);
        w::clear(w::press);
        Pressure::outstanding = false;
        const uint8_t rejected0 = SpiArb::rejected_count();
        const uint8_t stale0 = SpiArb::stale_events();
        const uint32_t t0 = Ruler::now();
        bool done = false;
        if (acted) {
            // The window: the mode primed with the select high (a CPOL flip
            // inside an open window is an edge for the client), the 30 us
            // the protocol pays on each side of it. The bus is idle here: no
            // request is outstanding.
            sl::settle();
            Host::prime(w::mode, w::rate);
            CsPin::clear();
            wait_us(30);
            w::live = true;
            w::press_live = pressing;
            post<Client>(Kick{});
            post<Minor>(Kick{});
            done = wait_until(
                [pressing] {
                    return w::client.replies >= w::client_n && w::minor.replies >= w::minor_n &&
                           (!pressing || w::press.replies >= w::press_n);
                },
                2000);
            w::press_live = false;
            w::live = false;
            wait_us(30);
            CsPin::set();
        }
        const uint32_t took = Ruler::now() - t0;
        spilink::Report r{};
        const bool rep = acted && sl::peer_report(r);
        uint16_t host_bad = 0;
        for (auto& row : w::client_rx) for (uint8_t b : row) host_bad = static_cast<uint16_t>(host_bad + (b != w::seed_b));
        for (auto& row : w::minor_rx) for (uint8_t b : row) host_bad = static_cast<uint16_t>(host_bad + (b != w::seed_b));
        if (pressing) {
            for (auto& row : w::press_rx) for (uint8_t b : row) host_bad = static_cast<uint16_t>(host_bad + (b != w::seed_b));
        }
        const uint8_t rejected = static_cast<uint8_t>(SpiArb::rejected_count() - rejected0);
        const uint8_t stale = static_cast<uint8_t>(SpiArb::stale_events() - stale0);
        const PassStats st = pass_end(s);
        print_pass(s, st);
        print(serial, "    ", took / cycles_per_us, " us; Client ", w::client.replies, "/", w::client.posted,
              " replies (", w::client.ok, " ok, ", w::client.out_of_order, " out of order), Minor ",
              w::minor.replies, "/", w::minor.posted, " (", w::minor.ok, " ok, ", w::minor.out_of_order,
              " out of order), Pressure ", w::press.replies, "/", w::press.posted, " (", w::press.ok, " ok, ",
              w::press.out_of_order, " out of order); timeouts ",
              w::client.timeouts + w::minor.timeouts + w::press.timeouts, ", rejected ", rejected, ", stale ", stale,
              "; host bytes wrong ", host_bad, "; peer count ", r.count, " of ", frames, " mism ", r.mism, crlf);
        if (host_bad != 0u) {
            print(serial, "    windows not the peer's:");
            for (uint8_t k = 0; k < w::client_n; ++k) {
                if (!w::complete(w::client_rx[k], w::client_len)) {
                    print(serial, " C", k, "=");
                    for (uint8_t b : w::client_rx[k]) print(serial, hex(b), ",");
                }
            }
            for (uint8_t k = 0; k < w::minor_n; ++k) {
                if (!w::complete(w::minor_rx[k], w::minor_len)) {
                    print(serial, " M", k);
                }
            }
            print(serial, "; peer's first wrong byte ", r.idx, " got ", hex(r.got), crlf);
        }
        const bool all_ok = done && w::client.ok == w::client_n && w::minor.ok == w::minor_n &&
                            (!pressing || w::press.ok == w::press_n);
        bench.verdict(pass_label(s), "every request answered spi_ok, to its own requester, once", all_ok &&
                      w::client.replies == w::client_n && w::minor.replies == w::minor_n &&
                      w::press.replies == (pressing ? w::press_n : 0u));
        bench.verdict(pass_label(s), "every reply in its requester's order (the Client's before its next "
                                     "window starts)",
                      w::client.out_of_order == 0u && w::minor.out_of_order == 0u && w::press.out_of_order == 0u);
        bench.verdict(pass_label(s), "nothing rejected, the per-bus timeout never fired (no spi_timeout, no "
                                     "stale event)",
                      rejected == 0u && stale == 0u && w::client.timeouts == 0u && w::minor.timeouts == 0u &&
                          w::press.timeouts == 0u && w::client.rejected == 0u && w::minor.rejected == 0u &&
                          w::press.rejected == 0u);
        bench.verdict(pass_label(s), "the peer counted every frame exact, and every frame back is the peer's",
                      rep && r.count == frames && r.mism == 0u && host_bad == 0u);
        judge_pressure(s, st);
    }
}

/// The boot's results, printed by the banner.
bool clock_ok = false;
bool tick_ok = false;
bool host_ok = false;
bool supply_ok = false;

// =============================================================================
// i - dark
// =============================================================================

/// A pad's MODE bits (its nibble's low two): 00 is an input.
template <typename Pad>
bool pad_is_output() {
    return (Pad::nibble() & 0x3u) != 0u;
}

using SpiTxChannel = DmaChannel<SpiS::dma_tx_channel>;
using SpiRxChannel = DmaChannel<SpiS::dma_rx_channel>;

/// DMAINTENR's DMA request enables, bits 8 to 14: UDE, CC1DE..CC4DE, COMDE,
/// TDE (12.4.4).
constexpr uint16_t tim_dma_enables = 0x7F00u;

void ti_dark() {
    bench.verdict("every object above the Console idle: every queue empty",
                  Pressure::queue.empty() && LineSink::queue.empty() && Client::queue.empty() &&
                      SpiArb::queue.empty() && Minor::queue.empty() && LinePort::queue.empty());
    bench.verdict("TIM2 stopped, its update interrupt off, its line quiet and none of its DMA requests enabled",
                  !Pulse::enabled() && (Pulse::interrupts() & Pulse::update_interrupt) == 0u &&
                      (Pulse::interrupts() & tim_dma_enables) == 0u && !Pfic::pending(Pulse::update_irq()));
    bench.verdict("no time event is armed (the arbiter's timeout among them)", !TE::next_deadline().has_value());
    // A channel with nothing left to move: disabled, or EN standing after a
    // completed block with its count at zero (docs/ch32x035/dma.md).
    auto spent = [](bool enabled, uint16_t count) { return !enabled || count == 0u; };
    bench.verdict("the SPI host idle with the select high, its DMA requests down and both its channels with nothing "
                  "left to move",
                  !SpiS::busy() && (SpiS::regs().CTLR2 & (spi_txdmaen | spi_rxdmaen)) == 0u &&
                      spent(SpiTxChannel::enabled(), SpiTxChannel::count()) &&
                      spent(SpiRxChannel::enabled(), SpiRxChannel::count()) && pad_is_output<CsPin>() &&
                      CsPin::read());
    bench.verdict("the link port given back: its gate closed, its pads not outputs, both its channels disabled",
                  !Rcc::enabled(U4::bus, usart_gate_for(4)) && !pad_is_output<Tx4>() && !pad_is_output<Rx4>() &&
                      !LinkRxChannel::enabled() && !LinkTxChannel::enabled() && !link_live);
    bench.verdict("the LED's pad PA0 is not an output", !pad_is_output<Pin<'A', 0>>());
    bench.verdict("HCLK from the 48 MHz HSI, the clock task's answer", clock_ok);
    bench.verdict("the ceiling is the Console's and interrupts are enabled",
                  P::ceiling == console_index && P::interrupts_enabled());
}

// =============================================================================
// t, u, v - the UART
// =============================================================================

constexpr uint32_t uart_rates[] = {460'800u, 921'600u};
constexpr uint16_t echo_lines = 200;
constexpr uint16_t sink_lines = 300;

/// The echo's slack over a leg (the file header): two characters over 200
/// lines of 72, less the lead's wander between the premise's measurement
/// and the leg. Against a crystal peer that wander is this end's HSI alone:
/// two blasts back to back read -454 to +314 ppm apart over 252 legs
/// (test_x035_usart's judge_span(), docs/ch32x035/usart.md), the larger
/// side taken. Against an RC peer it is two oscillators: on the WeAct pair
/// two legs back to back read up to 1051 ppm apart (the same comment),
/// taken here as 1100. So only a lead under zero, this end the slower, is
/// held by the echo on either peer.
constexpr int32_t echo_slack_ppm = static_cast<int32_t>(2u * 1'000'000u / (echo_lines * 72u));
constexpr int32_t lead_bound_ppm = echo_slack_ppm - 454;
constexpr int32_t lead_bound_rc_ppm = echo_slack_ppm - 1100;
static_assert(lead_bound_ppm == -316 && lead_bound_rc_ppm == -962, "the file header's arithmetic");

/// THE PREMISE of the echo legs: this end's rate against the far chip's
/// clock, timed by the peer (x035_link_dut.hpp's calibrate leg at 1 Mbaud,
/// a divisor of 48 exact), and the far peer's identity. The echo runs on
/// the far clock, so the lead it must hold is this end's rate against THAT
/// clock - its crystal where it runs one, its HSI otherwise: a ratio either
/// way, which is what calibrate answers. A peer that does not answer, or a
/// calibrate that does not come back, is a failure (judged); a lead the
/// echo cannot hold is the pair's and not the stack's, so the echo legs
/// decline with the lead printed (a skip).
bool echo_premise() {
    link::Ident d{};
    const bool got = x035link::peer_ident(d);
    bench.verdict("the peer is the CH32V006's usart_peer",
                  got && d.sanity == link::ident_sanity && link::peer_kind(d.version) == link::peer_ch32v00x);
    const bool rc = got && d.xtal == 0u;
    const int32_t bound = rc ? lead_bound_rc_ppm : lead_bound_ppm;
    if (rc) {
        print(serial, "  the peer runs no crystal (its board fits none): the lead is timed against its HSI, the "
                      "clock its echo runs on", crlf);
    }
    link::Cfg c{};
    c.rate = x035link::calib_rate;
    const x035link::Calib k = x035link::calibrate(c, x035link::calib_frames);
    print(serial, "  this end's HSI against the far clock: ", static_cast<int32_t>(k.ppm),
          " ppm (the lead the echo must hold; under ", bound, " to run the legs)", crlf);
    bench.verdict("the far chip timed this end's lead (the calibrate leg came back)", got && k.ok);
    const bool ok = got && k.ok && static_cast<int32_t>(k.ppm) < bound;
    if (got && k.ok && !ok) {
        bench.skip("the lead printed above would outrun the far echo's two characters of slack on this pair");
    }
    (void)x035link::link_command_mode();
    return ok;
}

void tt_lines() {
    if (!ul::ensure() || !echo_premise()) {
        ul::release();
        return;
    }
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!ul::ensure()) {
            (void)pass_end(s);
            ul::release();
            return;
        }
        for (uint8_t k = 0; k < 2u; ++k) {
            LineSink::spin_cycles = 0;
            const LegResult g = echo_leg(uart_rates[k], echo_lines, static_cast<uint16_t>(1000u * k + 7u * p));
            print_leg("echo", uart_rates[k], g);
            print_counters(g.c);
            print_sink();
            judge_echo(s, uart_rates[k], echo_lines, g);
        }
        const PassStats st = pass_end(s);
        ul::release();
        print_pass(s, st);
        judge_pressure(s, st);
    }
}

void tu_blast() {
    uint32_t control[2] = {};
    uint32_t control_bytes[2] = {};
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!ul::ensure()) {
            (void)pass_end(s);
            ul::release();
            return;
        }
        for (uint8_t k = 0; k < 2u; ++k) {
            const uint32_t rate = uart_rates[k];
            const LegResult g = sink_leg(rate, sink_lines, static_cast<uint16_t>(2000u * k + 11u * p));
            print_leg("blast", rate, g);
            if (p == 0u) {
                control[k] = g.cycles;
                control_bytes[k] = g.bytes;
            }
            // Per byte: the lines' lengths follow their numbers, which move
            // from pass to pass.
            print(serial, "    a byte's time against the control's: ",
                  g.cycles != 0u && control_bytes[k] != 0u
                      ? static_cast<uint32_t>(static_cast<uint64_t>(control[k]) * g.bytes * 1000u /
                                              (static_cast<uint64_t>(g.cycles) * control_bytes[k]))
                      : 0u,
                  " permille of its rate", crlf);
            bench.verdict(pass_label(s), rate == 460'800u ? "460800: the peer counted every byte of the blast, its "
                                                            "sum exact, FE PE ORE zero"
                                                          : "921600: the peer counted every byte of the blast, its "
                                                            "sum exact, FE PE ORE zero",
                          g.acted && g.up && g.wrote && g.have && g.r.count == g.bytes && g.r.sum == g.sum &&
                              g.r.ferr == 0u && g.r.perr == 0u && g.r.ovf == 0u);
        }
        const PassStats st = pass_end(s);
        ul::release();
        print_pass(s, st);
        judge_pressure(s, st);
    }
}

void tv_loan() {
    // 921600 and a window of 20 lines: the file header's arithmetic.
    constexpr uint32_t rate = 921'600u;
    constexpr uint8_t window = 20;
    static_assert(window * 72u < 2048u, "the window's characters fit the receive ring");
    if (!ul::ensure() || !echo_premise()) {
        ul::release();
        return;
    }
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!ul::ensure()) {
            (void)pass_end(s);
            ul::release();
            return;
        }
        LineSink::spin_cycles = 6000;
        const LegResult g = echo_leg(rate, echo_lines, static_cast<uint16_t>(3000u + 13u * p), window);
        LineSink::spin_cycles = 0;
        const PassStats st = pass_end(s);
        ul::release();
        print_leg("echo, the sink slow", rate, g);
        print_counters(g.c);
        print_sink();
        print(serial, "    the sink's dispatches took ", LineSink::busy / 1000u, " k cycles; the expected ticks "
              "inside them ", s.period_us != 0u ? LineSink::busy / (static_cast<uint32_t>(s.period_us) * cycles_per_us) : 0u,
              crlf);
        print_pass(s, st);
        judge_echo(s, rate, echo_lines, g);
        bench.verdict(pass_label(s), "every line lent alone (none waiting at the sink's entry, the sink never "
                                     "nested), the two buffers strictly alternating",
                      LineSink::waiting == 0u && LineSink::nested == 0u && LineSink::same_buffer == 0u &&
                          LineSink::distinct <= 2u && LineSink::lines >= echo_lines);
        if (s.period_us != 0u) {
            bench.verdict(pass_label(s), "Pressure landed inside the borrower's dispatch", st.land[sink_index] != 0u);
        }
        judge_pressure(s, st);
    }
}

// =============================================================================
// the Console's banner
// =============================================================================

void console_banner() {
    print(serial, crlf, "boot: clk=", clock_ok ? "HSI48" : "FAILED", " tick=", tick_ok ? "STK" : "FAILED",
          " ruler=STK spi1=", host_ok ? "host" : "FAILED", " supply=", supply_ok ? "above 3.0 V" : "LOW",
          " scheduler=", scheduler_in_ram ? "SRAM" : "flash", crlf);
    if (!supply_ok) {
        print(serial, "SUPPLY UNDER 3.0 V (the PVD at PLS 10): no letter registered, the link pads left floating",
              crlf);
    }
    print(serial, "test_x035_rubato_link - the SPI and UART stacks under Rubato on the ", device::part_name,
          " against ", peer_name, " (y: spi_peer, t u v: usart_peer)", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------

BRIO_CH32_VECTOR(usart2_handler) {
    if (Serial::isr()) {
        brio::post<Console>(ConsoleEvent{console_rx});
    }
}

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_SCHEDULER_VECTOR(software_handler) { brio::scheduler_trap<K>(); }
BRIO_CH32_SCHEDULER_VECTOR(ecall_m_handler) { brio::scheduler_return<K>(); }

/// The pressure: TIM2's update, where it landed, and the post.
BRIO_CH32_VECTOR(tim2_up_handler) {
    Pulse::clear_flags(Pulse::update_flag);
    pressure_landed();
}

// The SPI host: its two channels' vectors (the engines' completion on the
// receive channel, an error on either) and SPI1's own (a frame the engines
// lost, under the ERRIE a block on the engines raises).
[[gnu::always_inline]] inline void spi_ended(bool done) {
    if (done) {
        done_from_dma = true;
        dma_completions = dma_completions + 1u;
        brio::post<SpiArb>(brio::TransferDone{Host::status()});
    }
}
BRIO_CH32_VECTOR(dma1_channel2_handler) { spi_ended(Host::dma_isr()); }
BRIO_CH32_VECTOR(dma1_channel3_handler) { spi_ended(Host::dma_isr()); }
BRIO_CH32_VECTOR(spi1_handler) { spi_ended(Host::error_isr()); }

// The link port: the instance's vector (the idle line, a burst's first
// frame, the errors) and its two channels' (the ring's marks, a block's
// completion).
BRIO_CH32_VECTOR(usart4_handler) {
    link_irq_entries = link_irq_entries + 1u;
    if (link_live && LinkPort::isr()) {
        brio::post<LinePort>(brio::RxActivity{});
    }
}
[[gnu::always_inline]] inline void link_dma() {
    link_dma_entries = link_dma_entries + 1u;
    if (link_live && LinkPort::dma_isr()) {
        brio::post<LinePort>(brio::RxActivity{});
    }
}
BRIO_CH32_VECTOR(dma1_channel1_handler) { link_dma(); }
BRIO_CH32_VECTOR(dma1_channel8_handler) { link_dma(); }

int main() {
    clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    tick_ok = brio::Ticker::init(clock);

    // THE SUPPLY before any link pad is driven (the desk's rule).
    brio::Pwr::pvd(brio::PvdLevel::v3_0);
    (void)brio::delay_us(clock, 200);
    supply_ok = !brio::Pwr::supply_low();
    if (supply_ok) {
        CsPin::output(true);   // the far client deselected from boot
        host_ok = Host::init(clock);
        Pulse::init();
        (void)Pulse::configure(brio::TimConfig{.prescaler = 0, .period = 0xFFFFu});
        brio::Pfic::enable(Pulse::update_irq());

        bench.peer_proof(sl::peer_answers, sl::peer_wire);

        bench.second_letter('n', "the peer's command channel through the arbiter", tn_peer_link);
        bench.second_letter('o', "the matrix on the DMA engines: modes 2 and 3, widths, bit orders", to_matrix);
        bench.second_letter('p', "the ladders: the polled loop both widths, five frames on the engines, the engines, "
                          "every code", tp_ladders);
        bench.second_letter('w', "the arbiter under pressure: three requesters, one bus", tw_arbiter);
        // Last in both keys (util/testbench.hpp, "A closing letter"): on a fresh
        // boot it catches only what the boot left; after `y` it judges what the
        // two-board letters left behind.
        bench.closing_letter('i', "dark: every object idle, nothing lit", ti_dark);
        bench.letter('t', "the UART received: numbered lines through the peer's echo", tt_lines, false);
        bench.letter('u', "the UART sent: a blast of numbered lines into the peer's sink", tu_blast, false);
        bench.letter('v', "the loan under preemption: a slow borrower at 921600", tv_loan, false);
    }
    brio::scheduler_init();

    (void)serial_ok;
    brio::enable_interrupts();
    K::run();
}
