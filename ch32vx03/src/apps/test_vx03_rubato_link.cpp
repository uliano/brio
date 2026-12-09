// test_vx03_rubato_link - the bench suite of the SPI and UART stacks of the
// CH32V203 and CH32V303 stratum under Rubato, the preemptive kernel
// (kernel/rubato.hpp): util/spi_bus.hpp's arbiter over ch32vx03/spi.hpp's
// SpiHost and its DMA engines, and util/line_reader.hpp's LineReader over
// ch32vx03/usart.hpp's Uart and its receive engine, run against the desk
// partner and its unchanged instruments (ch32vx03/src/apps/spi_peer.cpp,
// usart_peer.cpp) while an object of the highest priority preempts them at
// moments the traffic does not choose. ONE SOURCE, ONE IMAGE PER END of
// the desk pair, each board the other's peer, as test_vx03_spi's and
// test_vx03_serial's pair letters are. Every verdict is the traffic judged byte-exact, as those
// Tenuto suites judge it; nothing here changes a driver or a service.
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp)
// that runs inside the kernel it tests, as test_vx03_rubato does: the
// program is one Rubato pack of seven objects - Pressure, LineSink, Client,
// SpiArb, Minor, LinePort and Console, from the highest priority down - and
// everything of it that names no register, the pack, the passes, the
// numbered lines, the window client and the UART legs, is the link suites'
// shared body (avrxt/src/apps/rubato_link.hpp, whose header describes each
// object and the passes). What is this family's is here, each choice from
// the reference manual's chapters (RM 20 the SPI, RM 18 the USART, RM 11
// the DMA) and the driver headers:
//
//   THE SPI HOST. The pair's instance (vx03_pair.hpp's rule): SPI2 on its
//   one column where the part has no SPI3 - the CH32V203C8, the CH32V303CB
//   (SCK PB13, MISO PB14, MOSI PB15, the select PB12) -, SPI3 on its SECOND
//   column where it has - the CH32V303VC (SCK PC10, MISO PC11, MOSI PC12,
//   the select PA4) -, with the DMA engines on the
//   instance's own two slots (table 11-5: SPI2 on DMA1's 4 and 5, SPI3 on
//   DMA2's 1 and 2), the receive channel at very_high and the transmit at
//   high, half-word beats for 16-bit frames. The select is a GPIO the
//   Request carries (the host's boot configuration is SpiNss::software);
//   the peer's is its hardware NSS input. SCK and MOSI at the medium slew
//   class, the pair's pad class (test_vx03_spi's pair_pad_class, its
//   reason beside it). NO FIFO (20.2.2): one buffer each way, so the
//   polled receive loop keeps one frame in flight at every rate, the clock
//   waiting for the read. A request names the engine that runs it
//   (docs/design/spi-bus.md): POLLED, the loops inside start(), at any
//   length, or DMA, the engines at any length. So the POLLED LOOP is a
//   16-bit window from an odd address (11.3.6: the engines refuse one, the
//   controller would round it down) or a byte window of eight frames, and
//   the ENGINES a window of 32 byte frames and one of ONE byte frame on every
//   rung of the ladder. The
//   polled loop runs inside the arbiter's dispatch: a dispatch above the
//   arbiter holds it off for its whole length, and a 3000-cycle preemption
//   outlasts a byte frame at /128 and faster, a 16-bit one at /64 and faster.
//   The clock waits for the read, so that is a gap on the bus and the bound
//   on lost frames is ZERO in every pass.
//   THE UART. The pair's link port (vx03_pair.hpp's rule): USART3 on
//   PB10/PB11 on the CH32V203C8 and the CH32V303CB, UART4 on its second
//   column, PB0/PB1, on the CH32V303VC, both engines on the port's slots
//   (RM 11.2.3: USART3 on DMA1's 2 and 3, UART4 on DMA2's 5 and 3) - the
//   receive engine a
//   circular ring of 2048 over the whole storage, never re-armed, the port
//   told at the idle line, at RXNE for a one-frame burst and at the half
//   and full marks of a lap; the transmit engine a block a contiguous run
//   of the ring, write_bulk() pumping it once (docs/ch32vx03/usart.md, the
//   transport). No receiver time-out on this block. Both ends on their 8
//   MHz crystals at 144 MHz, PCLK1 72 MHz: every rate is one divisor at
//   both ends, and what the two crystals differ by letter v measures.
//   THE DMA RELEASE CONTRACT (docs/ch32vx03/dma.md, "A released
//   requester"): a USART's DMA request, once raised, is held until the
//   channel answers it or the block's reset line is pulsed - so every hand
//   between the polled command channel and the Uart task goes through a
//   reset: Uart::init() pulses it first, the command path's open() pulses
//   it before it programs the port, and task_up() pulses it before the Uart
//   task's init(), the TX pad parked high across it. The
//   SPI host's requests do not outlive SPE (the same section), and its
//   engines drop both requests at every transaction's end. Letter i reads
//   every channel the image uses disabled and every request enable clear.
//   THE PRESSURE. TIM2's update interrupt, 16 bits on TIMCLK = HCLK = 144
//   MHz at prescaler 0: 97 / 193 / 389 us are 13968 / 27792 / 56016 counts.
//   Its dispatch, a 3000-cycle spin, road 1 (144 cycles, docs/ch32vx03/
//   platform.md) and the way back, is shorter than the shortest period's
//   13968 cycles, so no tick finds the last one still queued; at 97 us x
//   3000 it takes 21 % of the core. TIM2's update request is a DMA1
//   channel 2 row - the link's transmit channel where the link is USART3 -
//   so UDE and every CCxDE stay clear, and letter i reads them clear.
//   THE RULER. The kernel ticker's composed cycles() (the tick count and
//   the STK counter's position, ch32vx03/ticker.hpp), which the shared
//   body's passes and spans need monotone across a tick; spin() reads the
//   STK counter bare, one load, the restart at the compare folded in.
//   THE V4F'S FLOAT TAX (the CH32V303). Under ilp32f every vector that
//   calls out is a naked trampoline (qingke/pfic.hpp) and the stratum's
//   vector guard walks each body for an f-register instruction; no object
//   of the pack touches a float, so no handler saves one, and letter i
//   reads mstatus.FS on that part.
//   THE UART KEY'S COMMAND CHANNEL. The link's own instance polled at
//   115200 between legs through vx03_link_dut.hpp's reviewed helpers: a
//   character every 87 us (12500 cycles), against the longest preemption
//   there, a 3000-cycle spin and the scheduler.
//
// THE WIRES, fixed on the desk (docs/boards/; test_vx03_spi's and
// test_vx03_serial's pair), each end on the pads its own rule names:
//   SPI    the select, SCK, MISO and MOSI of each end's instance, select to
//          select (PB12..PB15 on an SPI2 end; PA4, PC10, PC11, PC12 on an
//          SPI3 end)
//   UART   each end's TX into the other's RX (PB10/PB11 on a USART3 end,
//          PB0/PB1 on a UART4 end)
// Key z runs letter i
// alone, whatever image the peer board runs. The SPI letters, key y
// (util/testbench.hpp, "A second set"), want the peer running `spi_peer`,
// each proving it first (a ping spi_peer alone acknowledges, the shared
// body's sl::peer_answers()); the UART ones, by name, want `usart_peer`,
// each pass proving it by usart_link's ping (ul::ensure()). The two peers
// are two images, which is why the UART letters are in neither key. An SPI3 end's select PA4 is not 5 V tolerant: that
// board stays powered whenever the far one runs. NOTHING LIT: no letter
// drives the LED's pad PB2.
//
// The letters (z: i; y: n o p w, then i; t u v by name), each of y and t u v run as seven passes
// (the shared body's control and six pressures):
//   n  the peer's command channel through the arbiter: a ping, ident (the
//      sanity byte, the stratum's kind 0x05 and the far part's label), and
//      ten more pings, every frame on the engines at /256 of PCLK1 = 281
//      kHz and its answer decoded by the Client.
//   o  the matrix on the DMA engines (32 frames a window at /32 = 2.25
//      MHz, against the peer's DMA serve): the four modes in 8- and 16-bit
//      frames, LSb first in both widths, and a bit-order mismatch as an
//      exact two-way reversal - byte-exact at both ends; the data windows'
//      bytes over their cycles printed against the control's.
//   p  the ladders through the arbiter, every BR code from /256: the
//      POLLED LOOP in 16-bit frames (8, from an odd address) and in byte
//      frames (8), ONE FRAME ON THE ENGINES (1 byte frame, the way each rung
//      took read at the DMA vector) and the DMA ENGINES (32 byte frames).
//      Judged to /8 = 9 MHz: from /4 the host's read-back is outside the
//      two datasheets' timing (the client's MISO valid 25 ns after its edge
//      and the host's 5 ns of setup, 30 ns against /4's 27.8 ns half period
//      - test_vx03_spi's pair section), so /4 and /2 are printed with their
//      counts; the way each one-frame window took is judged at every rung. In
//      every pass, the control and each pressure alike, every judged rung is
//      byte-exact on every path.
//   w  the arbiter under pressure: the Client above it (20 dma requests of
//      6 frames on the engines, two outstanding), Minor below it (10 POLLED
//      requests of 8 frames, one outstanding, on the polled loop) and, in a
//      pressure pass, Pressure itself (8 dma requests of 1 frame, one
//      outstanding, on the engines), all at /8 = 9 MHz in mode 0 inside ONE
//      select window the letter holds - the peer's exchange is one burst - of
//      constant frames. THE RATE IS w's OWN (the shared body's LinkTraits): a
//      preemption of Minor's loop is a gap on the bus, and /8 is the fastest
//      code whose read-back the two datasheets' timing covers. Every reply to its requester in its
//      order, every one spi_ok, nothing rejected, the per-bus timeout never
//      firing, the peer counting every frame exact.
//   i  dark: every object idle, TIM2 stopped with its line quiet and its
//      DMA requests off, no time event armed, the SPI host idle with the
//      select high, its requests down and both its channels disabled, the
//      link port given back (gate closed, pads not outputs, both channels
//      disabled), the LED's pad not an output, the ceiling the Console's
//      own; on the CH32V303, mstatus.FS not Dirty.
//   t  the UART, received: numbered, checked lines written by the Console
//      and turned around by the peer's ECHO at 460800 and 921600, assembled
//      by the LineReader from the receive engine's ring and lent to
//      LineSink: 200 lines a leg, none lost, none out of order, none
//      corrupt, the port's own counters (ring overruns, ORE, FE, PE, NE, DMA
//      faults, line overflows, torn lines) zero, and the peer's count of the
//      bytes it echoed exact. The echo is a polled loop with no FIFO
//      (usart_peer.cpp's run_receive: DATAR read at RXNE and written back
//      at TXE), so it holds two characters of a writer's lead; at both
//      rates the two ends divide one PCLK1 by one BRR (156 and 78, +1602
//      ppm each), and two quartz crystals of 100 ppm each (an assumption:
//      the boards name no part), 200 ppm apart at most, make 0.014 of a
//      character a 72-character line, the line written whole after the one
//      before has left the wire.
//   u  the UART, sent: 300 numbered lines back to back through write_bulk()
//      and the transmit engine into the peer's SINK at 460800 and 921600,
//      judged by the peer's report - the bytes counted, their 16-bit sum,
//      FE, PE and ORE zero - and the wire's time printed against the
//      control's.
//   v  the loan under preemption: t's leg at 921600 with LineSink spinning
//      6000 cycles a line, so Pressure lands inside the borrower's dispatch,
//      and the lines STREAMED - line k written once line k - 20 is back - so
//      that the port is told at the ring's half lap (1024 characters) with
//      the characters still coming and lends its lines while the next ones
//      arrive: every line exact, every line lent alone (the sink's queue
//      empty at its entry, the sink never nested in itself), the two
//      buffers strictly alternating, and the lender never reading what the
//      borrower wrote over. The echo's backlog over the whole leg, 200
//      lines of at most 72 characters, is the crystals' difference times
//      14400 characters - inside its two at 138 ppm, which two crystals of
//      100 ppm need not keep: the letter times the pair first (calibrate)
//      and skips the leg when this end runs faster than that, the stamp
//      bound added. A pressure pass judges that Pressure
//      landed inside the borrower at least once: the sink's dispatches add
//      up to 200 x 6000 = 1.2 M cycles at least, 21 ticks of the longest
//      period (56016 cycles) on average, so a pass with none has a chance
//      of e^-21.
//
// build: boards = v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>
#include <variant>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/schedule.hpp"
#include "ch32vx03/spi.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/post.hpp"
#include "kernel/rubato.hpp"
#include "kernel/time_event.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADERS ARE SHARED, NOT COPIED: the far board's two
// instruments compile the same files.
#include "../../../avrxt/src/apps/spi_link.hpp"
#include "../../../avrxt/src/apps/usart_link.hpp"
#include "vx03_link_dut.hpp"

/// Both boards on their 8 MHz crystals x18: HCLK 144 MHz, PCLK1 72 MHz -
/// the SPI's PB1 and the link port's bus. THE CRYSTAL, NOT THE HSI: the
/// UART letters' arithmetic is one divisor at both ends of two crystals
/// (the file header), and the HSI's PLL runs half a per cent fast of the
/// crystal's (docs/ch32vx03/platform.md, the tick rate against the host's
/// clock) - against the far echo's two characters of slack, a continuous
/// stream of letter v's length would bury that at 45 characters.
using SysClock = brio::Clock<brio::ClockSource::pll, 144'000'000, 8'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

static_assert(vx03link::present, "the link suite runs on a part that is one end of the desk pair "
                                 "(vx03_link_dut.hpp, the boards line)");

using P = Ch32vx03RubatoPlatform<>;
constexpr uint32_t core_hz = SysClock::hz;
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;
static_assert(SysClock::pclk1_hz == 72'000'000u, "the pair's PB1 at 72 MHz");

/// The composed cycle count: monotone across the ticker's restart, a
/// difference exact under 2^32 cycles (29.8 s at 144 MHz); the ruler of
/// util/test_wait.hpp's verbs too (vx03_link_dut.hpp's command path).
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
inline void spin(uint32_t cycles) {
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

/// USART1 on PA9/PA10, the probe's serial, ENGINE-FREE: its two DMA rows
/// are DMA1's channels 4 and 5 (RM 11.2.3), SPI2's on the CH32V203.
using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;
TwoKeyTestBench<Serial, 'y'> bench;

// ---- the SPI link ------------------------------------------------------------------

/// SPI3 on its second column where the part has SPI3, SPI2's one column
/// otherwise (the file header, vx03_pair.hpp's rule).
constexpr uint8_t pair_n = vx03pair::spi_link_instance;
constexpr uint8_t pair_code = vx03pair::spi_link_column;
static_assert(pair_n == 2u || pair_n == 3u, "the link suite hosts the far client on SPI2 or SPI3");
/// Which vectors the two links take: SPI3's engines on DMA2's channels 1
/// and 2 or SPI2's on DMA1's 4 and 5; UART4's on DMA2's 5 and 3 or
/// USART3's on DMA1's 2 and 3 (table 11-5, RM 11.2.3).
constexpr bool spi_on_third = pair_n == 3u;
constexpr SpiPins link_pins = spi_pins_for(pair_n, pair_code);
using PairS = Spi<pair_n>;
/// The instance's own slots, the element a half-word: 16-bit frames ride
/// the engines one DATAR access a frame (spi.hpp, THE BEAT IS THE FRAME).
using TxEngine = DmaTxEngine<PairS::dma_tx_slot.controller, PairS::dma_tx_slot.channel, uint16_t>;
using RxEngine = DmaRxEngine<PairS::dma_rx_slot.controller, PairS::dma_rx_slot.channel, uint16_t>;
using Host = SpiHost<pair_n, link_pins, TxEngine, RxEngine>;
using CsPin = Pin<link_pins.nss.port, link_pins.nss.pin>;
/// The command channel's SCK: /256 of PCLK1 = 281.25 kHz, 28 us a
/// character.
constexpr SpiClock link_clock = SpiClock::div256;
constexpr const char* bus_clock_name = "PCLK1";
/// The pair's pad class (test_vx03_spi's pair_pad_class).
constexpr PinSpeed pair_pad_class = PinSpeed::medium;

// ---- the UART link -----------------------------------------------------------------

constexpr uint8_t link_n = vx03link::port_n;
constexpr DmaSlot link_rx_slot = usart_dma_rx_slot(link_n);
constexpr DmaSlot link_tx_slot = usart_dma_tx_slot(link_n);
using LinkRxEngine = DmaRxEngine<link_rx_slot.controller, link_rx_slot.channel>;
using LinkTxEngine = DmaTxEngine<link_tx_slot.controller, link_tx_slot.channel>;
/// A receive ring of 2048: letter v's half lap of 1024 (the file header).
using LinkPort = Uart<link_n, P, 2048, 256, UartFormat{}, LinkTxEngine, LinkRxEngine, vx03link::column>;
using LinkRxChannel = DmaChannel<link_rx_slot.controller, link_rx_slot.channel>;
using LinkTxChannel = DmaChannel<link_tx_slot.controller, link_tx_slot.channel>;
/// The Uart task owns the link port's vector and its two channels' only
/// while a leg runs.
volatile bool link_live = false;

/// What a leg's transport counted, read after the leg (init() clears them).
struct PortCounters {
    uint16_t ring_overruns = 0, ore = 0, fe = 0, pe = 0, ne = 0, dma_faults = 0;
    bool clean() const {
        return ring_overruns == 0u && ore == 0u && fe == 0u && pe == 0u && ne == 0u && dma_faults == 0u;
    }
};

// ---- the pressure's clock ----------------------------------------------------------

using Pulse = Tim<2>;
static_assert(Pulse::clock_hz(SysClock{}) == SysClock::hz, "TIM2 counts HCLK at this clock");
constexpr uint32_t pulse_per_us = SysClock::hz / 1'000'000u;
static_assert(389u * pulse_per_us - 1u <= 0xFFFFu, "the longest period fits TIM2's 16 bits");
constexpr const char* pressure_name = "TIM2";
/// The far board, named generically: whichever part the desk pairs with this
/// one, which its ident names once it answers.
constexpr const char* peer_name = "the desk partner";

/// Letter w's rate and Pressure's length on this host (the file header):
/// /8, and a dma request of one frame, on the engines; Minor's polled requests
/// the default eight frames.
struct LinkTraits {
    static constexpr SpiClock w_rate = SpiClock::div8;
    static constexpr uint8_t w_press_len = 1;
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
    (void)Pulse::set_period(static_cast<uint32_t>(period_us) * pulse_per_us - 1u);
    Pulse::clear_flags(Pulse::update_flag);
    Pulse::interrupts(Pulse::update_interrupt, true);
}
void pressure_go() { Pulse::enable(true); }
void pressure_halt() { Pulse::enable(false); }
void pressure_quiet() {
    Pulse::interrupts(Pulse::update_interrupt, false);
    Pulse::clear_flags(Pulse::update_flag);
    Pfic::clear_pending(Pulse::irq());
    spin(20'000u);   // the last tick's dispatch, if it was still running
}

uint32_t rx_stream_position() { return LinkRxChannel::remaining(); }

uint32_t division(SpiClock c) { return spi_division(c); }

/// At every window's reply: whether the DMA vector posted a completion
/// since the reply before - the window's own, the windows being one at a
/// time - latched for the data window (the shared body's sl::xrx is its
/// receive buffer, and no other window's): whether a one-frame dma request
/// took the engines (letter p).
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
          ", DMA faults ", c.dma_faults);
}

// =============================================================================
// The UART link: usart_link.hpp on the link port's polled resource, between legs
// =============================================================================

namespace ul {

/// The reviewed command path (vx03_link_dut.hpp): every wait, retry and
/// pad hand-over of the UART key's command channel is its.
using D = vx03link::Dut<Serial, SysClock>;

bool ensure() {
    if (D::ensure()) {
        return true;
    }
    bench.verdict("no peer answered on ", "the USART wires (usart_peer's ping)", false);
    return false;
}

void release() { D::release(); }

bool peer_report(link::Report& r, uint16_t after_ms) { return D::report(r, after_ms); }

/// Command an action from command mode; D::act() leaves settle_ms after
/// the ack, the peer opening its window settle_ms + 2 ms after it.
bool peer_act(link::Op op, const link::Params& a) { return D::act(op, a); }

}  // namespace ul

// =============================================================================
// The Uart task
// =============================================================================

/// The Uart task up at `rate` on the link port, its vectors live: the TX
/// pad parked high (a port in reset drives nothing, and the CH32V303's pad
/// then reads low: vx03_link_dut.hpp's open()), the block's reset pulsed -
/// whatever the command path left in it goes - then the transport's init()
/// and the RX pad's pull-up (test_vx03_serial's link_up()).
bool task_up(uint32_t rate) {
    ul::D::WTx::output(true);
    ul::D::W::bus_clock(true);
    ul::D::W::reset();
    link_live = true;
    if (!LinkPort::init(clock, rate)) {
        link_live = false;
        return false;
    }
    ul::D::WRx::input(PinPull::up);
    return true;
}

/// The transport's release(): the vector off, both engines stopped, the
/// gate closed, the pads released; the next init() starts from the block's
/// reset (usart.hpp, the release contract).
void task_down() {
    LinkPort::release();
    link_live = false;
}

// =============================================================================
// n - the peer's command channel
// =============================================================================

/// The far chip's spi_peer: the sanity byte, the stratum's kind and a part
/// number of this stratum as its label (vx03_peer.hpp).
bool far_spi_peer(const spilink::Ident& d) {
    return d.sanity == spilink::ident_sanity && spilink::peer_kind(d.version) == spilink::peer_ch32vx03 &&
           vx03link::stratum_label(d.label);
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
        bench.verdict(pass_label(s), "ident is spi_peer's (the sanity byte), the CH32V port (0x05xx) on the far part",
                      got && far_spi_peer(d));
        bench.verdict(pass_label(s), "ten more frames answered, every one through the arbiter", pings == 10u);
        judge_pressure(s, st);
    }
}

// =============================================================================
// o - the matrix
// =============================================================================

/// The matrix's rate: /32 of PCLK1 = 2.25 MHz on the engines (32 frames, the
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
        for (uint8_t m = 0; m < 4u; ++m) {
            for (uint8_t wide = 0; wide < 2u; ++wide) {
                sl::Exchange e{};
                e.cfg.mode = m;
                e.host_mode = static_cast<SpiMode>(m);
                e.wide = wide != 0u;
                one(e);
            }
        }
        for (uint8_t wide = 0; wide < 2u; ++wide) {
            sl::Exchange e{};
            e.cfg.dord = 1;
            e.host_lsb = true;
            e.wide = wide != 0u;
            one(e);
        }
        {
            sl::Exchange e{};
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
        bench.verdict(pass_label(s), "four modes x two widths, LSb first in both, a DORD mismatch: every "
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
/// Judged to /8 = 9 MHz (the file header: the read-back's timing bound
/// from the two datasheets); /4 and /2 printed, each path's outcome counted.
constexpr SpiClock judged_top = SpiClock::div8;

enum class Path : uint8_t { polled16, polled8, one_frame, engines };
constexpr uint8_t path_count = 4;
const char* path_name(Path p) {
    switch (p) {
        case Path::polled16: return "polled loop, 16-bit";
        case Path::polled8: return "polled loop, 8-bit";
        case Path::one_frame: return "dma, 1 frame";
        default: return "DMA engines";
    }
}
bool path_polled(Path p) { return p == Path::polled16 || p == Path::polled8; }
bool path_wide(Path p) { return p == Path::polled16; }
uint16_t path_frames(Path p) {
    return p == Path::one_frame ? 1u : p == Path::engines ? 32u : 8u;
}

/// The one-frame request's rungs that did not take the engines they named.
uint8_t misrouted = 0;

/// One pass's polled rungs that were not exact, the judged ones: lost frames,
/// whose bound is zero.
uint8_t polled_not_exact = 0;
uint8_t top_exact[2] = {};
uint8_t top_total[2] = {};

/// One ladder on one path: every judged rung byte-exact, the first failure's
/// outcome printed; the informational rungs counted apart.
bool climb(Path path, uint8_t seed) {
    bool all = true;
    for (uint8_t k = 0; k < rung_count; ++k) {
        const SpiClock c = rungs[k];
        sl::Exchange e{};
        e.rate = c;
        e.polled = path_polled(path);
        e.wide = path_wide(path);
        e.odd = path_wide(path);
        e.count = path_frames(path);
        e.seed_a = static_cast<uint8_t>(seed + 9u * k);
        e.seed_b = static_cast<uint8_t>(seed + 0x40u + 5u * k);
        const sl::Outcome o = sl::run(e);
        const bool ok = sl::exact(e, o);
        if (path == Path::one_frame && !data_window_dma) {
            ++misrouted;
            print(serial, "    the one-frame window at /", division(c), " named dma did not end at the DMA vector", crlf);
        }
        const bool judged = division(c) >= division(judged_top);
        if (!judged) {
            const uint8_t r = c == SpiClock::div4 ? 0u : 1u;
            ++top_total[r];
            if (ok) {
                ++top_exact[r];
            }
            continue;
        }
        if (!ok) {
            print(serial, "    ", path_name(path), ":", crlf);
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
    print(serial, "  the polled loop keeps one frame in flight at every rate of ", bus_clock_name,
          "; a frame at /256 is 4096 cycles (8-bit) and 8192 (16-bit), at /16 256 and 512; /4 and /2 printed, not "
          "judged",
          crlf);
    for (uint8_t p = 0; p < pass_count; ++p) {
        const PassSpec& s = passes[p];
        pass_begin(s);
        if (!sl::need_peer()) {
            (void)pass_end(s);
            return;
        }
        polled_not_exact = 0;
        misrouted = 0;
        top_exact[0] = top_exact[1] = 0;
        top_total[0] = top_total[1] = 0;
        const bool polled16 = climb(Path::polled16, 0x21);
        const bool polled8 = climb(Path::polled8, 0x2D);
        const bool one_frame = climb(Path::one_frame, 0x35);
        const bool engines = climb(Path::engines, 0x43);
        const bool ping = sl::command(spilink::Op::ping);
        const PassStats st = pass_end(s);
        print_pass(s, st);
        print(serial, "    polled rungs not exact over the pass: ", polled_not_exact, " (the bound: 0); /4 exact on ",
              top_exact[0], " of ", top_total[0], " paths, /2 on ", top_exact[1], " of ", top_total[1], crlf);
        // The polled loop runs inside the arbiter's dispatch, which every
        // dispatch above the arbiter holds off for its whole length. It keeps
        // one frame in flight, so the clock waits for the read and a
        // preemption longer than a frame is a gap on the bus: no rung may
        // lose a frame, in the control and under pressure alike.
        bench.verdict(pass_label(s), "THE POLLED LOOP through the arbiter: 8 16-bit and 8 8-bit frames byte-exact both "
                                     "ways at every code to /8, a preemption longer than a frame a gap on the bus and "
                                     "no frame lost",
                      polled16 && polled8);
        bench.verdict(pass_label(s), "ONE FRAME NAMED DMA: byte-exact at every code to /8, on the engines at every "
                                     "code",
                      one_frame && misrouted == 0u);
        bench.verdict(pass_label(s), "THE DMA ENGINES: 32 frames byte-exact at every code to /8", engines);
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
        a.cfg = spilink::Cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_buffer_wait};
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
            Host::prime(SpiMode::mode0, w::rate);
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

/// The boot's three results, printed by the banner.
bool clock_ok = false;
bool tick_ok = false;
bool host_ok = false;

// =============================================================================
// i - dark
// =============================================================================

/// A pad's MODE bits (its nibble's low two): 00 is an input.
template <typename Pad>
bool pad_is_output() {
    return (Pad::nibble() & 0x3u) != 0u;
}

uint32_t read_mstatus() {
    uint32_t v;
    __asm__ volatile("csrr %0, mstatus" : "=r"(v));
    return v;
}

using SpiTxChannel = DmaChannel<PairS::dma_tx_slot.controller, PairS::dma_tx_slot.channel>;
using SpiRxChannel = DmaChannel<PairS::dma_rx_slot.controller, PairS::dma_rx_slot.channel>;

void ti_dark() {
    bench.verdict("every object above the Console idle: every queue empty",
                  Pressure::queue.empty() && LineSink::queue.empty() && Client::queue.empty() &&
                      SpiArb::queue.empty() && Minor::queue.empty() && LinePort::queue.empty());
    const uint16_t timer_dma = static_cast<uint16_t>(Pulse::update_dma | Pulse::trigger_dma | Pulse::compare_dma(0) |
                                                     Pulse::compare_dma(1) | Pulse::compare_dma(2) |
                                                     Pulse::compare_dma(3));
    bench.verdict("TIM2 stopped, its update interrupt off, its line quiet and none of its DMA requests enabled",
                  !Pulse::enabled() && (Pulse::interrupts() & Pulse::update_interrupt) == 0u &&
                      (Pulse::interrupts() & timer_dma) == 0u && !Pfic::pending(Pulse::irq()));
    bench.verdict("no time event is armed (the arbiter's timeout among them)", !TE::next_deadline().has_value());
    bench.verdict("the SPI host idle with the select high, its DMA requests down and both its channels disabled",
                  !Host::busy() && (PairS::regs().CTLR2 & (spi_txdmaen | spi_rxdmaen)) == 0u &&
                      !SpiTxChannel::enabled() && !SpiRxChannel::enabled() && pad_is_output<CsPin>() &&
                      CsPin::read());
    bench.verdict("the link port given back: its gate closed, its pads not outputs, both its channels disabled",
                  !Rcc::enabled(ul::D::W::bus, usart_gate_for(link_n)) && !pad_is_output<ul::D::WTx>() &&
                      !pad_is_output<ul::D::WRx>() && !LinkRxChannel::enabled() && !LinkTxChannel::enabled() &&
                      !link_live);
    bench.verdict("the LED's pad PB2 is not an output", !pad_is_output<Pin<'B', 2>>());
    // THE UART LETTERS' PREMISE, not a verdict of this letter: printed
    // when it holds, a skip when it does not.
    if (clock_ok) {
        print(serial, "  HCLK from the 8 MHz crystal: the UART letters' premise holds", crlf);
    } else {
        bench.skip("HCLK is not on the 8 MHz crystal: the UART letters' premise is absent");
    }
    bench.verdict("the ceiling is the Console's and interrupts are enabled",
                  P::ceiling == console_index && P::interrupts_enabled());
    if constexpr (device::has_fpu) {
        // FS, mstatus[14:13]: 3 Dirty. The crt leaves it Dirty (its fcsr
        // write), the scheduler's entry saves and cleans it at the first
        // preemption, and nothing of the pack touches a float after that.
        const uint32_t fs = (read_mstatus() >> 13) & 0x3u;
        print(serial, "  mstatus.FS = ", fs, " (0 off, 1 Initial, 2 Clean, 3 Dirty)", crlf);
        bench.verdict("the float unit not Dirty: no float written since the last preemption's save", fs != 3u);
    }
}

// =============================================================================
// t, u, v - the UART
// =============================================================================

constexpr uint32_t uart_rates[] = {460'800u, 921'600u};
constexpr uint16_t echo_lines = 200;
constexpr uint16_t sink_lines = 300;

void tt_lines() {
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
    // THE LEG'S PREMISE, MEASURED (the file header's v): streamed, the leg
    // is one gapless run of up to echo_lines x line_most characters, and the
    // echo's backlog grows by what this end's crystal runs fast of the far
    // one - two quartz crystals of 100 ppm each (an assumption: the boards
    // name no part) could differ by 200 ppm, 2.9 characters over the leg,
    // past the echo's two. So the pair is timed first (calibrate: the far
    // receiver stamps a run of this end's) and the leg runs only with this
    // end fast by at most two characters over the leg, the reading's stamp
    // bound added; otherwise it is skipped, its premise absent.
    constexpr uint32_t most_ppm = 2'000'000u / (static_cast<uint32_t>(echo_lines) * line_most);
    if (!ul::ensure()) {
        ul::release();
        return;
    }
    const ul::D::Timed lead = ul::D::calibrate();
    ul::release();
    const uint32_t lead_bound = ul::D::span_bound_ppm(ul::D::calib_rate, ul::D::calib_frames);
    print(serial, "  this end against the far chip: ", lead.ppm, " ppm (positive: this end fast; good to ", lead_bound,
          " ppm), the leg's ceiling ", most_ppm, " ppm", crlf);
    if (!lead.ok && ul::D::leg_refused) {
        bench.skip("the far chip refuses calibrate - it runs on its HSI - so the leg's premise cannot be measured");
        return;
    }
    if (!lead.ok) {
        bench.verdict("the far chip times a run of this end's before the leg (calibrate)", false);
        return;
    }
    if (lead.ppm + static_cast<int32_t>(lead_bound) > static_cast<int32_t>(most_ppm)) {
        bench.skip("this end's crystal runs too fast of the far chip's for the streamed leg: the echo's two "
                   "characters would not hold the backlog");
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
    print(serial, crlf, "boot: clk=", clock_ok ? "HSE8x18=144MHz" : "FAILED (no crystal)", " tick=", tick_ok ? "STK" : "FAILED",
          " ruler=STK spi", pair_n, "=", host_ok ? "host" : "FAILED", crlf);
    print(serial, "test_vx03_rubato_link - the SPI and UART stacks under Rubato on the ", device::part_name,
          " against ", peer_name, " (y: spi_peer, t u v: usart_peer)", crlf);
    bench.menu();
}

/// DMA2's gate, where either link's rows are DMA2's (SPI3's, UART4's); a
/// part whose links are both on DMA1 forms no Dma<2> at all.
template <bool on = (PairS::dma_rx_slot.controller == 2u || link_rx_slot.controller == 2u)>
void open_second_controller() {
    if constexpr (on) {
        Dma<on ? 2u : 1u>::open();
    }
}

} // namespace

// ---- target glue ------------------------------------------------------------
//
// Each vector is the binding of one arrangement of the links: where the
// part's link is another instance, the body is empty. A vector that posts
// is BRIO_CH32_VECTOR, a naked trampoline under the CH32V303's ilp32f
// whatever the part's arrangement, since every vector here posts on some
// part of the class.

BRIO_CH32_VECTOR(usart1_handler) {
    if (Serial::isr()) {
        brio::post<Console>(ConsoleEvent{console_rx});
    }
}

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_SCHEDULER_VECTOR(software_handler) { brio::scheduler_trap<K>(); }
BRIO_CH32_SCHEDULER_VECTOR(ecall_m_handler) { brio::scheduler_return<K>(); }

/// The pressure: TIM2's update, where it landed, and the post.
BRIO_CH32_VECTOR(tim2_handler) {
    Pulse::clear_flags(Pulse::update_flag);
    pressure_landed();
}

// The SPI host: its two channels' vectors (the engines' completion on the
// receive channel, an error on either) and the instance's own (a frame the
// engines lost, under the ERRIE a block on the engines raises).
[[gnu::always_inline]] inline void spi_engine_done(bool done) {
    if (done) {
        done_from_dma = true;
        dma_completions = dma_completions + 1u;
        brio::post<SpiArb>(brio::TransferDone{Host::status()});
    }
}
/// SPI2: DMA1's channel 4 receives, 5 transmits.
BRIO_CH32_VECTOR(dma1_channel4_handler) {
    if constexpr (!spi_on_third) {
        spi_engine_done(Host::dma_rx_isr());
    }
}
BRIO_CH32_VECTOR(dma1_channel5_handler) {
    if constexpr (!spi_on_third) {
        spi_engine_done(Host::dma_tx_isr());
    }
}
/// SPI3: DMA2's channel 1 receives, 2 transmits.
BRIO_CH32_VECTOR(dma2_channel1_handler) {
    if constexpr (spi_on_third) {
        spi_engine_done(Host::dma_rx_isr());
    }
}
BRIO_CH32_VECTOR(dma2_channel2_handler) {
    if constexpr (spi_on_third) {
        spi_engine_done(Host::dma_tx_isr());
    }
}
/// The instance's own vector: the engined host's error line, a frame the
/// engines lost ending the block (SpiHost::error_isr()).
BRIO_CH32_VECTOR(spi2_handler) {
    if constexpr (!spi_on_third) {
        spi_engine_done(Host::error_isr());
    }
}
BRIO_CH32_VECTOR(spi3_handler) {
    if constexpr (spi_on_third) {
        spi_engine_done(Host::error_isr());
    }
}

// The link port: the instance's vector (the idle line, a burst's first
// frame, the errors) and its two channels' (the ring's marks, a block's
// completion).
BRIO_CH32_VECTOR(usart3_handler) {
    if constexpr (!vx03link::on_fourth_port) {
        if (link_live && LinkPort::isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}
BRIO_CH32_VECTOR(dma1_channel3_handler) {
    if constexpr (!vx03link::on_fourth_port) {
        if (link_live && LinkPort::dma_isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}
BRIO_CH32_VECTOR(dma1_channel2_handler) {
    if constexpr (!vx03link::on_fourth_port) {
        if (link_live && LinkPort::dma_isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}
BRIO_CH32_VECTOR(uart4_handler) {
    if constexpr (vx03link::on_fourth_port) {
        if (link_live && LinkPort::isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}
BRIO_CH32_VECTOR(dma2_channel3_handler) {
    if constexpr (vx03link::on_fourth_port) {
        if (link_live && LinkPort::dma_isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}
BRIO_CH32_VECTOR(dma2_channel5_handler) {
    if constexpr (vx03link::on_fourth_port) {
        if (link_live && LinkPort::dma_isr()) {
            brio::post<LinePort>(brio::RxActivity{});
        }
    }
}

int main() {
    clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    tick_ok = brio::Ticker::init(clock);
    brio::Dma<1>::open();
    open_second_controller();
    CsPin::output(true);
    host_ok = Host::init(clock);
    Host::pad_speed(pair_pad_class);
    Pulse::init();
    (void)Pulse::configure(brio::TimConfig{.prescaler = 0, .period = 0xFFFFu});
    brio::Pfic::enable(Pulse::irq());
    brio::scheduler_init();

    bench.peer_proof(sl::peer_answers, sl::peer_wire);

    bench.second_letter('n', "the peer's command channel through the arbiter", tn_peer_link);
    bench.second_letter('o', "the matrix on the DMA engines: modes, widths, bit orders", to_matrix);
    bench.second_letter('p', "the ladders: the polled loop both widths, one frame on the engines, the engines, "
                      "every code",
                 tp_ladders);
    bench.second_letter('w', "the arbiter under pressure: three requesters, one bus", tw_arbiter);
    // Last in both keys (util/testbench.hpp, "A closing letter"): on a fresh
    // boot it catches only what the boot left; after `y` it judges what the
    // two-board letters left behind.
    bench.closing_letter('i', "dark: every object idle, nothing lit", ti_dark);
    bench.letter('t', "the UART received: numbered lines through the peer's echo", tt_lines, false);
    bench.letter('u', "the UART sent: a blast of numbered lines into the peer's sink", tu_blast, false);
    bench.letter('v', "the loan under preemption: a slow borrower at 921600", tv_loan, false);

    (void)serial_ok;
    brio::enable_interrupts();
    K::run();
}
