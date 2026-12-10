// test_rp2350_spi - the reference bench suite for this chip's SPI
// (rp2350/spi.hpp over datasheet 12.3, the ARM PL022 at revision r1p4):
// the host on its loop-back, the polled path and the DMA engines - the
// engine a request names, its refusals, the command rule, what each engine
// costs the core and the wire ended when a request ends - and
// util/spi_bus.hpp's arbiter with not one line changed - and,
// across the desk's link to the WeAct RP2040 running spi_peer, the host
// against a FOREIGN client in every mode, width and serve, the rate ladder
// against it on the polled loop and on the engines, the arbiter read back
// by a second chip, THIS CHIP AS THE CLIENT of a foreign PL022 host, and
// the client's answer pad in its three states.
//
// ONE SOURCE, BOTH ARCHITECTURES. Every letter runs on the Cortex-M33
// pair and on the Hazard3 pair, built from the rp2350-arm-* and
// rp2350-riscv-* presets. Nothing in this chapter differs between them:
// the block is one, its line is one system line under one numbering
// (3.8.4.2), and the handler names are the same on both.
//
// TWO INSTRUMENTS:
//
//  - THE LOOP-BACK (a..h): the PL022's LBM feeds the transmitter into the
//    receiver with nothing on the wire, which proves the frame sizes, the
//    four modes, every rate, the engines, the rules of the engine a request
//    names and the arbiter with no second peripheral. SPI0 hosts on the
//    pads the pair plan leaves it (rp2350_pair.hpp): SCK GP18 and TX GP19
//    on both boards, with RX GP16 and GP17 its select on the WeAct
//    RP2350B, and no receive pad and GP26 its select on the WeAct RP2350A,
//    whose GP16/GP17 are the I2C link; no wire is on those pads.
//  - THE DESK PARTNER (n, o, p, q, r, m and x): SPI1 on the pair plan's
//    pads - SCK, TX, RX and the select, 4.7 kOhm to the RP2040's 3V3:
//    GP10, GP11, GP8, GP9 on the A, GP30, GP31, GP28, GP41 on the B -
//    wired to the WeAct RP2040's GP10 / GP8 / GP11 / GP29
//    (docs/boards/weact-rp2350a.md, weact-rp2350b.md). That board runs `spi_peer`
//    (rp2040/src/apps/spi_peer.cpp: its client a PIO program, its host a
//    PL022), commanded IN BAND over the bus under test through
//    avrxt/src/apps/spi_link.hpp; the letters are the ones both Raspberry
//    Pi suites share, rp2040/src/apps/rp_spi_pair.hpp, whose header says
//    what they ask of a suite and derives the ceiling letter p judges to.
//    Every one of them runs through the partner-rail guard
//    (pair_power.hpp): an RP2040 pad is not failsafe.
//
// THE RULER IS TIMER0 (rp2350/timer.hpp): 64 bits of microseconds on a
// tick generator dividing clk_ref, independent of clk_sys. The platform
// timer (rp2350/mtime.hpp) is started too, because it is what
// rp2350/delay.hpp counts a Request's `cs_setup_us` on; and TIMER1 counts
// clk_sys itself (its SOURCE switched), letter f's cycles.
//
// THE ENGINES ARE THE ASYNCHRONOUS WAY (docs/design/spi-bus.md, "Two ways
// to run a request"): letters b, d, e and f run on the engined host,
// letters a and c on the one with both slots empty, which runs polled
// requests alone and refuses an asynchronous one (letter f judges it).
//
// What is exercised, letter by letter:
//   a  the block, WIRELESS: table 677 as the driver states it, the rate
//      arithmetic at this clk_peri (75 Mbit/s at the top), the PrimeCell
//      identity against the device description, the reset state, the
//      refusals; then the loop-back proven, sixteen frames polled
//   b  THE LOOP-BACK ON THE ENGINES: the four modes at 8 and 16 bits,
//      sixteen frames each asynchronous, byte-exact with one DMA
//      interrupt each; a command phase then a data phase; a read with no
//      out buffer; the select released; an empty request; and
//      cs_setup_us MEASURED on the ruler (polled)
//   c  THE POLLED PATH AT EVERY NAMED RATE, div2 to div256, 64 frames
//      each, timed on the ruler, the frame period reported - none faster
//      than its wire at the rate asked
//   d  THE DMA ENGINES on the loop: 128-byte blocks with and without a
//      command phase, ONE DMA interrupt a transaction (the transmit
//      engine reports errors alone), a polled read of 64 frames on that
//      host, the loop, no interrupt of either line, 16-bit frames ON THE ENGINES at a half-word
//      beat, and a 16-bit request naming dma on a misaligned buffer
//      refused, and exact polled. The first block and
//      the first polled request are timed TWICE, cold and then warm, with
//      the XIP cache's misses beside each: the first transaction after
//      the host is brought up runs its code out of the flash, and that -
//      not the engines - is what its figure measures; and THE RATE ON
//      THE WIRE - a frame inside an engined block timed (the difference
//      of a 2048- and a 256-frame block) against its SCK periods at the
//      rate asked, in modes 3 and 0 and at 16 bits
//   e  THE KERNEL: SpiBus (= BusMaster) over the engined SpiHost, replies
//      in order, the rejection, both sleep votes
//   f  THE ENGINE A REQUEST NAMES (rp2040/src/apps/rp_spi_async.hpp): the
//      refusal on the host with no engines, dma on the engines at one
//      frame, what they cannot carry refused, the command rule, and E and F
//      measured
//   t  WHEN A REQUEST ENDS, THE WIRE HAS ENDED (rp2040/src/apps/
//      rp_spi_async.hpp): the SCK pad read right after the end, polled and
//      on the engines, every mode, clk_peri / 65024 to / 2, and what the
//      vector's wait costs
//   g  A POLLED WAIT THAT RUNS OUT (rp2040/src/apps/rp_spi_async.hpp):
//      spi_stalled, the select released, the block reset, the next request
//      exact with no recover(), polled and on the engines, directly and
//      queued in SpiBus
//   h  A DMA BLOCK THE BUS REFUSES (rp2040/src/apps/rp_spi_async.hpp):
//      spi_dma_fault, the select released, the reset paid by the next
//      start(), that request exact with no recover(), directly and queued
//      in SpiBus
//   j  A REQUEST'S END AND THE ONE BUSY CHECK (rp2040/src/apps/rp_spi_async.hpp): a request
//      over one on the engines refused with nothing moved, the refusal in
//      start()'s answer and never read as spi_ok over 256 leads whose end lands
//      beside a refused call; a command phase that stalls or faults leaves the
//      select and the D/C high
//   u  A RELEASED REQUESTER, THE SAME OWNER AGAIN (rp2040/src/apps/rp_spi_async.hpp): SPI0 released with
//      its DMA enables set and frames standing, initialized again, one request
//      exact - and the control with no reset anywhere
//   k  A RECEIVE CHANNEL STARVED UNDER A BLOCK (rp2040/src/apps/rp_spi_async.hpp): the
//      channel paused while the transmit one runs, then one HIGH copy of the
//      flash beside each block - the request judged to END within a derived
//      bound, a failure status or every frame exact
//   n  THE PEER: ident (kind 0x08, on its crystal), ten pings, and the
//      dark listener woken by nothing
//   o  THE MATRIX: four modes, the client MSb and LSb first, 8- and 16-bit
//      frames, both of the peer's serves, each one held window; the
//      receive-only and answer-only serves; the CRC refused
//   p  THE LADDER: even divisors 256 to 2 on the polled host and the
//      engines (asynchronous), judged to the PIO client's derived ceiling
//   q  THE KERNEL against the peer: four transactions in one held window,
//      three on the engines and one polled, read back by the second chip
//   r  THE ROLES INVERT: this chip's PL022 client under the peer's PL022
//      host, its select the block's own frame signal - four modes, both
//      widths, three rates
//   m  THE PAD FACTS: the client's answer pad driven, under SOD and
//      released, each under a foreign host's burst
//   v  A WINDOW FRAMED BY HAND AFTER A FAULT: read by the foreign client and
//      read back from it, the four modes, no recover()
//   x  (outside z) the slip statistics: each mode ten times, two rates
//
// THE TWO KEYS (util/testbench.hpp, "A second set"): `z` runs the letters
// of this board alone (a to u, on the PL022's loop-back), whatever image
// the far board runs; `y` runs the two-board letters n, o, p, q, r, m, s,
// w and v with that board on `spi_peer`. Each letter of `y` proves its
// peer first - a ping spi_peer alone acknowledges with an ack frame
// (rp_spi_pair.hpp's peer_answers(), after the
// partner's rail) - and fails on "no peer answered"
// without it.
//
// build: boards = weact2350b,weact2350b-rv,weact2350a,weact2350a-rv
// build: monitor_speed = 115200

#include <stdint.h>

#include <variant>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "rp2350/clock.hpp"
#include "rp2350/core.hpp"
#include "rp2350/dma.hpp"
#include "rp2350/flash.hpp"
#include "rp2350/mtime.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/pio.hpp"
#include "rp2350/platform.hpp"
#include "rp2350/spi.hpp"
#include "rp2350/ticker.hpp"
#include "rp2350/timer.hpp"
#include "rp2350/uart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_spi_refusal.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: one file for every board
// that speaks it.
#include "../../../avrxt/src/apps/spi_link.hpp"

#include "pair_power.hpp"
#include "rp2350_pair.hpp"

namespace {

using namespace brio;

using SysClock = Clock<ClockSource::pll, 150'000'000UL>;
constexpr SysClock clock;
using P = Rp2350Platform<>;
using Micros = Timer<0>;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;

TwoKeyTestBench<Serial, 'y', 22> bench;

// SPI0 hosts on the pads the pair plan leaves it, on the loop-back: no
// wire is on those pads (rp2350_pair.hpp, the loop-back host).
constexpr SpiPins host_pins = rp2350pair::loop_host_pins;
using Host = SpiHost<0, host_pins>;
using HostTxEngine = DmaTxEngine<4, uint16_t>;
using HostRxEngine = DmaRxEngine<5, uint16_t>;
using DmaHost = SpiHost<0, host_pins, HostTxEngine, HostRxEngine>;
using CsPin = Pin<rp2350pair::loop_select>;
using DcPin = Pin<22>;
using SckPad = Pin<host_pins.sck>;

// SPI1 on the pair's wires (the header): the host with its GPIO select, the
// same with half-word engines on channels 6 and 7 (DMA_IRQ_1), the client
// on its select pad.
constexpr SpiPins link_host_pins = rp2350pair::spi_host_pins;
constexpr SpiPins link_client_pins = rp2350pair::spi_client_pins;
using LinkHost = SpiHost<1, link_host_pins>;
using LinkDmaHost = SpiHost<1, link_host_pins, DmaTxEngine<6, uint16_t, 1>, DmaRxEngine<7, uint16_t, 1>>;
using LinkClient = SpiClient<1, link_client_pins>;
using LinkCsPin = Pin<rp2350pair::spi_cs>;
using LinkTxPin = Pin<rp2350pair::spi_tx>;
constexpr uint8_t partner_kind = spilink::peer_rp2040;
constexpr const char* partner_text = "the WeAct RP2040";
constexpr uint32_t partner_sys_hz = 125'000'000;
/// The window counter of letter r: PIO1's machine 0 on the select pad,
/// the block's window where the plan puts it (GPIOBASE, 11.1.1: GPIO16..47
/// on the B, whose select is GP41; GPIO0..31 on the A).
using CountBlk = Pio<1>;
using CountSm = PioSm<1, 0>;
using GaugeSm = PioSm<1, 1>;
constexpr uint8_t count_cs_index = rp2350pair::spi_cs - rp2350pair::spi_pio_window_base;
void open_count_window() { (void)CountBlk::gpio_base(rp2350pair::spi_pio_window_base); }
/// nSSPOE reaches the client's answer pad: measured by letter m.
constexpr bool client_pad_follows_select = true;

// Which task owns each instance's vector at the moment.
enum class Spi0Owner : uint8_t { none, host, dma_host, wire_probe };
volatile Spi0Owner spi0_owner = Spi0Owner::none;
volatile uint32_t spi0_isr_entries = 0;
volatile uint32_t dma_isr_entries = 0;
volatile bool transfer_done = false;
volatile uint8_t transfer_status = 0;
volatile bool bus_ao_live = false;   // set around the work the DMA vector tests it in

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// TIMER0's microsecond count (rp2350/timer.hpp): one bus read, legal in
/// any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Micros::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);
/// Letter f's ruler: TIMER1 counting clk_sys (main() switches its SOURCE).
using Cycles = Timer<1>;
uint32_t cycles_now() { return Cycles::now_low(); }
/// The XIP cache's misses since its counters were cleared: what a cold
/// transaction pays to fetch its code out of the flash. The hits are read
/// first, so the reads' own fetches land on the accesses' side as hits.
uint32_t xip_misses() {
    const uint32_t hits = Xip::hits();
    return Xip::accesses() - hits;
}
/// What a miss adds to a wall, the least seen on this chip at the boot's XIP
/// setting: a line costs 66 to 82 cycles (docs/rp2350/spi.md's first item on the
/// XIP cache; rp_spi_async.hpp takes the least so as never to flatter a run).
constexpr uint32_t xip_line_cycles = 66u;
/// Letter h's bad buffer: the SIO's window, which 12.6.7 names as what the
/// DMA's bus ports cannot see ("SIO is not visible from the DMA bus ports"), a
/// bus error on a read and on a write (test_rp2350_dma's letter h and its write
/// verdict judge them). And the SRAM's range (2.2.3), a read past whose end the
/// fabric fails to decode.
constexpr uintptr_t bus_hole = 0xD0000000u;
constexpr uintptr_t sram_base = 0x20000000u;
constexpr uintptr_t sram_end = 0x20082000u;

// Aligned for the engines' half-word beat (letter d, the 16-bit frames).
/// Letter k's load: the flash's first byte through the XIP's alias that is
/// uncached and translated (rp2350/flash.hpp), which a DMA copy reads at the flash's own pace.
const uint8_t* starve_flash() { return reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(xip_nocache_base)); }

alignas(4) uint8_t tx_buf[256];
alignas(4) uint8_t rx_buf[256];
uint8_t cmd_buf[4];

void fill_pattern(uint8_t* p, uint16_t n, uint8_t seed) {
    for (uint16_t i = 0; i < n; ++i) {
        p[i] = static_cast<uint8_t>(seed + 3u * i);
    }
}
bool same(const uint8_t* a, const uint8_t* b, uint16_t n) {
    for (uint16_t i = 0; i < n; ++i) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

// ---- the host's transactions ----------------------------------------------------
void host_ready() {
    spi0_owner = Spi0Owner::none;
    bus_ao_live = false;
    (void)Host::init(clock);
    (void)CsPin::output(true);
    spi0_owner = Spi0Owner::host;
}

/// One transaction through a host, waited out. The status, or 0xFE.
template <typename H>
uint8_t xfer(const uint8_t* cmd, uint8_t cmd_len, const uint8_t* tx, uint8_t* rx, uint16_t len,
             SpiMode mode, SpiClock rate, SpiDataSize bits, bool polled, PinRef cs = CsPin::ref(),
             uint8_t cs_setup_us = 0) {
    typename H::Request r{};
    r.cs = cs;
    r.cs_setup_us = cs_setup_us;
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = len;
    r.mode = mode;
    r.clock = rate;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    transfer_done = false;
    spi0_isr_entries = 0;
    dma_isr_entries = 0;
    if (const BusStart answer = bus_start<H>(r); answer.ended) {
        return answer.status;
    }
    return brio::wait_until<Ruler>([] { return transfer_done; }, 200'000u) ? transfer_status : 0xFEu;
}

/// THE RATE ON THE WIRE, which a loop alone cannot tell: the time ONE FRAME
/// takes inside an engined block, from the difference of two asynchronous
/// blocks of 2048 and 256 frames - neither buffer named, the transmit engine
/// pouring its fixed cell and the receive engine its sink - so the fixed
/// cost of a transaction cancels; in thousandths of `bits` SCK periods
/// plus `gap_halves` half periods at the rate ASKED (clk_peri over the
/// divisor). The best of three of each block is taken.
uint32_t frame_permille(SpiClock rate, SpiMode mode, SpiDataSize bits, uint32_t gap_halves) {
    // No console line inside a block: drained first, the answer dropped (a
    // wedged console lengthens a block, and the best of three is taken).
    (void)brio::console_drain<Ruler, Serial>();
    auto best = [&](uint16_t n) {
        uint32_t least = 0xFFFFFFFFu;
        for (uint8_t k = 0; k < 3u; ++k) {
            const uint32_t t0 = Ruler::now();
            (void)xfer<DmaHost>(nullptr, 0, nullptr, nullptr, n, mode, rate, bits, false);
            const uint32_t took = Ruler::now() - t0;
            least = took < least ? took : least;
        }
        return least;
    };
    const uint32_t big = best(2048);
    const uint32_t small = best(256);
    const uint32_t width = bits == SpiDataSize::bits16 ? 16u : 8u;
    // The frames' time in nanoseconds at the rate asked, 1792 of them.
    const uint64_t want_ns = 1792ull * (2u * width + gap_halves) * rate.divisor() * 1'000'000'000ull /
                             (2ull * SysClock::pclk_hz);
    const uint64_t got_ns = static_cast<uint64_t>(big - small) * 1000u;
    return want_ns == 0u ? 0u : static_cast<uint32_t>(1000ull * got_ns / want_ns);
}

bool wire_ok(uint32_t permille) { return permille >= 990u && permille <= 1030u; }

// =============================================================================
// a - the block, wireless
// =============================================================================
void ta_block() {
    bench.verdict("table 677 as the driver states it: the groups of four are RX, CSn, SCK, TX and "
                  "the instance is bit 3 of the pad - SPI0 on 2/6/18/22/34/38 (SCK), SPI1 on "
                  "10/14/26/30/42/46, with no second function column anywhere",
                  spi_sck_pin(0, 2) && spi_sck_pin(0, 22) && spi_sck_pin(0, 38) &&
                      spi_tx_pin(0, 7) && spi_rx_pin(0, 32) && spi_cs_pin(0, 33) &&
                      spi_sck_pin(1, 14) && spi_sck_pin(1, 46) && spi_tx_pin(1, 47) &&
                      spi_rx_pin(1, 28) && !spi_sck_pin(0, 10) && !spi_tx_pin(1, 19) &&
                      !spi_pins_valid(0, {.sck = 10, .tx = 19}));
    const auto top = spi_clock_for(SysClock::pclk_hz, 75'000'000);
    const auto twelfth = spi_clock_for(SysClock::pclk_hz, 12'500'000);
    const auto one = spi_clock_for(SysClock::pclk_hz, 1'000'000);
    print(serial, "  clk_peri=", SysClock::pclk_hz, " Hz; the fastest under 75 MHz: ",
          top ? top->cpsdvsr : 0u, " x ", top ? top->scr + 1u : 0u, " = ",
          top ? spi_sck_hz(SysClock::pclk_hz, *top) : 0u, " Hz; under 12.5 MHz: ",
          twelfth ? spi_sck_hz(SysClock::pclk_hz, *twelfth) : 0u, "; under 1 MHz: ",
          one ? spi_sck_hz(SysClock::pclk_hz, *one) : 0u, crlf);
    print(serial, "  (12.3.4.4's worked example names 70.5 Mbit/s at a clk_peri of 150 MHz; its own "
                  "equation gives clk_peri / 2, which is what the chooser computes)", crlf);
    bench.verdict("the rate chooser at 150 MHz: clk_peri / 2 at the top (75 MHz), the client's "
                  "twelfth exact at 12.5 MHz, 1 MHz exact, and nothing under 2306 Hz (254 x 256)",
                  top && top->divisor() == 2u && spi_sck_hz(SysClock::pclk_hz, *top) == 75'000'000u &&
                      twelfth && spi_sck_hz(SysClock::pclk_hz, *twelfth) == 12'500'000u &&
                      one && spi_sck_hz(SysClock::pclk_hz, *one) == 1'000'000u &&
                      !spi_clock_for(SysClock::pclk_hz, 2'306).has_value());
    using S = Pl022<0>;
    const bool reset_ok = S::reset();
    print(serial, "  SPI0 after reset: SSPSR=", hex(S::flags()), " enabled=", S::enabled(),
          " bits=", S::bits(), crlf);
    bench.verdict("the block's reset state: both FIFOs empty, the transmit one not full, disabled",
                  reset_ok && (S::flags() & (SpiFlag::tx_empty | SpiFlag::tx_not_full)) ==
                                  (SpiFlag::tx_empty | SpiFlag::tx_not_full) &&
                      !S::rx_not_empty() && !S::enabled());
    // The PrimeCell identity, which the device description states as the
    // registers' own reset values (12.3.5). SPI1 is taken out of reset
    // before its copy is read: a block this controller still holds is
    // not there to be read either.
    const bool s1_ok = Pl022<1>::reset();
    const uint32_t pid0 = S::regs().SSPPERIPHID0;
    const uint32_t pid1 = S::regs().SSPPERIPHID1;
    const uint32_t pid2 = S::regs().SSPPERIPHID2;
    const uint32_t pid3 = S::regs().SSPPERIPHID3;
    const uint32_t cid = (S::regs().SSPPCELLID3 << 24) | (S::regs().SSPPCELLID2 << 16) |
                         (S::regs().SSPPCELLID1 << 8) | S::regs().SSPPCELLID0;
    print(serial, "  SSPPERIPHID 0..3 = ", hex(pid0), " ", hex(pid1), " ", hex(pid2), " ", hex(pid3),
          " (the revision field reads ", (pid2 >> 4) & 0xFu, "); SSPPCELLID = ", hex(cid), crlf);
    bench.verdict("the PrimeCell identification registers read what this chip's own description "
                  "states for them, and SPI1's read the same",
                  pid0 == SPI_SSPPERIPHID0_RESET && pid1 == SPI_SSPPERIPHID1_RESET &&
                      pid2 == SPI_SSPPERIPHID2_RESET && pid3 == SPI_SSPPERIPHID3_RESET &&
                      cid == ((SPI_SSPPCELLID3_RESET << 24) | (SPI_SSPPCELLID2_RESET << 16) |
                              (SPI_SSPPCELLID1_RESET << 8) | SPI_SSPPCELLID0_RESET) &&
                      s1_ok && Pl022<1>::regs().SSPPERIPHID2 == pid2);
    Pl022<1>::hold();   // back where the reset controller had it
    bench.verdict("a 3-bit and a 17-bit frame, an odd prescaler, a host with its output disabled "
                  "are refused",
                  !S::configure({.bits = 3}) && !S::configure({.bits = 17}) &&
                      !S::configure({.clock = SpiClock{3, 0}}) &&
                      !S::configure({.output_disabled = true}));
    bench.verdict("a 12-bit TI configuration is taken and reads back",
                  S::configure({.format = SpiFormat::ti, .bits = 12}) && S::bits() == 12u);
    S::enable(true);
    bench.verdict("and nothing is configured while enabled", !S::configure({}));
    S::enable(false);

    // THE INSTRUMENT: the loop-back, polled.
    host_ready();
    Host::loopback(true);
    fill_pattern(tx_buf, 16, 0x21);
    const uint8_t st = xfer<Host>(nullptr, 0, tx_buf, rx_buf, 16, SpiMode::mode0, SpiClocks::div16,
                                  SpiDataSize::bits8, true);
    print(serial, "  the loop-back, sixteen frames polled: status ", st, ", ", spi0_isr_entries,
          " interrupt entries, ", same(tx_buf, rx_buf, 16) ? "byte-exact" : "MISMATCH",
          ", cs released=", CsPin::read_out(), crlf);
    bench.verdict("LBM feeds the transmitter into the receiver: sixteen frames byte-exact with "
                  "nothing on the wire, polled inside start(), the instance's line never entered",
                  st == spi_ok && same(tx_buf, rx_buf, 16) && spi0_isr_entries == 0u);
    Host::release();
}

// =============================================================================
// b - the loop-back on the engines
// =============================================================================
void dma_host_ready() {
    spi0_owner = Spi0Owner::none;
    bus_ao_live = false;
    (void)DmaHost::init(clock);
    (void)CsPin::output(true);
    spi0_owner = Spi0Owner::dma_host;
}

void tb_loop() {
    dma_host_ready();
    DmaHost::loopback(true);
    const SpiMode modes[] = {SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    uint8_t exact = 0;
    for (uint8_t m = 0; m < 4u; ++m) {
        for (uint8_t w = 0; w < 2u; ++w) {
            const SpiDataSize bits = w == 0u ? SpiDataSize::bits8 : SpiDataSize::bits16;
            const uint16_t bytes = static_cast<uint16_t>(16u * (w + 1u));
            fill_pattern(tx_buf, bytes, static_cast<uint8_t>(0x10u * m + w));
            for (uint16_t i = 0; i < bytes; ++i) {
                rx_buf[i] = 0xEE;
            }
            const uint8_t st = xfer<DmaHost>(nullptr, 0, tx_buf, rx_buf, 16, modes[m],
                                             SpiClocks::div16, bits, false);
            const bool ok = st == spi_ok && same(tx_buf, rx_buf, bytes) && dma_isr_entries == 1u;
            print(serial, "  mode ", m, w == 0u ? "  8-bit" : " 16-bit", ": status=", st,
                  " DMA entries ", dma_isr_entries, ok ? "  byte-exact" : "  MISMATCH", crlf);
            if (ok) {
                ++exact;
            }
        }
    }
    bench.verdict("the four modes at 8 and 16 bits, sixteen frames each asynchronous on the engines, "
                  "byte-exact with one DMA interrupt each",
                  exact == 8u);
    cmd_buf[0] = 0x9F;
    cmd_buf[1] = 0x00;
    fill_pattern(tx_buf, 32, 0x77);
    for (uint16_t i = 0; i < 32; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t st = xfer<DmaHost>(cmd_buf, 2, tx_buf, rx_buf, 32, SpiMode::mode0, SpiClocks::div8,
                                     SpiDataSize::bits8, false);
    bench.verdict("a two-frame command phase then 32 data frames: the data read back exact, "
                  "the command's echo discarded",
                  st == spi_ok && same(tx_buf, rx_buf, 32));
    for (uint16_t i = 0; i < 32; ++i) {
        rx_buf[i] = 0x00;
    }
    const uint8_t rd = xfer<DmaHost>(nullptr, 0, nullptr, rx_buf, 32, SpiMode::mode0, SpiClocks::div8,
                                     SpiDataSize::bits8, false);
    bool ff = true;
    for (uint16_t i = 0; i < 32; ++i) {
        ff = ff && rx_buf[i] == 0xFFu;
    }
    bench.verdict("a read with no out buffer clocks 0xFF dummies (and reads them back on the loop)",
                  rd == spi_ok && ff);
    bench.verdict("the chip select is released after every transaction", CsPin::read_out());
    bench.verdict("an empty request completes on the spot",
                  xfer<DmaHost>(nullptr, 0, nullptr, nullptr, 0, SpiMode::mode0, SpiClocks::div8,
                                SpiDataSize::bits8, false) == spi_ok);
    spi0_owner = Spi0Owner::none;
    DmaHost::release();

    host_ready();
    Host::loopback(true);
    // cs_setup_us, on the platform timer (rp2350/delay.hpp). The same
    // sixteen frames twice, once with 200 us of settling asked for before
    // the first clock.
    fill_pattern(tx_buf, 16, 0x55);
    // THE MEASUREMENT IS A DIFFERENCE BETWEEN TWO TRANSACTIONS, so the
    // two must cost the same but for the wait - and the FIRST polled
    // transaction of a cold image does not: it pays the XIP cache's fill
    // for the polled path, which no letter before this one has walked.
    // Measured, that fill is worth some six microseconds on the Hazard3
    // half and under one on the Cortex-M33 one, which is three per cent
    // of the 200 us being weighed. One unjudged round of each warms it -
    // the second with a wait of its own, for the wait's path (the delay
    // and the platform timer's reads) is the one the bare transaction
    // never walks, and cold it was measured at two to three microseconds
    // more on the Hazard3 half (206 and 207 against 205).
    (void)xfer<Host>(nullptr, 0, tx_buf, rx_buf, 16, SpiMode::mode0, SpiClocks::div16,
                     SpiDataSize::bits8, true);
    (void)xfer<Host>(nullptr, 0, tx_buf, rx_buf, 16, SpiMode::mode0, SpiClocks::div16,
                     SpiDataSize::bits8, true, CsPin::ref(), 1);
    uint32_t t0 = Ruler::now();
    const uint8_t bare = xfer<Host>(nullptr, 0, tx_buf, rx_buf, 16, SpiMode::mode0,
                                    SpiClocks::div16, SpiDataSize::bits8, true);
    const uint32_t bare_us = Ruler::now() - t0;
    t0 = Ruler::now();
    const uint8_t settled = xfer<Host>(nullptr, 0, tx_buf, rx_buf, 16, SpiMode::mode0,
                                       SpiClocks::div16, SpiDataSize::bits8, true, CsPin::ref(), 200);
    const uint32_t settled_us = Ruler::now() - t0;
    print(serial, "  a polled transaction of sixteen frames: ", bare_us, " us bare, ", settled_us,
          " us with cs_setup_us=200 (the difference ", settled_us - bare_us, ")", crlf);
    // The wait is served on the platform timer and measured on TIMER0:
    // two counters of the same microsecond with unrelated phases, so the
    // difference is the 200 asked for plus at most a count from each.
    bench.verdict("cs_setup_us is spent between the select and the first clock, on the platform "
                  "timer: 200 us asked for, and the difference between two otherwise identical "
                  "transactions is 198 to 205 us",
                  bare == spi_ok && settled == spi_ok && settled_us > bare_us &&
                      settled_us - bare_us >= 198u && settled_us - bare_us <= 205u);
    Host::release();
}

// =============================================================================
// c - the polled path at every named rate
// =============================================================================
void tc_rates() {
    host_ready();
    Host::loopback(true);
    const SpiClock rates[] = {SpiClocks::div2, SpiClocks::div4, SpiClocks::div8, SpiClocks::div16,
                              SpiClocks::div32, SpiClocks::div64, SpiClocks::div128,
                              SpiClocks::div256};
    uint8_t exact = 0;
    uint8_t never_early = 0;
    for (uint8_t k = 0; k < 8u; ++k) {
        fill_pattern(tx_buf, 64, static_cast<uint8_t>(0xA0u + k));
        for (uint16_t i = 0; i < 64; ++i) {
            rx_buf[i] = 0xEE;
        }
        const uint32_t t0 = Ruler::now();
        const uint8_t st = xfer<Host>(nullptr, 0, tx_buf, rx_buf, 64, SpiMode::mode0, rates[k],
                                      SpiDataSize::bits8, true);
        const uint32_t took = Ruler::now() - t0;
        const bool ok = st == spi_ok && same(tx_buf, rx_buf, 64);
        // Eight bits at clk_peri / divisor, in nanoseconds.
        const uint32_t wire_ns = 8u * 1000u * rates[k].divisor() / 150u;
        print(serial, "  div", rates[k].divisor(), " (", Host::sck_hz(rates[k]) / 1000u,
              " kHz): 64 frames in ", took, " us, ", took * 1000u / 64u,
              " ns a frame (the wire alone ", wire_ns, ")", ok ? "  exact" : "  MISMATCH", crlf);
        if (ok) {
            ++exact;
        }
        if (took * 1000u >= 64u * wire_ns) {
            ++never_early;
        }
    }
    bench.verdict("every named rate from clk_peri / 2 to / 256 carries 64 frames byte-exact on "
                  "the polled path",
                  exact == 8u);
    bench.verdict("and none is faster than its wire: 64 frames take at least eight SCK periods each "
                  "at the rate asked (the polled path's own cost the rest; letter d times the wire)",
                  never_early == 8u);
    Host::release();
}

// =============================================================================
// d - the DMA engines on the loop
// =============================================================================
void td_dma() {
    dma_host_ready();
    DmaHost::loopback(true);
    fill_pattern(tx_buf, 128, 0x31);
    for (uint16_t i = 0; i < 128; ++i) {
        rx_buf[i] = 0xEE;
    }
    // THE FIRST TRANSACTION AFTER THE HOST IS BROUGHT UP runs its code out
    // of the flash, line by line into the XIP cache; the same block again
    // runs it out of the cache. Both are timed, the misses beside each.
    Xip::reset_counters();
    uint32_t t0 = Ruler::now();
    dma_isr_entries = 0;
    const uint8_t st = xfer<DmaHost>(nullptr, 0, tx_buf, rx_buf, 128, SpiMode::mode0,
                                     SpiClocks::div4, SpiDataSize::bits8, false);
    const uint32_t took = Ruler::now() - t0;
    const uint32_t cold_misses = xip_misses();
    const uint32_t line_entries = dma_isr_entries;
    const bool exact = same(tx_buf, rx_buf, 128);
    const bool released = CsPin::read_out();
    for (uint16_t i = 0; i < 128; ++i) {
        rx_buf[i] = 0xEE;
    }
    Xip::reset_counters();
    t0 = Ruler::now();
    const uint8_t st_warm = xfer<DmaHost>(nullptr, 0, tx_buf, rx_buf, 128, SpiMode::mode0,
                                          SpiClocks::div4, SpiDataSize::bits8, false);
    const uint32_t took_warm = Ruler::now() - t0;
    const uint32_t warm_misses = xip_misses();
    print(serial, "  128 bytes on the engines at div4 (37.5 MHz): status ", st, " in ", took,
          " us cold (", cold_misses, " XIP misses), ", took_warm, " us warm (", warm_misses,
          " misses, status ", st_warm, ", ", same(tx_buf, rx_buf, 128) ? "exact" : "MISMATCH",
          "); the wire alone ", 128u * 8u * 4u / 150u, ", with mode 0's gap of 1.5 bit "
          "periods a frame ", 128u * (8u * 4u + 6u) / 150u, "; ", exact ? "byte-exact" : "MISMATCH",
          ", cs released=", released, ", DMA line entries ", line_entries, crlf);
    bench.verdict("a 128-byte block through the two engines, ISR-completed, byte-exact and the "
                  "select released",
                  st == spi_ok && exact && released);
    bench.verdict("ONE DMA interrupt for the transaction: the receive block's completion, the "
                  "transmit engine reporting errors alone",
                  line_entries == 1u);
    cmd_buf[0] = 0x0B;
    fill_pattern(tx_buf, 32, 0x41);
    for (uint16_t i = 0; i < 32; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t st2 = xfer<DmaHost>(cmd_buf, 1, tx_buf, rx_buf, 32, SpiMode::mode0,
                                      SpiClocks::div8, SpiDataSize::bits8, false);
    const uint32_t entries2 = dma_isr_entries;
    bench.verdict("a command frame polled inside start(), then 32 data frames on the engines: exact, "
                  "one DMA interrupt",
                  st2 == spi_ok && same(tx_buf, rx_buf, 32) && entries2 == 1u);
    fill_pattern(tx_buf, 64, 0x51);
    for (uint16_t i = 0; i < 64; ++i) {
        rx_buf[i] = 0xEE;
    }
    // A POLLED READ IS THE LOOP on a host with engines too, at a length and a
    // rate where the loop's turn outlasts the wire's frame: no interrupt of
    // either line, so no vector is asked of it, and exact. Its own first run,
    // and the same request warm.
    Xip::reset_counters();
    t0 = Ruler::now();
    const uint8_t st3 = xfer<DmaHost>(cmd_buf, 1, tx_buf, rx_buf, 64, SpiMode::mode3,
                                      SpiClocks::div2, SpiDataSize::bits8, true);
    const uint32_t took3 = Ruler::now() - t0;
    const uint32_t cold3 = xip_misses();
    const bool exact3 = same(tx_buf, rx_buf, 64);
    const uint32_t entries3 = dma_isr_entries;
    const uint32_t spi3 = spi0_isr_entries;
    Xip::reset_counters();
    t0 = Ruler::now();
    const uint8_t st3_warm = xfer<DmaHost>(cmd_buf, 1, tx_buf, rx_buf, 64, SpiMode::mode3,
                                           SpiClocks::div2, SpiDataSize::bits8, true);
    const uint32_t took3_warm = Ruler::now() - t0;
    const uint32_t warm3 = xip_misses();
    print(serial, "  polled at div2 (75 MHz), mode 3, on the engined host, a command frame and 64 data "
          "frames: status ", st3, " in ", took3, " us cold (", cold3, " XIP misses), ", took3_warm,
          " us warm (", warm3, " misses, status ", st3_warm, "), ", entries3,
          " DMA interrupt(s); the wire alone ", 65u * 8u * 2u / 150u, crlf);
    bench.verdict("a polled read of 64 frames on the engined host runs the loop inside start(): "
                  "exact, no interrupt of either line",
                  st3 == spi_ok && exact3 && entries3 == 0u && spi3 == 0u);
    // THE BEAT IS THE FRAME: 16-bit frames on aligned buffers ride the
    // engines as half-words - no SPI interrupt at all - and the low-first
    // byte buffer comes back exact.
    fill_pattern(tx_buf, 128, 0x61);
    for (uint16_t i = 0; i < 128; ++i) {
        rx_buf[i] = 0xEE;
    }
    dma_isr_entries = 0;
    Xip::reset_counters();
    t0 = Ruler::now();
    const uint8_t st4 = xfer<DmaHost>(nullptr, 0, tx_buf, rx_buf, 64, SpiMode::mode3,
                                      SpiClocks::div4, SpiDataSize::bits16, false);
    const uint32_t took4 = Ruler::now() - t0;
    const uint32_t cold4 = xip_misses();
    const bool exact4 = same(tx_buf, rx_buf, 128);
    const uint32_t spi4 = spi0_isr_entries;
    const uint32_t line4 = dma_isr_entries;
    for (uint16_t i = 0; i < 128; ++i) {
        rx_buf[i] = 0xEE;
    }
    Xip::reset_counters();
    t0 = Ruler::now();
    const uint8_t st4_warm = xfer<DmaHost>(nullptr, 0, tx_buf, rx_buf, 64, SpiMode::mode3,
                                           SpiClocks::div4, SpiDataSize::bits16, false);
    const uint32_t took4_warm = Ruler::now() - t0;
    const uint32_t warm4 = xip_misses();
    print(serial, "  64 16-bit frames on the engines at div4, mode 3: status ", st4, " in ", took4,
          " us cold (", cold4, " XIP misses), ", took4_warm, " us warm (", warm4, " misses, status ",
          st4_warm, ", ", same(tx_buf, rx_buf, 128) ? "exact" : "MISMATCH", "); the wire alone ",
          64u * 16u * 4u / 150u, " (mode 3: no frame gap); ", exact4 ? "exact" : "MISMATCH",
          ", SPI line entries ", spi4, ", DMA line entries ", line4, crlf);
    bench.verdict("16-bit frames ride the engines at a half-word beat, exact, with no SPI "
                  "interrupt and one DMA interrupt",
                  st4 == spi_ok && exact4 && spi4 == 0u && line4 == 1u);
    // A buffer one byte off a half-word cannot be a run of half-words: a request
    // naming dma is refused, and the same request polled is exact.
    fill_pattern(tx_buf + 1, 32, 0x71);
    for (uint16_t i = 0; i < 33; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t st4b = xfer<DmaHost>(nullptr, 0, tx_buf + 1, rx_buf + 1, 16, SpiMode::mode3,
                                       SpiClocks::div16, SpiDataSize::bits16, false);
    bench.verdict("16-bit frames naming dma on a misaligned buffer are refused, the in buffer untouched, no "
                  "interrupt of either line; polled, the same request is exact",
                  st4b == spi_rejected && rx_buf[1] == 0xEEu && spi0_isr_entries == 0u && dma_isr_entries == 0u &&
                      xfer<DmaHost>(nullptr, 0, tx_buf + 1, rx_buf + 1, 16, SpiMode::mode3, SpiClocks::div16,
                                    SpiDataSize::bits16, true) == spi_ok &&
                      same(tx_buf + 1, rx_buf + 1, 32));
    for (uint16_t i = 0; i < 16; ++i) {
        rx_buf[i] = 0x00;
    }
    const uint8_t st5 = xfer<DmaHost>(nullptr, 0, nullptr, rx_buf, 16, SpiMode::mode0,
                                      SpiClocks::div16, SpiDataSize::bits8, false);
    bool ff = true;
    for (uint16_t i = 0; i < 16; ++i) {
        ff = ff && rx_buf[i] == 0xFFu;
    }
    bench.verdict("a read with no out buffer goes through the transmit engine's fixed 0xFF cell",
                  st5 == spi_ok && ff);
    // THE RATE ON THE WIRE inside a block: mode 3 runs frame to frame with
    // no gap (SPH = 1), mode 0 with the 1.5 SCK periods the block's frame
    // gap takes (docs/rp2350/spi.md, the engines' bench findings).
    const uint32_t m3_div4 = frame_permille(SpiClocks::div4, SpiMode::mode3, SpiDataSize::bits8, 0);
    const uint32_t m3_div16 = frame_permille(SpiClocks::div16, SpiMode::mode3, SpiDataSize::bits8, 0);
    const uint32_t m3_div64 = frame_permille(SpiClocks::div64, SpiMode::mode3, SpiDataSize::bits8, 0);
    const uint32_t m0_div16 = frame_permille(SpiClocks::div16, SpiMode::mode0, SpiDataSize::bits8, 3);
    const uint32_t w16_div16 = frame_permille(SpiClocks::div16, SpiMode::mode3, SpiDataSize::bits16, 0);
    print(serial, "  a frame inside an engined block, in thousandths of its wire time at the rate "
          "asked: mode 3 div4 ", m3_div4, ", div16 ", m3_div16, ", div64 ", m3_div64, "; mode 0 "
          "div16 (with 1.5 SCK of gap) ", m0_div16, "; 16-bit mode 3 div16 ", w16_div16, crlf);
    bench.verdict("THE ENGINES RUN AT THE RATE ASKED: a frame inside a block takes its SCK periods "
                  "at clk_peri over the divisor - div4, div16 and div64 in mode 3, div16 in mode 0 "
                  "with its gap and in 16-bit frames - each -1 % to +3 %",
                  wire_ok(m3_div4) && wire_ok(m3_div16) && wire_ok(m3_div64) && wire_ok(m0_div16) &&
                      wire_ok(w16_div16));
    spi0_owner = Spi0Owner::none;
    DmaHost::release();
}

// =============================================================================
// e - the kernel over the bus
// =============================================================================
namespace kl {

/// Over the engined host: a request naming dma rides the engines and
/// completes on the DMA line.
using SpiArb = SpiBus<DmaHost, P, 4>;

uint8_t out_a[8];
uint8_t out_b[8];
uint8_t in_a[8];

class Probe {
public:
    using Event = std::variant<SpiDone, SleepVote>;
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
        match(e,
              [](const SpiDone& d) {
                  if (n < 8u) {
                      replies[n] = d.status;
                  }
                  ++n;
                  if (d.status == spi_rejected) {
                      ++rejected;
                  }
              },
              [](const SleepVote& v) {
                  ++votes;
                  last_vote = v.ok;
              });
    }
};

using BusKernel = Tenuto<P, Probe, SpiArb>;

void pump() {
    TimeEvents<P>::process();
    while (BusKernel::step()) {
        TimeEvents<P>::process();
    }
}
/// The kernel pumped until `want` replies or `ms` have passed; a reply that
/// never came shows in the letter's count of them, which it judges.
void pump_until(uint8_t want, uint32_t ms) {
    (void)brio::wait_until<Ruler>(
        [want] {
            pump();
            return Probe::n >= want;
        },
        ms * 1000u);
    pump();
}

DmaHost::Request request(const uint8_t* tx, uint8_t* rx, bool polled) {
    DmaHost::Request r{};
    r.cs = CsPin::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    r.cmd_len = 0;
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = 8;
    r.mode = SpiMode::mode0;
    r.clock = SpiClocks::div16;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    r.reply = reply_to<Probe, SpiDone>();
    return r;
}

}  // namespace kl

void te_kernel() {
    dma_host_ready();
    DmaHost::loopback(true);
    kl::BusKernel::init_all();
    bus_ao_live = true;
    fill_pattern(kl::out_a, 8, 0x01);
    fill_pattern(kl::out_b, 8, 0x02);
    for (uint8_t i = 0; i < 4u; ++i) {
        post<kl::SpiArb>(kl::request(kl::out_a, (i == 3u) ? kl::in_a : nullptr, i == 1u));
    }
    kl::pump_until(4, 300);
    print(serial, "  four queued transactions (one polled): replies ", kl::Probe::n, " [",
          kl::Probe::replies[0], " ", kl::Probe::replies[1], " ", kl::Probe::replies[2], " ",
          kl::Probe::replies[3], "]", crlf);
    bench.verdict("four transactions through SpiBus, four replies - util/spi_bus.hpp and "
                  "util/bus_master.hpp unchanged on both of this chip's architectures",
                  kl::Probe::n == 4u);
    bench.verdict("... every one spi_ok, on the engines and polled interleaved on one bus",
                  kl::Probe::replies[0] == spi_ok && kl::Probe::replies[1] == spi_ok &&
                      kl::Probe::replies[2] == spi_ok && kl::Probe::replies[3] == spi_ok);
    bench.verdict("and the last one's read-back is the pattern, through the arbiter",
                  same(kl::out_a, kl::in_a, 8));
    kl::Probe::clear_tally();
    for (uint8_t i = 0; i < 6u; ++i) {
        post<kl::SpiArb>(kl::request(kl::out_b, nullptr, false));
    }
    kl::pump_until(6, 300);
    print(serial, "  six posted into a four-deep queue: replies ", kl::Probe::n, ", rejected ",
          kl::Probe::rejected, crlf);
    bench.verdict("the arbiter rejects what it cannot queue, immediately", kl::Probe::rejected != 0u);
    bench.verdict("... and every request is still answered exactly once", kl::Probe::n == 6u);
    kl::Probe::clear_tally();
    post<kl::SpiArb>(PrepareSleep{.depth = SleepDepth::standby,
                                  .reply = reply_to<kl::Probe, SleepVote>()});
    kl::pump();
    bench.verdict("an IDLE bus votes for the sleep", kl::Probe::votes == 1u && kl::Probe::last_vote);
    kl::Probe::clear_tally();
    post<kl::SpiArb>(kl::request(kl::out_a, nullptr, false));
    post<kl::SpiArb>(PrepareSleep{.depth = SleepDepth::standby,
                                  .reply = reply_to<kl::Probe, SleepVote>()});
    kl::pump();
    kl::pump_until(2, 100);
    bench.verdict("a BUSY bus votes against it", kl::Probe::votes == 1u && !kl::Probe::last_vote);
    bus_ao_live = false;
    spi0_owner = Spi0Owner::none;
    DmaHost::release();
}

// THE ASYNCHRONOUS WAY, letter f - written once for both Raspberry Pi
// suites, over the names above.
#include "../../../rp2040/src/apps/rp_spi_async.hpp"

// THE TWO-BOARD LETTERS, over the names above - in a namespace of their
// own, where CsPin and TxPin are the link's.
namespace link {
using CsPin = LinkCsPin;
using TxPin = LinkTxPin;
#include "../../../rp2040/src/apps/rp_spi_pair.hpp"
}  // namespace link

/// The second set's peer proof: the partner's rail first (pair_power.hpp: an
/// RP2040 pad is not failsafe, and the proof drives SPI1 and the select),
/// then spi_peer's ping (rp_spi_pair.hpp's peer_answers()).
bool rail_and_peer() {
    return pair::partner_rail_up(clock, [](const char* why) { brio::print(serial, why, brio::crlf); }) &&
           link::peer_answers();
}

void banner() {
    print(serial, crlf,
          rp2350pair::board_a ? "test_rp2350_spi - the RP2350 SPI (datasheet 12.3, the PL022): SPI0 hosts on "
                                "GP18/19 + GP26, on the loop-back; clk_peri="
                              : "test_rp2350_spi - the RP2350 SPI (datasheet 12.3, the PL022): SPI0 hosts on "
                                "GP18/19/16 + GP17, on the loop-back; clk_peri=",
          SysClock::pclk_hz, " Hz, core=",
          core_kind == CoreKind::hazard3 ? "Hazard3" : "Cortex-M33", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
//
// The instance lines and the DMA line, bound by the names the crt gives
// them - the same names on both architectures, through the Arm vector
// table on one and Hazard3's own dispatch on the other.

extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }

/// SPI0's engined host at an end, from either of its two bodies: the
/// status as a flag and, for the arbiter, a TransferDone.
[[gnu::always_inline]] inline void spi0_ended() {
    transfer_status = DmaHost::status();
    transfer_done = true;
    if (bus_ao_live) {
        brio::post<kl::SpiArb>(brio::TransferDone{DmaHost::status()});
    }
}

/// SPI0's own line, counted (the letters judge that none comes but letter
/// k's): a block on DmaHost's engines arms the receive overrun there, and the
/// host's error_isr() ends such a block; for any other owner the sources are
/// masked.
extern "C" void isr_spi0() {
    spi0_isr_entries = spi0_isr_entries + 1u;
    if (spi0_owner == Spi0Owner::dma_host || spi0_owner == Spi0Owner::wire_probe) {
        if (DmaHost::error_isr()) {
            spi0_ended();
        }
        return;
    }
    brio::Pl022<0>::interrupts(brio::SpiInterrupt::all, false);
}

/// SPI1's vector, the client's in letters r, m and s: in SRAM (the
/// program's `.fast_text`) like the body it calls, so that no entry waits on
/// the XIP cache for the vector's own lines - letter s's overrun count
/// assumes an entry that clears ROR well inside a frame at /64.
extern "C" [[gnu::section(".fast_text")]] void isr_spi1() { link::pair_spi_isr(); }
extern "C" void isr_dma_1() { link::pair_dma_isr(); }
extern "C" void isr_dma_0() {
    dma_isr_entries = dma_isr_entries + 1u;
    if (spi0_owner == Spi0Owner::wire_probe) {
        wire_probe_vector();
        return;
    }
    if (spi0_owner == Spi0Owner::dma_host && DmaHost::dma_isr()) {
        spi0_ended();
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer<0>::init(clock);
    const bool cycles_ok = brio::Timer<1>::init(clock);
    brio::Timer<1>::source(brio::TimerSource::sysclk);
    const bool ruler_ok = brio::Mtime::start(clock);
    const bool dma_ok = brio::Dma::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::DmaLine<0>::enable();
    brio::enable_interrupts();

    bench.peer_proof(rail_and_peer, link::peer_wire);

    bench.letter('a', "the block, wireless; the loop-back proven", ta_block);
    bench.letter('b', "the loop-back on the engines; cs_setup_us measured", tb_loop);
    bench.letter('c', "the polled path at every named rate", tc_rates);
    bench.letter('d', "the DMA engines on the loop", td_dma);
    bench.letter('e', "the kernel: SpiBus over SpiHost", te_kernel);
    bench.letter('f', "the engine a request names: the refusals, dma at one frame, the command rule, the costs", tf_async);
    bench.letter('t', "when a request ends, the wire has ended: the SCK pad read", tt_wire_end);
    bench.letter('g', "a polled wait that runs out: spi_stalled, the next request clean", tg_stall);
    bench.letter('h', "a DMA block the bus refuses: spi_dma_fault, the next request clean", th_fault);
    bench.letter('j', "a request's end and the one busy check: the D/C and the select after a stall and a fault", tj_request_end);
    bench.letter('u', "a released requester: the same owner initialized again", tu_released_requester);
    bench.letter('k', "a receive channel starved under a block: the request ends", tk_starved);
    // The two-board letters drive link pads: each behind the partner-rail
    // guard (pair_power.hpp).
    bench.second_letter('n', "the peer: ident, the command channel, the dark listener",
                 pair::guarded_peer<bench, clock, link::tn_peer>);
    bench.second_letter('o', "the matrix against the PIO client", pair::guarded_peer<bench, clock, link::to_matrix>);
    bench.second_letter('p', "the ladder, judged to the client's ceiling", pair::guarded_peer<bench, clock, link::tp_ladder>);
    bench.second_letter('q', "the kernel read back by the peer", pair::guarded_peer<bench, clock, link::tq_kernel>);
    bench.second_letter('r', "the roles invert: this PL022 as the client", pair::guarded_peer<bench, clock, link::tr_roles>);
    bench.second_letter('m', "the client's answer pad: driven, SOD, released", pair::guarded_peer<bench, clock, link::tm_pads>);
    bench.second_letter('s', "the client from its vector: the ladder, the tail, the overrun",
                 pair::guarded_peer<bench, clock, link::ts_client_vector>);
    bench.second_letter('w', "the wedge: the per-bus timeout and recover()", pair::guarded_peer<bench, clock, link::tw_wedge>);
    bench.second_letter('v', "a window framed by hand after a fault, read by the peer",
                 pair::guarded_peer<bench, clock, link::tv_framed>);
    bench.letter('x', "slip statistics (outside z)", pair::guarded_peer<bench, clock, link::tx_slips>, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL150" : "FAILED",
                    " timer0=", timer_ok ? "1us" : "FAILED", " timer1=", cycles_ok ? "clk_sys" : "FAILED",
                    " mtime=", ruler_ok ? "1us" : "FAILED",
                    " dma=", dma_ok ? "released" : "FAILED", " tick=", tick_ok ? "on" : "FAILED",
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
