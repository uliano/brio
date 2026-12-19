// test_vx03_spi - the reference bench suite for the SPI chapter of the
// CH32V203 and the CH32V303: ch32vx03/spi.hpp over RM ch. 20, every
// instance, both roles, the DMA engines, the hardware CRC and util/
// spi_bus.hpp's arbiter with not one line changed. Letters a, b, c, e, f,
// g, p, s, u and v are both series' single-board letters; h and i are the CH32V303's third
// instance against its second, registered on the part that has SPI3 and
// compiled out of every other image; d, j, k, l, m, n, o, q, r and t are THE PAIR's,
// against the desk partner. The I2S face is test_vx03_i2s's.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE SUITE HAS TWO SETS (util/testbench.hpp's second set):
//
//  - `z`, THE SINGLE-BOARD LETTERS (a, b, c, e, f, g, p, s, u, v, and h, i on the CH32V303),
//    runnable with the far board dark - on its console, or on its
//    spi_peer, whose dark listener drives nothing and is selected by
//    nothing: the pair's select is never driven low by them.
//  - `y`, THE PAIR'S LETTERS (d, j, k, l, m, n, o, q, r, t), against the far board
//    running `spi_peer`, commanded IN BAND over the bus under test through
//    avrxt/src/apps/spi_link.hpp, included by relative path: one source of
//    truth for the wire format on every architecture. They FAIL loudly
//    when nobody answers. `x`, by name, is the slip statistics behind
//    letter d's matrix (no verdict).
//
// WHAT IT MEASURES WITH:
//
//  - SPI1's own LOOPBACK on the WeAct boards (the CH32V203C8T6's, the
//    CH32V303CBT6's): a strap from PA7 (MOSI) to PA6 (MISO) through PA8, so
//    the host's own frames come back.
//    PA8 is the third pad of that node and this suite NEVER drives it: it
//    is left a floating input for the whole run. The strap is probed at
//    every letter that needs it (a plain output on PA7 read on PA6 against
//    the opposite pull), never cached. SPI1 runs SOFTWARE SELECT ONLY: its
//    NSS pad PA4 is left an input (on an SPI3 end it is the pair's select
//    wire).
//  - THE PAIR: each end's link instance (vx03_pair.hpp's rule) - SPI2
//    (NSS PB12, SCK PB13, MISO PB14, MOSI PB15) on the CH32V203C8T6 and the
//    CH32V303CBT6, SPI3 on its SECOND column (NSS PA4, SCK PC10, MISO PC11,
//    MOSI PC12) on the CH32V303VCT6 - select to select, both hardware NSS
//    pads, over the pair's wires (docs/boards/). Each board's suite links
//    on its own end; the far board runs `spi_peer`.
//  - On the CH32V303VCT6's evaluation board, four jumpers between SPI2's
//    column and SPI3's default one - PB12-PA15, PB13-PB3, PB14-PB4,
//    PB15-PB5, each looked for before it is used - for letters h and i.
//
// THE PADS. PA4..PA8 and PA15/PB3/PB4/PB5 (SPI1's two columns), PB12..
// PB15 (SPI2), PA4/PC10/PC11/PC12 (SPI3's second column, the CH32V303's
// pair link; R6: SPI3's two columns are one AFIO field, so every pair
// letter there starts with column 0's pads floating). NEVER TOUCHED:
// PA9/PA10 (the console), PA13/PA14 (the debug port), PA11/PA12 (the USB
// pads), PC14/PC15 and PD0/PD1 (the crystals), PA0 (the KEY), PB6/PB7 and
// PB10/PB11 (the pair's other wires) - and PB2, the LED, left undriven, as
// in every suite of this target.
//
// What is exercised, letter by letter:
//   a  THE RATES: every BR code on both instances read back, with the
//      SCK of SPI1's SECOND COLUMN measured on the pad itself - PB3 is
//      TIM2's channel 2 under TIM2's partial remap, and a pad driven by
//      one peripheral still reaches another's input; the fastest code,
//      at half the timer clock, judged only on a pad that carries no
//      wire - none faster than its wire at the rate asked - and the
//      effective bit rate of a saturated block on each instance; then
//      THE RATE ON THE WIRE, no wire needed: a frame inside an engined
//      block timed on the core's counter (the difference of a 2048- and a
//      256-frame block) against its SCK periods at the instance's own bus
//      over the division, SPI1 at /4, /16, /64 and in 16-bit frames, SPI2
//      at /2 and /16, within a derived bound on readings no tick and no
//      console entry lengthened - a loop shares one clock at both ends and
//      cannot tell a wrong one
//   b  THE HOST WITH ITS MISO HELD BY ITS OWN PORT, no wire: frames of
//      all ones and all zeros read back, both widths, both bit orders,
//      the four modes read back out of CTLR1
//   c  THE LOOPBACK on SPI1 (the WeAct boards' strap): what no peer on
//      this desk can judge - a polled read back, a command phase and a
//      read with no out buffer, the ladder above the pair's ceiling to the
//      strap's 36 MHz, 4 KB at the fastest code that passes clean, the
//      high-speed read at /2 - 72 MHz of SCK - without HSRXEN, with it, and
//      with HSRXEN2 where the die keeps it, the counts printed, both
//      DMA engines - a command phase in the loop before its data block at
//      one frame and at 32, 16-bit frames on them as half-words over aligned
//      buffers and refused one byte off - and
//      SpiBus (= BusMaster) over the engined host. The four modes, both
//      orders and the CRC are the pair's (d, k), judged by a foreign
//      client
//   e  THE FLAGS AND THE VECTORS: every flag with the sequence that
//      clears it - CRCERR raised for real by a CRC frame the port's level
//      makes wrong -, the bidirectional line mode on one pad, the
//      receive-only host and how it is stopped, the I2S register where
//      the part has no I2S (printed)
//   f  A POLLED WAIT THAT RUNS OUT (spi_stalled once its budget is spent), what a
//      closed gate leaves; THE END OF A FAILED REQUEST, the D/C and the
//      select high after a stalled command phase on either engine and a
//      faulted block; THE NEXT REQUEST WITH NOTHING CALLED, after a stall
//      and after a real transfer error, with no wire: MISO held by its port at
//      a level the failed request did not see, so a frame left over shows; and
//      the transmit interrupt feeding a host's stream, its span judged on a
//      run no tick and no console entry lengthened
//   g  THE ENGINE A REQUEST NAMES, on SPI1 with no wire: a dma request
//      REFUSED by the engineless host (spi_rejected, the block, the select and
//      the D/C untouched) and run by the same host polled; on the engined host
//      ONE FRAME on the engines at the fastest rates, read and written; what
//      the engines cannot carry refused - 16-bit frames from an odd address or
//      over engines of uint8_t, on the CH32V303's DMA1 a run across 64 KB, and
//      either engine's request behind a block of the host's own in flight (the
//      one busy check) - the select, the D/C and the block unmoved and the next
//      request exact; THE COMMAND RULE, D/C's edge
//      captured by a timer against the count of SCK edges on both engines; a
//      long polled read in the loop on the engined host with no channel
//      interrupt, and under a mask; then WHAT EACH ENGINE COSTS THE CORE - E
//      for a read and a write, each loop's frame and its fixed part F at every
//      code, each through one call, the length from which the engines cost
//      fewer cycles at each code, and that length walked at three shapes
//      against the arithmetic, within the frames the loops' poll turn can move
//      a reading by; SPI2's same figures printed where the part has it
//   s  WHEN A REQUEST ENDS THE WIRE HAS ENDED, no wire: right after each
//      request ends the SCK pad read for the mode's idle level, the four modes,
//      /256 and /64, read, write and a command alone, both engines, through a
//      select and through a null one, on every instance; RXNE and BSY sampled
//      against SCK's last edge on the resource, and the delay from that edge
//      to the vector's read, which are what say how far the reading can see;
//      and the transmit-only tail staged: 2048 polled writes an instance, no
//      OVR or RXNE left
//   u  A STARVED RECEIVE CHANNEL, no wire: an engined block on SPI1 with an
//      unpaced copy on DMA1's channel 1 at the receive channel's level, a
//      lower number winning every arbitration - a frame lost under it, and
//      the request judged to END, any status, within the block's own time
//      plus the copy's plus a derived slack; then the next request
//   v  OVR AND ITS CLEAR on the resource, against 20.2.7: what raises it,
//      which reads put it down, a zero written to it, the two verbs, and
//      what the polled write's tail leaves
//   p  THE CEILING ACROSS A CLOCK ROUND, no wire: SPI1's second column in
//      letter o's DynamicClock, at 48 MHz with a 400 kHz ceiling, SCK counted on
//      PB3 as letter a counts it - the clamp at 48 MHz, the round to 144 MHz
//      refused before the switch (no division honours the ceiling there),
//      a commit at 144 MHz with no prepare() keeping the slowest division,
//      fail_over() answering false, and a released host not vetoing
// and on the CH32V303RC and VC alone, over four wires between SPI2's
// column and SPI3's default one - PB12-PA15, PB13-PB3, PB14-PB4,
// PB15-PB5, each looked for before it is used:
//   h  THE HIGH-SPEED READ: a 256-byte block each way through the four
//      DMA channels (SPI2's on DMA1, SPI3's on DMA2) at BR /4 as the
//      baseline, then at /2 without HSRXEN and with it - each side's wrong
//      frames counted and sorted by kind, a frame read ONE BIT LATE being
//      a sample taken before the answer's edge, /4 and /2 with the mode
//      timed against the wire - and the verb's refusal at
//      /4; then SPI1's /2, 72 MHz of SCK: SPI1 on its second column -
//      SPI3's default pads, so the same wires - polled frame by frame over
//      SPI2 as a client, /8 as the baseline, /2 without HSRXEN and with
//      it, both counts printed and not judged because the far end takes a
//      clock at its own bus rate there - and, with no wire, whether this
//      die keeps HSRXEN2, the lot's second mode, with a fourth run where
//      it does
//   i  16-BIT FRAMES THROUGH THE ENGINES: a block of half-words each way
//      with every channel moving half-words, and the same bytes as 8-bit
//      frames beside it, at /2 without and with HSRXEN, /4, /8 and /16 -
//      the cost per frame and per byte against the core's counter and the
//      frames compared - a measurement, the transfer granularity being a
//      question the library has not settled - and every row's blocks
//      judged against the wire at the rate asked
// and the pair's, `y`, on the instance each part links (SPI2 on the
// CH32V203C8 and the CH32V303CB, SPI3's second column on the CH32V303VC),
// each bound derived
// in the section's comment from the two datasheets' SPI tables and the
// peer's loops:
//   d  THE PEER: ping, ident (kind 0x05, the far part's label, its
//      crystal), ten pings; the four modes and both bit orders against the
//      far client at each slew class of this end's pads; a bit-order
//      mismatch as an exact two-way reversal; the dummy MEASURED (a late
//      first answer); sink_slow; ss_pulse; a ten-second stress
//   j  THE LADDER: /256 to /2 on the polled host and the engines (a
//      request naming them) against the far DMA serve, and the polled
//      host against the far POLLED run, every row's cycles beside the
//      wire's; /2 with HSRXEN
//   k  THE EXTENDED EXCHANGE: 16-bit frames on both shapes and both far
//      serves, the CRC at both widths against a foreign unit and a
//      polynomial mismatch caught at both ends, and this end's WRITE shape
//      witnessed by a far client that only listens
//   l  THE ROLES INVERT: this chip's SpiClient runs under the far host's
//      host_burst - its MISO's slew class walked, the four modes and both
//      orders, 16-bit frames, and the answer line handed back after
//   m  THE HARDWARE SELECT: MODF raised on this host's NSS input by the
//      far chip's ss_pulse, the demotion and its vector, clear_mode_fault()
//      putting it down; and SSOE framing the far client
//   n  THE DEMOTED HOST: an engined write the far chip's select demotes
//      mid-way, ended spi_dma_fault at the mode fault by the error
//      interrupt and the next request spi_ok on the block its start() reset
//   o  REBASE(): the engine at three rates of a DynamicClock, and a request's
//      cs_setup_us timed at each against the new HCLK
//   q  A HANDLER BESIDE THE POLLED LOOP IS A GAP ON THE BUS: a TIM3 handler
//      holding the core longer than a frame every 5 us, beside the polled
//      receive loop at /8 of PB1 - every window exact, the time it costs
//      bound by the section's arithmetic
//   r  THE NEXT REQUEST WITH NOTHING CALLED, judged by the far client: a stall
//      in each of the four modes, in a command phase before a data block, and
//      three real transfer errors, each followed by a polled and by a
//      dma window exact both ways; the same queued behind the failure
//      through SpiBus, the replies in order
//   t  THE ENGINE A REQUEST NAMES, judged by the far client: one frame on the
//      engines at rates where the loop costs the core less, both ways; a refused
//      request inside the select's window, the far client counting nothing of it
//      and the next request exact; a command phase then a data phase in all four
//      modes and both widths, every frame heard in order; a command alone
//   x  (by name) THE SLIP STATISTICS: each mode four times at /256, /64
//      and /8, on both far serves, behind the polled host and the engines,
//      and with the far client listening only - no verdict
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// THE IMAGES: the 32 KB parts build one per group of the groups line, the
// CH32V203C8 three (its line) and the CH32V303CB two (its line): the whole
// suite in one image comes within 5 % of the CH32V303CB's flash, so letter
// p goes alone and the rest stays one image. The CH32V303VC builds one.
// Letter g's cost figures are an image's own: where the linker puts the
// host's polled loops - on a word boundary or two bytes off one - moves each
// loop's frame by up to one poll turn at a code (docs/ch32vx03/spi.md, "Bench
// findings"), so two groupings of one source print two tables, and the
// letter's arithmetic is judged within what a poll turn moves (walk_slack()).
//
// build: groups = abe,cvu,fs,g,p
// build: groups.v203c8 = abcefv,gpsu,djklmnoqrtx
// build: groups.v303cb = abcdefgjklmnoqrstuvx,p
// build: monitor_speed = 115200

#include <stdint.h>

#include <variant>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/spi.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/test_rate.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_spi_refusal.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "../../../avrxt/src/apps/spi_link.hpp"
// The desk pair's SPI link as the part's facts choose it, one rule with
// spi_peer's.
#include "vx03_pair.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
using SysClock = Clock<ClockSource::pll, 144'000'000>;
constexpr SysClock clock;

using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;

/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("djklmnoqrt", 'y');
TwoKeyTestBench<Serial, second_key> bench;

// ---------------------------------------------------------------------------
// The two instances, their pads and their engines
// ---------------------------------------------------------------------------

/// The SECOND instance, letters a and b's: SPI2 where the part has it;
/// SPI1 otherwise, so the suite still LINKS on a part of the 32 KB tier
/// that carries one SPI.
constexpr uint8_t second_spi = device::spi_count >= 2u ? 2u : 1u;
constexpr bool has_two_spi = device::spi_count >= 2u;

using S1 = Spi<1>;
using S2 = Spi<second_spi>;

/// SPI1's default column, the loopback's: NSS PA4, SCK PA5, MISO PA6,
/// MOSI PA7.
constexpr SpiPins loop_pins = spi_pins_for(1, 0);
/// SPI1's SECOND column, letter a's ruler: NSS PA15, SCK PB3, MISO PB4,
/// MOSI PB5 - PB3 is where TIM2's channel 2 lands under TIM2's partial
/// remap, so the clock can be counted on the very pad that carries it.
constexpr SpiPins moved_pins = spi_pins_for(1, 1);
/// SPI2's one column: NSS PB12, SCK PB13, MISO PB14, MOSI PB15.
constexpr SpiPins second_pins = spi_pins_for(second_spi, 0);

using Host1 = SpiHost<1, loop_pins>;
using Dma1 = SpiHost<1, loop_pins, DmaTxEngine<1, S1::dma_tx_channel>,
                     DmaRxEngine<1, S1::dma_rx_channel>>;
using Moved = SpiHost<1, moved_pins>;
using MovedDma = SpiHost<1, moved_pins, DmaTxEngine<1, S1::dma_tx_channel>, DmaRxEngine<1, S1::dma_rx_channel>>;
/// SPI1 over engines of bytes: what 16-bit frames are refused on.
using ByteDma1 = SpiHost<1, loop_pins, DmaTxEngine<1, S1::dma_tx_channel, uint8_t>,
                         DmaRxEngine<1, S1::dma_rx_channel, uint8_t>>;
using Spi2Host = SpiHost<second_spi, second_pins>;
using Spi2Dma = SpiHost<second_spi, second_pins, DmaTxEngine<1, S2::dma_tx_channel>,
                        DmaRxEngine<1, S2::dma_rx_channel>>;

using SckPad = Pin<loop_pins.sck.port, loop_pins.sck.pin>;
using MisoPad = Pin<loop_pins.miso.port, loop_pins.miso.pin>;
using MosiPad = Pin<loop_pins.mosi.port, loop_pins.mosi.pin>;
using NssPad = Pin<loop_pins.nss.port, loop_pins.nss.pin>;
/// The third pad of the strapped node. Named ONLY so the suite can put
/// it back to a floating input and prove it is one; never driven.
using ThirdPad = Pin<'A', 8>;

/// THE PAIR'S LINK, the second set's instance (vx03_pair.hpp's rule): SPI2's
/// one column on the CH32V203C8 and RB and the CH32V303CB and RB, SPI3's
/// SECOND column (NSS PA4, SCK PC10, MISO PC11, MOSI PC12) on the CH32V303RC
/// and VC - the desk pair's four wires (docs/boards/), both selects hardware
/// NSS pads. A part with SPI1 alone links nothing and registers none of the
/// letters; the names below are formed on SPI1 there so that every part
/// compiles them.
constexpr uint8_t pair_spi = vx03pair::spi_link_instance;
constexpr bool has_pair = pair_spi != 0u;
constexpr uint8_t pair_n = has_pair ? pair_spi : 1u;
constexpr uint8_t pair_code = vx03pair::spi_link_column;
constexpr SpiPins pair_pins = spi_pins_for(pair_n, pair_code);
using PairS = Spi<pair_n>;
using PairTx = DmaTxEngine<PairS::dma_tx_slot.controller, PairS::dma_tx_slot.channel, uint16_t>;
using PairRx = DmaRxEngine<PairS::dma_rx_slot.controller, PairS::dma_rx_slot.channel, uint16_t>;
using PairHost = SpiHost<pair_n, pair_pins>;
using PairDma = SpiHost<pair_n, pair_pins, PairTx, PairRx>;
using PairClient = SpiClient<pair_n, pair_pins>;
using PairNss = Pin<pair_pins.nss.port, pair_pins.nss.pin>;
using PairSck = Pin<pair_pins.sck.port, pair_pins.sck.pin>;
using PairMiso = Pin<pair_pins.miso.port, pair_pins.miso.pin>;
using PairMosi = Pin<pair_pins.mosi.port, pair_pins.mosi.pin>;
/// THE PAIR'S PAD CLASS, every pad either end drives on the link - this
/// end's SCK and MOSI as the host, its MISO as the client, and spi_peer's
/// answer line: the MEDIUM class, 10 MHz. The two datasheets' I/O AC
/// tables (the CH32V203's 4-21, the CH32V303's 4-23) give its edge as
/// 25 ns at most into 50 pF, inside the 27.8 ns half period of /4 = 18
/// MHz, the top rung the section below judges; the slow class's 125 ns
/// fits no rung above /32, and the fast class's 8 ns is the loudest edge
/// on the wire. Letter d's walk (this end's SCK and MOSI) and letter l's
/// (this end's MISO) print all three: through the pair's cable - SCK with
/// a series resistor at each end and two grounds of its own, MISO with one
/// at the CH32V203's end and MOSI with one at the CH32V303's
/// (docs/boards/) - every class carries every mode exact.
constexpr PinSpeed pair_pad_class = PinSpeed::medium;

/// A transaction that never answered: the suite's own word.
constexpr uint8_t no_answer = 200;

// ---------------------------------------------------------------------------
// The rulers
// ---------------------------------------------------------------------------

/// THE RULER (util/test_wait.hpp): a cycle count that spans ticks, the
/// kernel ticker's own cycles() - the tick count and the counter's position
/// composed right across the reload (util/cycle_count.hpp) - in HCLK cycles
/// at the suite's 144 MHz; it wraps at 2^32, so only differences are used.
/// Letter o runs the pair at 96 and 48 MHz as well: a span read there counts
/// that rate's cycles, and every wait the pair's machinery takes is on the
/// tick, which the ticker keeps a millisecond at every rate. One out-of-line
/// read: a wait spells a call, not the whole read twice, and every span is
/// timed through the same call at both ends.
struct Ruler {
    [[gnu::noinline]] static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// A fixed span on the kernel tick, right at every rate of letter o's clock:
/// at least `ms` milliseconds and at most one more.
void settle_ms(uint32_t ms) {
    (void)wait_ticks<P>([] { return false; }, ms);   // nothing to wait for: the span is the point
}

void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();   // a wedged console shows as missing lines
}

/// The same drain on the tick, for letter o, whose clock leaves the suite's
/// 144 MHz: Ruler's constant rate would stretch the bound there.
void console_drain_ticks() {
    (void)wait_ticks<P>([] { return Serial::tx_idle(); }, 200u);   // a wedged console shows as missing lines
}

/// Host_done within `ms`: a block's completion waited out on the tick, each
/// caller's bound derived beside it.
bool done_within_ms(uint32_t ms);

// ---------------------------------------------------------------------------
// The failures a reset cures
// ---------------------------------------------------------------------------

/// THE ADDRESSES A CHANNEL IS REFUSED AT (11.2.1's transfer error, EN dropped
/// by the hardware; no load by the core is involved). Walked on both parts over
/// the map at every width, read and written: the top of the SRAM region answers
/// an error at every width both ways, and what lies just past the memory a
/// channel can read answers one to a read. So a block whose out buffer ends
/// there runs until it steps off it, mid-block, its first frames on the wire.
/// THE END IT STEPS OFF: the first byte past the SRAM (the CH32V203C8's,
/// measured), unless that end is a 64 KB boundary on a DMA1 held to 11.2.3's
/// rule - there the driver refuses a run across it before a channel moves
/// (dma.hpp's crosses()) - and then the first past the flash array (the
/// CH32V303VC's, measured: its 64 KB of SRAM end on one). A run stepping off
/// reads those last bytes and writes nothing there. The CH32V303CB's 32 KB
/// end on no such boundary, so its end is its SRAM's, not yet measured.
constexpr uint32_t refused_address = 0x2FFF'F000UL;
constexpr uint32_t sram_end_address = 0x2000'0000UL + device::sram_bytes;
constexpr bool sram_end_refused = dma1_bounded_to_64k && sram_end_address % 0x1'0000UL == 0u;
constexpr uint32_t late_end_address =
    sram_end_refused ? 0x0800'0000UL + device::flash_array_bytes : sram_end_address;

/// The way a block ends in a transfer error: `late` steps off that end
/// after `fault_good_frames` frames, on the transmit channel's beat; `tx_first`
/// and `rx_first` are refused at the first beat of the transmit and the receive
/// channel.
enum class FaultKind : uint8_t { late, tx_first, rx_first };
constexpr uint16_t fault_block_frames = 64;
constexpr uint16_t fault_good_frames = 16;

const uint8_t* fault_out(FaultKind k, const uint8_t* good) {
    if (k == FaultKind::late) {
        return reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(late_end_address - fault_good_frames));
    }
    return k == FaultKind::tx_first ? reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(refused_address)) : good;
}
uint8_t* fault_in(FaultKind k, uint8_t* good) {
    return k == FaultKind::rx_first ? reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(refused_address)) : good;
}
const char* fault_name(FaultKind k) {
    return k == FaultKind::late ? "off the memory's end mid-block" : k == FaultKind::tx_first ? "the transmit channel's first beat"
                                                                                             : "the receive channel's first beat";
}

/// The stage of a stall a reset cures: the enable taken down under the host,
/// the block drained first. THE REQUEST THAT FOLLOWS MUST ASK FOR THE WORD THE
/// BLOCK IS PRIMED TO, so start() writes nothing on the way in: a changed word
/// is apply()'s disable and enable, which would raise SPE and cure the block
/// before the stall. A polled wait then never gets its flag: the first frame
/// fills the transmit buffer, which nothing empties with SPE down, and RXNE
/// never comes.
template <typename R>
void take_enable_down() {
    (void)R::disable();
}

// ---------------------------------------------------------------------------
// The buffers (sized for the 10 KB tier: a 4 KB burst is this pattern
// sent sixteen times over, not a 4 KB array)
// ---------------------------------------------------------------------------

constexpr uint16_t chunk = 256;
/// Half-word aligned, so a 16-bit request over them is the engines' to
/// carry (ch32vx03/spi.hpp, "THE BEAT IS THE FRAME"); letter c moves one
/// byte in for the misaligned case.
alignas(4) uint8_t tx_buf[chunk];
alignas(4) uint8_t rx_buf[chunk];
uint8_t cmd_buf[4];

bool all_bytes(const uint8_t* p, uint16_t n, uint8_t want) {
    for (uint16_t i = 0; i < n; ++i) {
        if (p[i] != want) {
            return false;
        }
    }
    return true;
}

void fill_pattern(uint8_t* p, uint16_t n, uint8_t seed) {
    for (uint16_t i = 0; i < n; ++i) {
        p[i] = static_cast<uint8_t>(seed + i * 7u + (i >> 3));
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

// ---------------------------------------------------------------------------
// The straps, probed and never cached
// ---------------------------------------------------------------------------

/// Drive one pad, read the other against the OPPOSITE pull: a floating
/// pad that merely follows its neighbour is not taken for a strap, and
/// a wire beats a pull. Both pads are left floating afterwards.
template <typename Driver, typename Reader>
bool pads_linked() {
    Reader::input(PinPull::down);
    Driver::output(true);
    (void)delay_us(clock, 20);
    const bool high = Reader::read();
    Reader::input(PinPull::up);
    Driver::clear();
    (void)delay_us(clock, 20);
    const bool low = !Reader::read();
    Driver::release();
    Reader::release();
    return high && low;
}

/// PA8 is the third pad of the MOSI/MISO node and must stay an input for
/// the whole run.
void third_pad_idle() { ThirdPad::release(); }

/// Whether PB3 - the pad letter a counts SPI1's clock on - carries a wire
/// to PB13, SPI2's clock pad: the link between SPI2 and SPI3 on the
/// CH32V303 evaluation board, looked for where the part has SPI3 (whose
/// default clock pad PB3 is) and absent everywhere else. The pads are
/// named through `on` so that no part forms them without it.
template <bool on = spi_present(3)>
bool sck_pad_wired() {
    if constexpr (on) {
        return pads_linked<Pin<'B', on ? 13 : 13>, Pin<'B', on ? 3 : 3>>();
    } else {
        return false;
    }
}

bool need_loop() {
    third_pad_idle();
    if (pads_linked<MosiPad, MisoPad>()) {
        return true;
    }
    bench.skip("no strap between PA7 (MOSI) and PA6 (MISO) - probed now");
    return false;
}

// ---------------------------------------------------------------------------
// The plain host, waited out
// ---------------------------------------------------------------------------

volatile bool host_done = false;
/// The console vector's entries, letter f's witness beside the tick's.
volatile uint32_t console_entries = 0;
volatile uint32_t spi1_isr_entries = 0;
volatile uint32_t spi1_dma_entries = 0;   ///< SPI1's two channel vectors, together
volatile bool dma_host_live = false;
volatile bool moved_dma_live = false;     ///< letter g's: SPI1's channels serve the second column's host

/// LETTER s's READING IN THE VECTOR, on the line after a body answered true: the
/// SCK pad of the host under test and the STK's position. A null probe reads
/// false, one branch, on every other letter.
PinRef end_probe{};
volatile bool end_level = false;
volatile uint32_t end_stamp = 0;
[[gnu::always_inline]] inline void end_seen() {
    end_level = end_probe.read();
    end_stamp = stk()->CNTL;
}
volatile bool bus_ao_live = false;

/// On the tick: a poll turn of two loads, so a span timed around the wait
/// ends a few cycles behind the flag, and right at every rate of letter o's
/// clock.
bool done_within_ms(uint32_t ms) {
    return wait_ticks<P>([] { return host_done; }, ms);
}

void host_ready() {
    dma_host_live = false;
    bus_ao_live = false;
    (void)Host1::init(clock);
    NssPad::release();   // the select pad stays an input (the header)
}

uint8_t host_xfer(const uint8_t* cmd, uint8_t cmd_len, const uint8_t* tx, uint8_t* rx, uint16_t len,
                  SpiMode mode, SpiClock rate, SpiDataSize bits, bool polled) {
    Host1::Request r{};
    r.cs = {};   // software select: the suite frames nothing with PA4 (the header)
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = len;
    r.mode = mode;
    r.clock = rate;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    host_done = false;
    spi1_isr_entries = 0;
    if (const BusStart answer = bus_start<Host1>(r); answer.ended) {
        return answer.status;
    }
    // The longest block the suite hands the engines here, 256 frames at /4,
    // is 57 us; 10 ms holds 256 frames at /256 of PB2 (3.6 ms) too.
    if (!done_within_ms(10)) {
        print(serial, "    STALL: STATR=", hex(S1::status()), " CTLR1=", hex(S1::regs().CTLR1),
              " CTLR2=", hex(S1::regs().CTLR2), " isr entries ", spi1_isr_entries, crlf);
        (void)Host1::recover();
        return no_answer;
    }
    return Host1::status();
}

uint8_t dma_xfer(const uint8_t* cmd, uint8_t cmd_len, const uint8_t* tx, uint8_t* rx, uint16_t len,
                 SpiClock rate, SpiDataSize bits, bool polled) {
    Dma1::Request r{};
    r.cs = {};
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = len;
    r.mode = SpiMode::mode0;
    r.clock = rate;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    host_done = false;
    if (const BusStart answer = bus_start<Dma1>(r); answer.ended) {
        return answer.status;
    }
    // As host_xfer() bounds it.
    if (!done_within_ms(10)) {
        print(serial, "    STALL (dma): STATR=", hex(S1::status()),
              " ch", S1::dma_rx_channel, " flags=", hex(DmaChannel<1, S1::dma_rx_channel>::flags()),
              " ch", S1::dma_tx_channel, " flags=", hex(DmaChannel<1, S1::dma_tx_channel>::flags()),
              crlf);
        (void)Dma1::recover();
        return no_answer;
    }
    return Dma1::status();
}

// ---------------------------------------------------------------------------
// The rate on the wire
// ---------------------------------------------------------------------------

/// One block's reading: its span, and whether its WITNESS calls it quiet.
struct BlockSpan {
    uint32_t cycles;
    bool quiet;
};

/// THE WITNESS's window before the receive channel's vector: a reload of
/// the STK this close before the vector's stamp may have held the vector
/// back behind the tick's handler. Ten times that handler's whole trip -
/// the 52-to-66-cycle round trip of a minimal handler
/// (docs/ch32vx03/platform.md, "The interrupt round trip") with
/// Ticker::tick()'s few loads and stores in it: an exclusion window, so
/// its width costs readings, never a verdict.
constexpr uint32_t tick_guard_cycles = 1000;

/// One block of `n` frames on the engines of an ENGINED host `H`,
/// neither buffer named - the transmit engine pouring its fixed cell and
/// the receive engine its sink - in core cycles from the start() call to
/// the receive channel's vector (the engined hosts' while dma_host_live).
/// QUIET when nothing lengthened either end of it (util/test_wait.hpp, the
/// derived bound's rule): no tick from before the first stamp until
/// start() has returned (the path that arms the channels), no reload of
/// the STK within tick_guard_cycles before the vector's stamp nor between
/// that stamp and the last one, and no console entry. A tick in the middle
/// of the block is part of no end: the channels keep the wire fed with a
/// frame's time of slack while the core serves it.
template <typename H>
BlockSpan engined_block(uint16_t n, SpiClock rate, SpiDataSize bits) {
    typename H::Request r{};
    r.cs = {};
    r.len = n;
    r.mode = SpiMode::mode0;
    r.clock = rate;
    r.bits = bits;
    r.engine = SpiEngine::dma;
    host_done = false;
    end_stamp = 0;   // a vector that never ran reads as a reload just before it
    const uint32_t console0 = console_entries;
    const uint32_t k0 = Ticker::ticks();
    const uint32_t t0 = Ruler::now();
    const bool sync = H::start(r);
    const uint32_t k1 = Ticker::ticks();
    if (!sync) {
        // The longest block asked, 2048 frames at /64 of PB2, is 7.3 ms.
        (void)done_within_ms(20);   // a block that never ended reads as a wall past every bound
    }
    const uint32_t t1 = Ruler::now();
    const uint32_t p1 = stk()->CNTL;
    const uint32_t pe = end_stamp;
    return {t1 - t0, k0 == k1 && pe >= tick_guard_cycles && p1 >= pe && console_entries == console0};
}

/// THE RATE ON THE WIRE, as one reading: `diff` the difference of a 2048-
/// and a 256-frame block, `want` the 1792 frames' SCK periods, `bound` the
/// derived slack, all in core cycles; `judged` when each block size had a
/// quiet reading.
struct WireReading {
    uint32_t diff;
    uint32_t want;
    uint32_t bound;
    bool judged;
};

/// The poll turn of done_within_ms() in the release listing (wait_ticks
/// over host_done and the tick count, on both series' builds; five
/// instructions where the 32 KB tier's image inlines it into the reading):
/// at most six instructions, one taken branch and two loads of SRAM - at
/// most 6 + 3 + 13 = 22 cycles (docs/ch32vx03/platform.md: an instruction a cycle,
/// a taken branch one to three more; two loads at most the 13 cycles a
/// whole Ruler::now() spends over its 18 instructions, five loads and a
/// multiply among them, as bench_vx03's "ruler" line prints it: 31 on the
/// CH32V203C8T6, 23 on the CH32V303CBT6).
constexpr uint32_t done_turn_cycles = 6u + 3u + 13u;

/**
 * THE RATE ON THE WIRE, which a loop alone cannot tell - both ends of a
 * loop share the one clock: the time ONE FRAME takes inside an engined
 * block, from the difference of a 2048-frame and a 256-frame block (the
 * best of three quiet readings of each, out of six at most) so that the
 * transaction's fixed cost cancels, against its SCK periods at the rate
 * ASKED - the bus clock the instance divides, `bus_hz`, over the code's
 * division - on the core's counter, which counts HCLK. A host whose
 * transmit buffer is refilled while TXE stands keeps a complete data flow
 * (20.2.2) - the clock does not pause between frames - so nothing is
 * added for a gap.
 *
 * THE BOUND, derived. The ruler and SCK share one source - HCLK, PCLKx
 * its APB division, SCK that over the code's - so no clock error enters:
 * a block that keeps the data flow takes exactly `want` cycles more at
 * 2048 frames than at 256. What does not cancel is where each block's
 * two ends fall inside the same code: the first SCK edge after the
 * channels are armed, at most one SCK period late on the bus's divider
 * (division x HCLK/PCLKx cycles), and the end seen by the wait at most one
 * poll turn after the vector set host_done, the vector itself entered at
 * most one more turn's instruction late - so each reading lies in
 * [path, path + E], E = one SCK period + 2 x done_turn_cycles, and the
 * difference within E of `want` either way. A frame stalled for a late
 * channel shows on the + side; nothing can show on the - side.
 */
template <typename H>
WireReading frame_wire(uint32_t bus_hz, SpiClock rate, SpiDataSize bits) {
    struct Best {
        uint32_t least;
        uint8_t quiet;
    };
    auto best = [&](uint16_t n) {
        Best b{0xFFFF'FFFFUL, 0};
        for (uint8_t k = 0; k < 6u && b.quiet < 3u; ++k) {
            const BlockSpan c = engined_block<H>(n, rate, bits);
            if (c.quiet) {
                ++b.quiet;
                b.least = c.cycles < b.least ? c.cycles : b.least;
            }
        }
        return b;
    };
    const Best big = best(2048);
    const Best small = best(256);
    const uint32_t width = bits == SpiDataSize::bits16 ? 16u : 8u;
    const uint32_t sck_cycles = spi_division(rate) * (SysClock::hz / bus_hz);
    return {big.least - small.least, 1792u * width * sck_cycles,
            sck_cycles + 2u * done_turn_cycles, big.quiet > 0u && small.quiet > 0u};
}

/// The verdict on a reading: within its derived bound of the wire.
bool wire_ok(const WireReading& w) {
    return w.judged && w.diff + w.bound >= w.want && w.diff <= w.want + w.bound;
}

/// The reading in thousandths of the wire, and in cycles against its bound.
void print_wire(const char* name, const WireReading& w) {
    const uint32_t permille = w.want == 0u ? 0u : static_cast<uint32_t>(1000ULL * w.diff / w.want);
    const bool slow = w.diff >= w.want;
    print(serial, "    ", name, ": ", permille, " thousandths, ", slow ? "+" : "-",
          slow ? w.diff - w.want : w.want - w.diff, " cycles over ", w.want, " (bound ", w.bound,
          ")", w.judged ? "" : " - NOT JUDGED: no quiet reading", crlf);
}

/// A block's time in thousandths of its wire at the rate asked - `frames`
/// frames of `width` bits at PB1 over `division` - which a link between
/// two instances of one bus cannot tell wrong.
uint32_t block_permille(uint32_t cycles, uint32_t frames, uint32_t width, uint32_t division) {
    const uint64_t wire = static_cast<uint64_t>(frames) * width * division * SysClock::hz /
                          SysClock::pclk1_hz;
    return wire == 0u ? 0u : static_cast<uint32_t>(1000ULL * cycles / wire);
}

/// The verdict on a whole block so read: never shorter than its wire. The
/// span opens before the host is enabled and closes after the receive
/// channel's completion is seen, so every frame's SCK periods lie inside it
/// and the shared clock leaves no error: at least 1000 thousandths, exact.
/// How far above is the block's own fixed path - the enable, the channels'
/// first beats, the flag's poll - which no written figure bounds, so the
/// excess is printed and not judged.
bool block_not_early(uint32_t permille) { return permille >= 1000u; }

// ===========================================================================
// a - the rates, and the clock measured on its own pad
// ===========================================================================

/// TIM2 as an EDGE COUNTER on PB3: the partial remap (column 1) puts
/// TIM2's channel 2 on that pad, the channel is configured as an input,
/// and the slave controller's external clock mode 1 makes TI2FP2's
/// rising edges the counter's clock. The pad stays the SPI's alternate
/// output throughout - a pad driven by one peripheral still reaches
/// another's input on this family.
using SckCounter = Tim<2>;

bool sck_counter_arm() {
    SckCounter::init();
    if (!SckCounter::remap(1)) {
        return false;
    }
    if (!SckCounter::configure({.prescaler = 0, .period = 0xFFFF})) {
        return false;
    }
    if (!SckCounter::capture_channel(1, {.select = TimChannelSelect::direct,
                                         .polarity = TimCapturePolarity::rising,
                                         .prescaler = TimCapturePrescaler::every,
                                         .filter = 0,
                                         .enable = true})) {
        return false;
    }
    if (!SckCounter::slave({.mode = TimSlaveMode::external_clock1, .trigger = TimTrigger::ti2})) {
        return false;
    }
    SckCounter::enable(true);
    return true;
}

void ta_rates() {
    // ---- the register's own vocabulary, read back on both instances ----
    uint8_t read_back = 0;
    S1::bus_clock(true);
    S1::reset();
    for (uint8_t code = 0; code < 8u; ++code) {
        (void)S1::configure({.role = SpiRole::host, .clock = static_cast<SpiClock>(code)});
        if (S1::clock() == static_cast<SpiClock>(code)) {
            ++read_back;
        }
    }
    if constexpr (has_two_spi) {
        S2::bus_clock(true);
        S2::reset();
        for (uint8_t code = 0; code < 8u; ++code) {
            (void)S2::configure({.role = SpiRole::host, .clock = static_cast<SpiClock>(code)});
            if (S2::clock() == static_cast<SpiClock>(code)) {
                ++read_back;
            }
        }
    }
    bench.verdict("every BR code reads back out of CTLR1 on every instance this part has",
                  read_back == (has_two_spi ? 16u : 8u));

    print(serial, "  SPI1 divides PB2 = ", SysClock::pclk2_hz / 1'000'000u,
          " MHz, SPI2 divides PB1 = ", SysClock::pclk1_hz / 1'000'000u,
          " MHz: the same code is two frequencies", crlf);

    // ---- the clock counted on the pad that carries it ----
    // A wire on PB3 is a load the fastest code has to drive: looked for
    // first, while the pad is still a plain one.
    const bool pb3_wired = sck_pad_wired();
    if (!sck_counter_arm()) {
        bench.verdict("TIM2's channel 2 takes the partial remap onto PB3", false);
        return;
    }
    bench.verdict("TIM2's channel 2 takes the partial remap onto PB3, SPI1's second column's "
                  "clock pad",
                  SckCounter::remap() == 1u);

    if (!Moved::init(clock)) {
        bench.verdict("SPI1 comes up on its second column (PA15/PB3/PB4/PB5)", false);
        return;
    }
    bench.verdict("SPI1 comes up as a host on its SECOND column - the one remap this family's "
                  "SPI has (table 10-32)",
                  S1::enabled() && Afio::remap_code(Remap::spi1) == 1u);
    bench.verdict("and its BR field divides ITS OWN BUS: SPI1 is the PB2 instance, so its "
                  "reference is PCLK2 and not the system clock by coincidence",
                  Moved::reference_hz() == SysClock::pclk2_hz);

    constexpr uint16_t frames = 64;
    fill_pattern(tx_buf, frames, 0x5A);
    uint8_t exact_edges = 0;
    uint8_t never_early = 0;
    for (uint8_t code = 0; code < 8u; ++code) {
        const SpiClock rate = static_cast<SpiClock>(code);
        SckCounter::set_count(0);
        console_drain();
        const uint32_t t0 = Ruler::now();
        Moved::Request r{};
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.len = frames;
        r.clock = rate;
        r.engine = SpiEngine::polled;
        (void)Moved::start(r);
        const uint32_t cycles = Ruler::now() - t0;
        const uint32_t edges = SckCounter::count();
        const uint32_t want = 8UL * frames;
        const uint32_t sck = Moved::sck_hz(rate);
        // The wire's own time for the burst at the rate ASKED - PB2 over the
        // code's division, not what the driver believes - in core cycles.
        const uint32_t wire = static_cast<uint32_t>(
            (8ULL * frames * spi_division(rate) * SysClock::hz) / SysClock::pclk2_hz);
        if (cycles >= wire) {
            ++never_early;
        }
        print(serial, "  /", spi_division(rate), " (", sck / 1000u, " kHz): ", edges,
              " rising edges on PB3 (want ", want, "), ", cycles, " cycles for ", frames,
              " frames (the wire alone ", wire, ")", crlf);
        // At /2 SCK is HALF THE TIMER CLOCK, the external clock mode's own
        // ceiling: a pad with a wire on it is a load that decides the count
        // there, so on such a pad that one row is printed and not judged.
        if (edges == want || (code == 0u && pb3_wired)) {
            ++exact_edges;
        }
    }
    print(serial, "  the counter is TI2FP2 through the slave controller's external clock mode "
                  "1, and the pad is the SPI's alternate OUTPUT throughout",
          crlf);
    if (pb3_wired) {
        print(serial, "  PB3 carries the wire to PB13: the /2 row - SCK at half the timer "
                      "clock, over that load - is printed and not judged",
              crlf);
    }
    bench.verdict("THE CLOCK IS COUNTED ON ITS OWN PAD: eight rising edges per 8-bit frame at "
                  "EVERY BR code, the fastest included where the pad carries no wire - a pad "
                  "driven by one peripheral reaches another's input, and the counter follows SCK "
                  "to half the timer clock",
                  exact_edges == 8u);
    bench.verdict("and no code is faster than its wire: 64 frames take at least eight SCK "
                  "periods each at the rate asked, PB2 over the division (the polled path's own "
                  "cost the rest; the engines below time the wire)",
                  never_early == 8u);

    SckCounter::enable(false);
    SckCounter::release();
    Moved::release();
    (void)Afio::remap(Remap::spi1, 0);

    // ---- the effective bit rate of a saturated block, per instance ----
    if constexpr (has_two_spi) {
        (void)Spi2Host::init(clock);
        fill_pattern(tx_buf, chunk, 0x11);
        for (uint8_t code = 2; code < 8u; code += 2u) {
            const SpiClock rate = static_cast<SpiClock>(code);
            console_drain();
            const uint32_t t0 = Ruler::now();
            Spi2Host::Request r{};
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
            r.len = chunk;
            r.clock = rate;
            r.engine = SpiEngine::polled;
            (void)Spi2Host::start(r);
            const uint32_t cycles = Ruler::now() - t0;
            const uint32_t bits = 8UL * chunk;
            const uint32_t measured = cycles == 0u ? 0u
                                                   : static_cast<uint32_t>(
                                                         (static_cast<uint64_t>(bits) *
                                                          SysClock::hz) /
                                                         cycles);
            print(serial, "  SPI2 /", spi_division(rate), ": nominal ",
                  Spi2Host::sck_hz(rate) / 1000u, " kHz, ", chunk,
                  " bytes polled measured ", measured / 1000u, " kbit/s", crlf);
        }
        bench.verdict("SPI2's polled bursts run at its OWN bus's divisions - the effective bit "
                      "rate follows PB1 and not the system clock",
                      Spi2Host::reference_hz() == SysClock::pclk1_hz);
        Spi2Host::release();
    } else {
        print(serial, "  this part has one SPI: no second instance to time", crlf);
    }

    // ---- THE RATE ON THE WIRE, inside an engined block, per instance ----
    // No wire wanted: the transmit engine clocks the frames out whatever
    // MISO reads. SPI1 divides PB2, SPI2 PB1 - the bus a loop could not
    // tell wrong. Every reading is taken with the console drained and
    // printed after the last (frame_wire's bound judges the quiet path).
    Dma<1>::open();
    dma_host_live = true;
    (void)Dma1::init(clock);
    NssPad::release();   // the select pad stays an input (the header)
    console_drain();
    const WireReading s1_d4 = frame_wire<Dma1>(SysClock::pclk2_hz, SpiClock::div4,
                                               SpiDataSize::bits8);
    const WireReading s1_d16 = frame_wire<Dma1>(SysClock::pclk2_hz, SpiClock::div16,
                                                SpiDataSize::bits8);
    const WireReading s1_d64 = frame_wire<Dma1>(SysClock::pclk2_hz, SpiClock::div64,
                                                SpiDataSize::bits8);
    const WireReading s1_w4 = frame_wire<Dma1>(SysClock::pclk2_hz, SpiClock::div4,
                                               SpiDataSize::bits16);
    Dma1::release();
    WireReading s2_d2{};
    WireReading s2_d16{};
    if constexpr (has_two_spi) {
        (void)Spi2Dma::init(clock);
        s2_d2 = frame_wire<Spi2Dma>(SysClock::pclk1_hz, SpiClock::div2, SpiDataSize::bits8);
        s2_d16 = frame_wire<Spi2Dma>(SysClock::pclk1_hz, SpiClock::div16, SpiDataSize::bits8);
        Spi2Dma::release();
    }
    dma_host_live = false;
    print(serial, "  a frame inside an engined block, 1792 frames' difference against their "
                  "wire at the rate asked:", crlf);
    print_wire("SPI1 /4", s1_d4);
    print_wire("SPI1 /16", s1_d16);
    print_wire("SPI1 /64", s1_d64);
    print_wire("SPI1 16-bit /4", s1_w4);
    bool engines_on_time = wire_ok(s1_d4) && wire_ok(s1_d16) && wire_ok(s1_d64) &&
                           wire_ok(s1_w4);
    if constexpr (has_two_spi) {
        print_wire("SPI2 /2", s2_d2);
        print_wire("SPI2 /16", s2_d16);
        engines_on_time = engines_on_time && wire_ok(s2_d2) && wire_ok(s2_d16);
    }
    bench.verdict("THE ENGINES RUN AT THE RATE ASKED: a frame inside a block takes its SCK "
                  "periods at the instance's own bus over the division - SPI1 at /4, /16 and /64 "
                  "and in 16-bit frames, SPI2 at /2 and /16 where the part has it - each within "
                  "one SCK period and two poll turns of the wait (the derived bound) on the "
                  "core's counter, judged on quiet readings",
                  engines_on_time);
    host_ready();
}

// ===========================================================================
// b - the host with its MISO held by its own port
// ===========================================================================

void tb_held() {
    third_pad_idle();
    // SPI1 as a host with SCK alone handed to the peripheral: MOSI is
    // RELEASED (PA7, PA6 and PA8 are one node on this board, so a driven
    // MOSI would fight the port) and PA6 is an ordinary output whose
    // level is what every frame reads back.
    Pfic::disable(S1::irq);
    S1::bus_clock(true);
    S1::reset();
    (void)S1::remap(0);
    SckPad::function();
    MosiPad::release();
    NssPad::release();

    struct Case {
        SpiMode mode;
        SpiDataSize bits;
        bool lsb;
    };
    constexpr Case cases[] = {
        {SpiMode::mode0, SpiDataSize::bits8, false},  {SpiMode::mode1, SpiDataSize::bits8, false},
        {SpiMode::mode2, SpiDataSize::bits8, false},  {SpiMode::mode3, SpiDataSize::bits8, false},
        {SpiMode::mode0, SpiDataSize::bits16, false}, {SpiMode::mode0, SpiDataSize::bits8, true},
    };
    uint8_t ones = 0, zeros = 0, modes = 0;
    for (const Case& c : cases) {
        (void)S1::configure({.role = SpiRole::host,
                             .mode = c.mode,
                             .clock = SpiClock::div64,
                             .bits = c.bits,
                             .lsb_first = c.lsb});
        S1::enable();
        S1::flush_rx();
        if (S1::mode() == c.mode && S1::bits() == c.bits) {
            ++modes;
        }
        const uint16_t mask = spi_frame_mask(c.bits);
        for (uint8_t level = 0; level < 2u; ++level) {
            MisoPad::output(level != 0u);
            (void)delay_us(clock, 5);
            S1::flush_rx();
            S1::data(c.bits, 0x00);
            // A 16-bit frame at /64 of PB2 is 7 us: a frame that has not
            // come in a millisecond counts as neither level.
            if (!wait_until<Ruler>([] { return S1::rxne(); }, 1'000)) {
                continue;
            }
            const uint16_t got = S1::data(c.bits);
            if (level != 0u && got == mask) {
                ++ones;
            }
            if (level == 0u && got == 0u) {
                ++zeros;
            }
        }
        (void)S1::disable();
    }
    print(serial, "  six configurations x two levels: ", ones, " read all ones, ", zeros,
          " read all zeros, ", modes, " of 6 read their own mode and width back", crlf);
    bench.verdict("A HOST CLOCKS ITSELF: with MISO held high by the port every frame comes back "
                  "all ones, at both widths, both bit orders and all four modes",
                  ones == 6u);
    bench.verdict("... and held low, all zeros - the receive path is the pad's level and not a "
                  "leftover",
                  zeros == 6u);
    bench.verdict("the four modes and both widths read back out of CTLR1", modes == 6u);

    // A frame written with no clock configured at all is NOT sent: the
    // host's clock is SPE's, and BSY with SPE down is the question.
    (void)S1::disable();
    const bool idle = !S1::busy();
    bench.verdict("with SPE down the block is not busy - the host's clock is the enable's",
                  idle);

    MisoPad::release();
    host_ready();
}

// ===========================================================================
// c - the loopback: the polled loops, the ladder above the pair, the engines, the kernel
// ===========================================================================

namespace kl {

/// The arbiter over the ENGINED host: a request naming SpiEngine::dma is DMA.
using SpiArb = SpiBus<Dma1, P, 4>;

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
        brio::match(
            e,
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

Dma1::Request request(const uint8_t* tx, uint8_t* rx, bool polled) {
    Dma1::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = 8;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div32;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    r.reply = reply_to<Probe, SpiDone>();
    return r;
}

}  // namespace kl

/// THE HIGH-SPEED READ ON THE STRAP: SPI1 at /2 - 72 MHz of SCK, PB2 = HCLK =
/// 144 MHz, the rate 20.4.10's mode is for - reading its own MOSI back through the
/// PA7-PA6 strap, 256 frames polled one at a time on the resource, so the gap
/// between frames is the loop's and the round trip measured is the one inside a
/// frame. `hs` sets HSRXEN, `hs2` HSRXEN2 on top where the class has it and the die
/// keeps it (high_speed_read2(): `kept` says which). Counted: frames that never came
/// (a tick each at most, a frame being 111 ns), frames read wrong, and among them
/// the ones read ONE BIT LATE - the byte shifted one place toward the least
/// significant end with the previous byte's last bit on top, a sample taken before
/// the answer's edge.
struct StrapTop {
    bool done = false;
    bool kept = false;
    uint16_t wrong = 0;
    uint16_t late = 0;
};

template <bool d8 = (device::device_class == DeviceClass::v30x_d8)>
StrapTop strap_top_run(bool hs, bool hs2) {
    StrapTop t{};
    constexpr uint16_t n = 256;
    S1::bus_clock(true);
    S1::reset();
    (void)S1::remap(0);
    (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div2, .nss = SpiNss::software});
    bool up = true;
    if (hs) {
        up = S1::high_speed_read(true);
    }
    if constexpr (d8) {
        if (hs2) {
            t.kept = S1::high_speed_read2(true, SysClock::pclk2_hz);
        }
    }
    S1::enable();
    S1::flush_rx();
    uint8_t prev = 0;
    uint16_t came = 0;
    for (uint16_t i = 0; up && i < n; ++i) {
        const uint8_t want = static_cast<uint8_t>(0x5Au + i * 0x0Bu);
        S1::data8(want);
        if (!wait_ticks<P>([] { return S1::rxne(); }, 1u)) {
            break;
        }
        const uint8_t got = S1::data8();
        ++came;
        if (got != want) {
            ++t.wrong;
            if (got == static_cast<uint8_t>((want >> 1) | ((prev & 1u) << 7))) {
                ++t.late;
            }
        }
        prev = want;
    }
    t.done = up && came == n;
    (void)S1::high_speed_read(false);
    (void)S1::disable();
    return t;
}

void print_strap_top(const char* label, const StrapTop& t) {
    print(serial, "    ", label, ": ", t.done ? "done" : "STALLED", ", ", t.wrong, " of 256 wrong (", t.late,
          " one bit late)", crlf);
}

void tc_loop() {
    if (!need_loop()) {
        return;
    }
    host_ready();

    // ---- the polled read: no interrupt at all ----
    // The four modes, both widths and both bit orders are the pair's (d, l),
    // judged by a foreign client; here the loop's own read-back.
    fill_pattern(tx_buf, 32, 0x20);
    for (uint16_t i = 0; i < 32; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t ps0 = host_xfer(nullptr, 0, tx_buf, rx_buf, 32, SpiMode::mode0, SpiClock::div16,
                                  SpiDataSize::bits8, true);
    bench.verdict("THE LOOPBACK, POLLED: 32 frames come back byte-exact, and no interrupt of the SPI block is "
                  "taken (the host arms none)",
                  ps0 == spi_ok && same(tx_buf, rx_buf, 32) && spi1_isr_entries == 0u);

    // ---- a command phase and a read with no out buffer ----
    cmd_buf[0] = 0x9F;
    fill_pattern(tx_buf, 16, 0x71);
    for (uint16_t i = 0; i < 16; ++i) {
        rx_buf[i] = 0xEE;
    }
    const uint8_t cs = host_xfer(cmd_buf, 1, tx_buf, rx_buf, 16, SpiMode::mode0, SpiClock::div16,
                                 SpiDataSize::bits8, true);
    bench.verdict("a command frame then a data phase, the data read back exact",
                  cs == spi_ok && same(tx_buf, rx_buf, 16));
    for (uint16_t i = 0; i < 8; ++i) {
        rx_buf[i] = 0;
    }
    const uint8_t rd = host_xfer(nullptr, 0, nullptr, rx_buf, 8, SpiMode::mode0, SpiClock::div16,
                                 SpiDataSize::bits8, true);
    bool ff = true;
    for (uint16_t i = 0; i < 8; ++i) {
        ff = ff && rx_buf[i] == 0xFFu;
    }
    bench.verdict("a read with no out buffer clocks 0xFF dummies and reads them back on the loop",
                  rd == spi_ok && ff);

    // ---- the ladder, and 4 KB at the fastest code that is clean ----
    uint32_t best = 0;
    uint32_t first_bad = 0;
    uint8_t never_early = 0;
    for (uint8_t code = 8; code-- > 0;) {
        const SpiClock rate = static_cast<SpiClock>(code);
        fill_pattern(tx_buf, chunk, static_cast<uint8_t>(0xA0u + code));
        for (uint16_t i = 0; i < chunk; ++i) {
            rx_buf[i] = 0xEE;
        }
        console_drain();
        const uint32_t t0 = Ruler::now();
        const uint8_t st = host_xfer(nullptr, 0, tx_buf, rx_buf, chunk, SpiMode::mode0, rate,
                                     SpiDataSize::bits8, true);
        const uint32_t cycles = Ruler::now() - t0;
        const bool ok = st == spi_ok && same(tx_buf, rx_buf, chunk);
        // A polled read keeps one frame in flight and is slower than its
        // wire by the turn; no code may be faster than it.
        const uint64_t wire = 8ULL * chunk * spi_division(rate) * SysClock::hz / SysClock::pclk2_hz;
        if (cycles >= wire) {
            ++never_early;
        }
        print(serial, "  /", spi_division(rate), " (", Host1::sck_hz(rate) / 1000u, " kHz): ",
              chunk, " bytes polled in ", cycles, " cycles (", cycles / chunk, " per frame)",
              ok ? "  byte-exact" : "  MISMATCH", crlf);
        if (ok && first_bad == 0u) {
            best = Host1::sck_hz(rate);
        } else if (!ok && first_bad == 0u) {
            first_bad = Host1::sck_hz(rate);
        }
    }
    print(serial, "  the loop is clean to ", best / 1000u, " kHz");
    if (first_bad != 0u) {
        print(serial, " and breaks at ", first_bad / 1000u, " kHz");
    }
    print(serial, crlf);
    bench.verdict("the strap carries the slowest codes clean, every one to 1 MHz of SCK at least; the "
                  "fastest clean code and the first that breaks are printed above, not judged",
                  best >= 1'000'000UL);
    bench.verdict("and no code is faster than its wire: 256 frames take at least eight SCK "
                  "periods each at the rate asked, PB2 over the division (letter a times the "
                  "wire itself, on the engines)",
                  never_early == 8u);

    // 4 KB at the fastest code that passed: the same chunk sixteen times,
    // which is what a 10 KB part can afford.
    const auto top = spi_rate_for(Host1::reference_hz(), best);
    uint16_t bad_chunks = 0;
    if (top) {
        console_drain();
        const uint32_t t0 = Ruler::now();
        for (uint8_t k = 0; k < 16u; ++k) {
            fill_pattern(tx_buf, chunk, static_cast<uint8_t>(k * 13u + 3u));
            for (uint16_t i = 0; i < chunk; ++i) {
                rx_buf[i] = 0xEE;
            }
            const uint8_t st = host_xfer(nullptr, 0, tx_buf, rx_buf, chunk, SpiMode::mode0, *top,
                                         SpiDataSize::bits8, true);
            if (st != spi_ok || !same(tx_buf, rx_buf, chunk)) {
                ++bad_chunks;
            }
        }
        const uint32_t cycles = Ruler::now() - t0;
        print(serial, "  4096 bytes at ", best / 1000u, " kHz in ", cycles / 1000u,
              " thousand cycles, ", bad_chunks, " of 16 chunks wrong", crlf);
    }
    bench.verdict("FOUR KILOBYTES at the fastest code the strap carries, byte-exact",
                  top.has_value() && bad_chunks == 0u);

    // ---- the high-speed read at 72 MHz of SCK, on the strap ----
    // Counts printed and not judged: what the mode buys on a loop is this die's
    // answer timing against its own sample, which no written figure states, and a
    // host's RXNE comes whatever MISO carried, so no verdict here could fail on the
    // data. The counts are the reading.
    const StrapTop top_plain = strap_top_run<>(false, false);
    const StrapTop top_fast = strap_top_run<>(true, false);
    const StrapTop top_two = strap_top_run<>(true, true);
    print(serial, "  256 bytes polled on the strap at /2, ", SysClock::pclk2_hz / 2u / 1000u, " kHz of SCK:", crlf);
    print_strap_top("without HSRXEN", top_plain);
    print_strap_top("with HSRXEN", top_fast);
    if (top_two.kept) {
        print_strap_top("with HSRXEN and HSRXEN2", top_two);
    } else {
        print(serial, "    HSRXEN2: ",
              device::device_class == DeviceClass::v30x_d8 ? "not kept - this die's lot has no HSRXEN2"
                                                            : "not this class's (20.4.10)",
              crlf);
    }
    host_ready();

    // ---- the DMA engines ----
    dma_host_live = true;
    bus_ao_live = false;
    Dma<1>::open();
    (void)Dma1::init(clock);
    fill_pattern(tx_buf, chunk, 0x3C);
    for (uint16_t i = 0; i < chunk; ++i) {
        rx_buf[i] = 0xEE;
    }
    console_drain();
    uint32_t t0 = Ruler::now();
    const uint8_t ds = dma_xfer(nullptr, 0, tx_buf, rx_buf, chunk, SpiClock::div4,
                                SpiDataSize::bits8, false);
    uint32_t cycles = Ruler::now() - t0;
    print(serial, "  ", chunk, " bytes at /4 on the engines (channels ", S1::dma_tx_channel,
          " and ", S1::dma_rx_channel, "): status ", ds, " in ", cycles, " cycles (",
          cycles / chunk, " per frame; the wire alone 32)",
          same(tx_buf, rx_buf, chunk) ? "  byte-exact" : "  MISMATCH", crlf);
    bench.verdict("A BLOCK THROUGH BOTH ENGINES completes spi_ok, byte-exact, on the two "
                  "channels table 11-5 wires to this instance",
                  ds == spi_ok && same(tx_buf, rx_buf, chunk));

    // THE COMMAND RULE: a command phase with a data phase behind it runs in the
    // loop inside start() at any length, here one frame and 32, and the data
    // on the engines: one channel interrupt for the transaction, and no frame
    // of the command in the in buffer.
    cmd_buf[0] = 0x0B;
    fill_pattern(tx_buf, 64, 0x5A);
    for (uint16_t i = 0; i < 64; ++i) {
        rx_buf[i] = 0xEE;
    }
    spi1_dma_entries = 0;
    const uint8_t cds = dma_xfer(cmd_buf, 1, tx_buf, rx_buf, 32, SpiClock::div8,
                                 SpiDataSize::bits8, false);
    const uint32_t cds_dma = spi1_dma_entries;
    const bool cds_same = same(tx_buf, rx_buf, 32);
    for (uint16_t i = 0; i < 64; ++i) {
        rx_buf[i] = 0xEE;
    }
    spi1_dma_entries = 0;
    const uint8_t chained = dma_xfer(tx_buf + 32, 32, tx_buf, rx_buf, 32, SpiClock::div8,
                                     SpiDataSize::bits8, false);
    const uint32_t chained_dma = spi1_dma_entries;
    print(serial, "  a command frame in the loop then 32 data frames on the engines: ", cds_dma,
          " channel interrupt(s); 32 command frames in the loop then 32 data frames: ", chained_dma, crlf);
    bench.verdict("a command frame in the loop inside start() then 32 data frames on the engines, exact, one "
                  "channel interrupt",
                  cds == spi_ok && cds_same && cds_dma == 1u);
    bench.verdict("A COMMAND PHASE OF 32 FRAMES runs in the loop too, one fixed rule at any length: one channel "
                  "interrupt, the data exact",
                  chained == spi_ok && same(tx_buf, rx_buf, 32) && chained_dma == 1u);

    // THE BEAT IS THE FRAME: sixteen 16-bit frames over half-word aligned
    // buffers ride the engines as half-words, one channel interrupt for the
    // transaction and no SPI one; the same frames over buffers one byte
    // off are a block the engines cannot carry, REFUSED, the in buffer
    // untouched; named polled they run in the loop, exact.
    fill_pattern(tx_buf, 32, 0x42);
    for (uint16_t i = 0; i < 32; ++i) {
        rx_buf[i] = 0xEE;
    }
    spi1_isr_entries = 0;
    spi1_dma_entries = 0;
    const uint8_t hs = dma_xfer(nullptr, 0, tx_buf, rx_buf, 16, SpiClock::div8,
                                SpiDataSize::bits16, false);
    const uint32_t hs_isr = spi1_isr_entries;
    const uint32_t hs_dma = spi1_dma_entries;
    const bool hs_same = same(tx_buf, rx_buf, 32);
    fill_pattern(tx_buf + 1, 32, 0x24);
    for (uint16_t i = 0; i < 33; ++i) {
        rx_buf[i] = 0xEE;
    }
    spi1_isr_entries = 0;
    spi1_dma_entries = 0;
    const uint8_t ps = dma_xfer(nullptr, 0, tx_buf + 1, rx_buf + 1, 16, SpiClock::div8,
                                SpiDataSize::bits16, false);
    const uint32_t ps_isr = spi1_isr_entries;
    const uint32_t ps_dma = spi1_dma_entries;
    const bool ps_untouched = all_bytes(rx_buf, 33, 0xEEu);
    const uint8_t pl = dma_xfer(nullptr, 0, tx_buf + 1, rx_buf + 1, 16, SpiClock::div8, SpiDataSize::bits16, true);
    const uint32_t pl_dma = spi1_dma_entries;
    print(serial, "  16 frames of 16 bits on the engined host: aligned ", hs_isr, " SPI and ",
          hs_dma, " channel interrupt(s); one byte off status ", ps, " with ", ps_isr, " SPI and ", ps_dma,
          " channel interrupt(s); one byte off named polled, status ", pl, crlf);
    bench.verdict("16-bit frames over aligned buffers ride the engines as half-words: one "
                  "channel interrupt, no SPI one, exact",
                  hs == spi_ok && hs_same && hs_isr == 0u && hs_dma == 1u);
    bench.verdict("over buffers one byte off the engines cannot carry them: refused, spi_rejected, no interrupt "
                  "at all, the in buffer untouched",
                  ps == spi_rejected && ps_untouched && ps_isr == 0u && ps_dma == 0u);
    bench.verdict("... and the same frames named polled run in the loop, no interrupt, exact",
                  pl == spi_ok && same(tx_buf + 1, rx_buf + 1, 32) && pl_dma == 0u);

    // ---- the kernel, over the engined host ----
    dma_host_live = false;
    kl::BusKernel::init_all();
    bus_ao_live = true;
    fill_pattern(kl::out_a, 8, 0x01);
    fill_pattern(kl::out_b, 8, 0x02);
    for (uint8_t i = 0; i < 4u; ++i) {
        post<kl::SpiArb>(kl::request(kl::out_a, (i == 3u) ? kl::in_a : nullptr, i == 1u));
    }
    kl::pump_until(4, 300);
    print(serial, "  four queued transactions (one polled, three on the engines): replies ", kl::Probe::n, " [",
          kl::Probe::replies[0], " ", kl::Probe::replies[1], " ", kl::Probe::replies[2], " ",
          kl::Probe::replies[3], "]", crlf);
    bench.verdict("four transactions through SpiBus, four replies - util/spi_bus.hpp and "
                  "util/bus_master.hpp unchanged on this architecture",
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
    bench.verdict("the arbiter rejects what it cannot queue, immediately",
                  kl::Probe::rejected != 0u);
    bench.verdict("... and every request is still answered exactly once", kl::Probe::n == 6u);

    kl::Probe::clear_tally();
    post<kl::SpiArb>(PrepareSleep{
        .depth = SleepDepth::standby,
        .reply = reply_to<kl::Probe, SleepVote>(),
    });
    kl::pump();
    bench.verdict("an IDLE bus votes for the sleep", kl::Probe::votes == 1u && kl::Probe::last_vote);
    kl::Probe::clear_tally();
    post<kl::SpiArb>(kl::request(kl::out_a, nullptr, false));
    post<kl::SpiArb>(PrepareSleep{
        .depth = SleepDepth::standby,
        .reply = reply_to<kl::Probe, SleepVote>(),
    });
    kl::pump();
    kl::pump_until(2, 100);
    print(serial, "  the vote from a BUSY bus: ", kl::Probe::votes, " vote(s), last ",
          kl::Probe::last_vote ? "yes" : "no", crlf);
    bench.verdict("a BUSY bus votes against it", kl::Probe::votes == 1u && !kl::Probe::last_vote);
    bus_ao_live = false;
    Dma1::release();
    host_ready();
}

// ===========================================================================
// e - the flags, the vectors, the line modes, the disable rule
// ===========================================================================

volatile uint32_t err_isr_entries = 0;
volatile uint32_t err_isr_flags = 0;
volatile bool err_mode = false;

void te_flags() {
    third_pad_idle();
    Pfic::disable(S1::irq);
    S1::bus_clock(true);
    S1::reset();
    (void)S1::remap(0);

    // ---- the reset values (table 20-1) ----
    const bool reset_ok = S1::regs().CTLR1 == 0u && S1::regs().CTLR2 == 0u &&
                          S1::regs().STATR == 0x0002u && S1::crc_polynomial() == 0x0007u;
    print(serial, "  after the RCC reset pulse: CTLR1=", hex(S1::regs().CTLR1), " CTLR2=",
          hex(S1::regs().CTLR2), " STATR=", hex(S1::status()), " CRCR=",
          hex(S1::crc_polynomial()), crlf);
    bench.verdict("the reset values are the chapter's: TXE up alone in STATR, the polynomial 7",
                  reset_ok);

    // ---- the overrun, and the sequence that clears it ----
    const bool loop = pads_linked<MosiPad, MisoPad>();
    if (loop) {
        (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div64});
        SckPad::function();
        MosiPad::function();
        MisoPad::input();
        S1::enable();
        S1::flush_rx();
        // A frame at /64 of PB2 is 3.6 us: a millisecond a flag is ample,
        // and a flag that never came leaves OVR down, a failed verdict.
        bool clocked = true;
        for (uint8_t i = 0; i < 3u; ++i) {
            S1::data8(static_cast<uint8_t>(0x40u + i));
            clocked = wait_until<Ruler>([] { return S1::txe(); }, 1'000) && clocked;
        }
        clocked = wait_until<Ruler>([] { return !S1::busy(); }, 1'000) && clocked;
        const bool ovr = S1::overrun();
        S1::clear_overrun();
        const bool gone = !S1::overrun();
        print(serial, "  three frames clocked with nothing read: OVR ", ovr ? "set" : "CLEAR",
              ", after the DATAR-then-STATR read ", gone ? "clear" : "STILL SET", crlf);
        bench.verdict("THE OVERRUN IS A LEVEL WITH A SEQUENCE: frames arriving on a full buffer "
                      "raise OVR, and a DATAR read followed by a STATR read is what clears it",
                      clocked && ovr && gone);
        (void)S1::disable();
    } else {
        bench.skip("the overrun wants a frame to arrive: no strap between PA7 and PA6");
    }

    // ---- the CRC error flag: the one rc_w0 bit of STATR ----
    // RAISED FOR REAL ON ONE BOARD: SPI1 a host with MOSI given back and
    // MISO held by its port, as letter b holds it, so every frame received
    // is the pad's level. One data frame, CRCNEXT set right behind it
    // (20.2.5), so the host sends its CRC frame and compares the frame it
    // receives in that slot with RCRCR. Held high, that frame is 0xFF
    // against the CRC of one 0xFF frame, 0xF3 under the polynomial 7:
    // CRCERR. Held low, both are 0x00: no error - the control that says the
    // flag is the comparison and not a standing bit.
    const auto crc_error_with_miso = [](bool level, bool& framed, uint8_t& crc_frame) {
        S1::reset();
        (void)S1::configure({.role = SpiRole::host,
                             .clock = SpiClock::div64,
                             .crc = true,
                             .crc_polynomial = 0x0007u});
        SckPad::function();
        MosiPad::release();
        MisoPad::output(level);
        (void)delay_us(clock, 5);
        S1::enable();
        S1::flush_rx();
        S1::data8(0xA5u);
        S1::crc_next();
        // A frame at /64 of PB2 is 3.6 us: a millisecond a flag is ample.
        framed = wait_until<Ruler>([] { return S1::rxne(); }, 1'000);
        (void)S1::data8();
        framed = wait_until<Ruler>([] { return S1::rxne(); }, 1'000) && framed;   // the CRC frame
        crc_frame = S1::data8();
        framed = wait_until<Ruler>([] { return !S1::busy(); }, 1'000) && framed;
        return S1::crc_error();
    };
    bool framed_low = false;
    bool framed_high = false;
    uint8_t frame_low = 0;
    uint8_t frame_high = 0;
    const bool crc_low = crc_error_with_miso(false, framed_low, frame_low);
    const bool crc_high = crc_error_with_miso(true, framed_high, frame_high);
    const uint16_t rcrc_high = S1::rx_crc();
    S1::clear_crc_error();
    const bool crc_gone = !S1::crc_error();
    S1::regs().STATR = static_cast<uint16_t>(S1::regs().STATR | spi_crcerr);
    const bool crc_one_ignored = !S1::crc_error();
    (void)S1::disable();
    MisoPad::release();
    SckPad::release();
    print(serial, "  a CRC frame received against RCRCR: MISO held low ", crc_low ? "CRCERR SET" : "no error",
          " (the frame read ", hex(frame_low), "), held high ", crc_high ? "CRCERR set" : "NO ERROR",
          " (the frame read ", hex(frame_high), ", RCRCR ", hex(rcrc_high), "); then a zero into its bit ",
          crc_gone ? "cleared it" : "DID NOT clear it",
          ", and a one written ", crc_one_ignored ? "left it down" : "SET IT", crlf);
    bench.verdict("CRCERR IS THE RECEIVED CRC FRAME AGAINST RCRCR: raised when the frame differs (MISO held high), "
                  "not when it matches (held low)",
                  framed_low && framed_high && !crc_low && crc_high);
    bench.verdict("... and it is the one flag of STATR a program writes: cleared by a ZERO into its bit and ones "
                  "everywhere else, a one written leaving it down",
                  crc_high && crc_gone && crc_one_ignored);

    // ---- the mode fault: SSI dropped under software management ----
    (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div64,
                         .nss = SpiNss::software});
    S1::enable();
    S1::software_select(true);   // SSI low: "the SSI bit is cleared" of 20.2.7
    (void)delay_us(clock, 5);
    const bool modf = S1::mode_fault();
    const bool demoted = S1::role() == SpiRole::client || !S1::enabled();
    print(serial, "  SSI dropped on a software-managed host: MODF ", modf ? "set" : "clear",
          ", CTLR1=", hex(S1::regs().CTLR1), " STATR=", hex(S1::status()), " (the block ",
          demoted ? "was demoted" : "kept its role", ")", crlf);
    bench.verdict("THE MODE FAULT IS THE DEMOTION: clearing SSI under software management raises "
                  "MODF",
                  modf);
    bench.verdict("... and the silicon takes the host's role away with it, which is why the "
                  "engine's select is a GPIO and SPI1's strapped NSS pad is never handed over",
                  demoted);

    // WHICH SEQUENCE PUTS MODF DOWN. 20.2.7 names two steps - "first
    // perform a read or write operation to STATR, and then write to
    // CTLR1". Each attempt below starts from a fresh fault (the block
    // reset, a software-managed host, SSI dropped) with interrupts masked,
    // and differs only in what happens between the two steps: nothing,
    // which is the chapter's sequence done strictly and the one judged;
    // then a CTLR1 read (the shape `CTLR1 = CTLR1` compiles to, and so
    // clear_mode_fault()'s), a CTLR2 read, and a second STATR read, each
    // printed. The CH32V203C8T6 leaves the flag standing after an access
    // to another register of the block between the two steps, the
    // CH32V303CBT6 clears it all the same; the manual does not say which,
    // and brio depends on neither answer once the driver writes the
    // strict sequence - so those are measurements, and the strict one
    // is the verdict.
    const auto raise_fault = [] {
        S1::reset();
        (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div64,
                             .nss = SpiNss::software});
        S1::enable();
        S1::software_select(true);
        (void)delay_us(clock, 5);
        return S1::mode_fault();
    };
    // between: 0 nothing, 1 a CTLR1 read, 2 a CTLR2 read, 3 a second STATR read.
    // Returns whether MODF went down; `took` says whether a write raising
    // MSTR, SSI and SPE then took (SPE never takes while the flag stands).
    const auto attempt = [&](uint8_t between, bool& raised, bool& took) {
        raised = raise_fault();
        bool down = false;
        {
            P::CriticalSection cs;
            auto& r = S1::regs();
            const uint16_t c = r.CTLR1;
            (void)r.STATR;
            if (between == 1u) {
                (void)r.CTLR1;
            } else if (between == 2u) {
                (void)r.CTLR2;
            } else if (between == 3u) {
                (void)r.STATR;
            }
            r.CTLR1 = c;
            down = (r.STATR & spi_modf) == 0u;
        }
        S1::regs().CTLR1 =
            static_cast<uint16_t>(S1::regs().CTLR1 | spi_ssi | spi_mstr | spi_spe);
        took = (S1::regs().CTLR1 & spi_spe) != 0u;
        return down;
    };
    const char* between_names[] = {"nothing (20.2.7 done strictly)", "a CTLR1 read",
                                   "a CTLR2 read", "a second STATR read"};
    bool strict_raised = false;
    bool strict_took = false;
    const bool strict_down = attempt(0, strict_raised, strict_took);
    print(serial, "  MODF, a STATR read and the CTLR1 write with nothing between: ",
          strict_down ? "cleared" : "LEFT STANDING", ", and a write raising SPE ",
          strict_took ? "took" : "did not take", " after it", crlf);
    for (uint8_t k = 1; k <= 3u; ++k) {
        bool raised = false;
        bool took = false;
        const bool down = attempt(k, raised, took);
        print(serial, "  measured: with ", between_names[k], " between the two steps, MODF ",
              !raised ? "was not raised" : down ? "cleared" : "stood", ", SPE ",
              took ? "took" : "did not take", crlf);
    }
    bool driver_raised = false;
    {
        driver_raised = raise_fault();
        const bool driver_down = S1::clear_mode_fault();
        print(serial, "  clear_mode_fault(): ",
              !driver_raised ? "found no fault" : driver_down ? "cleared it" : "LEFT IT STANDING",
              crlf);
        bench.verdict("and clear_mode_fault(), which keeps the two steps adjacent, clears it too",
                      driver_raised && driver_down);
    }
    bench.verdict("MODF HAS A WAY DOWN IN SOFTWARE: 20.2.7's STATR read followed by the CTLR1 "
                  "write, with no other access to the block between them, clears the flag, and "
                  "a write raising SPE takes after it",
                  strict_raised && strict_down && strict_took && driver_raised);
    S1::reset();
    (void)S1::disable();

    // ---- the interrupt: the error line reaches the vector ----
    S1::reset();
    (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div64,
                         .nss = SpiNss::software});
    err_isr_entries = 0;
    err_isr_flags = 0;
    err_mode = true;
    S1::error_interrupt(true);
    S1::enable();
    Pfic::enable(S1::irq);
    S1::software_select(true);
    (void)delay_us(clock, 200);
    Pfic::disable(S1::irq);
    err_mode = false;
    S1::error_interrupt(false);
    S1::clear_mode_fault();
    print(serial, "  the error line: ", err_isr_entries, " entr", err_isr_entries == 1u ? "y" : "ies",
          " carrying ", hex(err_isr_flags), crlf);
    bench.verdict("SPI1's vector carries the error sources under ERRIE, and the ISR body hands "
                  "back exactly the raised-and-enabled ones",
                  err_isr_entries >= 1u && (err_isr_flags & SpiFlag::mode_fault) != 0u);
    (void)S1::disable();

    // ---- the bidirectional line mode: one pad, both directions ----
    if (loop) {
        S1::reset();
        (void)S1::configure({.role = SpiRole::host,
                             .mode = SpiMode::mode0,
                             .clock = SpiClock::div64,
                             .direction = SpiDirection::half_duplex_out});
        SckPad::function();
        MosiPad::function();
        MisoPad::release();   // the one data line is MOSI here
        S1::enable();
        S1::data8(0xC3);
        // A frame at /64 of PB2 is 3.6 us: a millisecond a flag is ample,
        // and each flag's answer is in the verdict below.
        const bool sent = wait_until<Ruler>([] { return !S1::busy(); }, 1'000);
        // Turn around: the same pad, listening. The strap holds the level
        // the port puts on PA6, and BIDIMODE's input is MOSI.
        S1::half_duplex_output(false);
        MisoPad::output(true);   // the node held high through the strap
        (void)delay_us(clock, 10);
        S1::flush_rx();
        const bool got_high =
            wait_until<Ruler>([] { return S1::rxne(); }, 1'000) && S1::data8() == 0xFFu;
        MisoPad::output(false);
        (void)delay_us(clock, 10);
        S1::flush_rx();
        const bool got_low =
            wait_until<Ruler>([] { return S1::rxne(); }, 1'000) && S1::data8() == 0x00u;
        print(serial, "  bidirectional on ONE pad: the frame went out (", sent ? "BSY fell" : "BSY stood",
              "), and with BIDIOE cleared the same pad read ", got_high ? "all ones" : "not ones",
              " then ", got_low ? "all zeros" : "not zeros", crlf);
        bench.verdict("THE ONE-WIRE LINE MODE: BIDIMODE with BIDIOE drives a frame out of MOSI, "
                      "and clearing BIDIOE turns the same pad into the receiver - the clock runs "
                      "on either side of the turn",
                      sent && got_high && got_low);
        MisoPad::release();
        (void)S1::disable();

        // ---- the receive-only host and how it is stopped ----
        S1::reset();
        (void)S1::configure({.role = SpiRole::host,
                             .mode = SpiMode::mode0,
                             .clock = SpiClock::div128,
                             .direction = SpiDirection::receive_only});
        SckPad::function();
        MosiPad::release();
        MisoPad::output(true);
        S1::enable();
        // The clock free-runs the moment SPE is up: nothing is written.
        uint32_t frames = 0;
        for (uint32_t k = 0; k < 4u; ++k) {
            // A frame at /128 of PB2 is 7 us: a millisecond is ample.
            if (wait_until<Ruler>([] { return S1::rxne(); }, 1'000)) {
                (void)S1::data8();
                ++frames;
            }
        }
        const bool busy_stands = S1::busy();
        const auto stop = S1::stop_receive_only(SpiDataSize::bits8);
        const auto& last = stop.last;
        const bool stopped = !S1::enabled() && stop.stopped;
        print(serial, "  receive-only host: ", frames,
              " frames arrived with nothing written, BSY ",
              busy_stands ? "STANDS while SPE is up" : "was down",
              ", the stop verb handed back ",
              last ? "the last frame" : "no frame", " and dropped SPE", crlf);
        bench.verdict("A RECEIVE-ONLY HOST CLOCKS ITSELF: with RXONLY set the clock runs as long "
                      "as SPE stands, so frames arrive with nothing written",
                      frames == 4u);
        bench.verdict("... and it is stopped by dropping SPE and reading the last frame out, "
                      "never by waiting for a BSY that the running clock keeps up",
                      stopped);
        MisoPad::release();
        (void)S1::disable();
    } else {
        bench.skip("the line modes and the receive-only host want the PA7-PA6 strap");
    }

    // ---- the I2S register where the part has no I2S ----
    S1::reset();
    const bool i2s_bit = S1::i2s_config_writable();
    if constexpr (device::has_i2s) {
        print(serial, "  SPI1's SPI_I2S_CFGR's I2SMOD ", i2s_bit ? "TAKES a write" : "reads back zero",
              "; the I2S face is SPI2's and SPI3's on this part (test_vx03_i2s)", crlf);
    } else {
        print(serial, "  SPI_I2S_CFGR's I2SMOD ", i2s_bit ? "TAKES a write" : "reads back zero",
              " on this part; the datasheet's resource table names no I2S for this series and no "
              "package bonds an audio signal",
              crlf);
    }
    S1::bus_clock(false);
    host_ready();
}

// ===========================================================================
// The CH32V303's third instance against its second (letters f..i)
// ===========================================================================
//
// Every name below hangs on the letters' template parameter and every
// body is `if constexpr` on it, so a part without SPI3 forms none of it and
// carries none of it - its state included.

constexpr bool has_spi3 = spi_present(3);

/// The pads of the two ends: SPI2's one column and SPI3's default one,
/// wired pad to pad on the evaluation board.
template <bool on>
struct Link {
    /// The two resources, named through `on` so that nothing of SPI3 is
    /// formed on a part without it.
    using S1 = Spi<on ? 1u : 1u>;
    using S2 = Spi<on ? 2u : 2u>;
    using S3 = Spi<on ? 3u : 3u>;
    static constexpr SpiPins two = spi_pins_for(2, 0);
    static constexpr SpiPins three = spi_pins_for(3, 0);
    /// SPI1's second column: the very pads of SPI3's default one, so the
    /// same four wires reach SPI2 from SPI1 while SPI3 is gated off.
    static constexpr SpiPins one_b = spi_pins_for(1, 1);
    static_assert(one_b.nss == three.nss && one_b.sck == three.sck &&
                      one_b.miso == three.miso && one_b.mosi == three.mosi,
                  "test_vx03_spi: SPI1's second column is SPI3's default one (tables 10-32 and "
                  "10-33) - letter h's second half rides on that");
    using Sel2 = Pin<two.nss.port, two.nss.pin>;
    using Sck2 = Pin<two.sck.port, two.sck.pin>;
    using Miso2 = Pin<two.miso.port, two.miso.pin>;
    using Mosi2 = Pin<two.mosi.port, two.mosi.pin>;
    using Sel3 = Pin<three.nss.port, three.nss.pin>;
    using Sck3 = Pin<three.sck.port, three.sck.pin>;
    using Miso3 = Pin<three.miso.port, three.miso.pin>;
    using Mosi3 = Pin<three.mosi.port, three.mosi.pin>;

    static void all_released() {
        Pfic::disable(S2::irq);
        Pfic::disable(S3::irq);
        S2::bus_clock(true);
        S2::reset();
        S2::bus_clock(false);
        S3::bus_clock(true);
        S3::reset();
        (void)S3::remap(0);
        S3::bus_clock(false);
        Sel2::release();
        Sck2::release();
        Miso2::release();
        Mosi2::release();
        Sel3::release();
        Sck3::release();
        Miso3::release();
        Mosi3::release();
    }

    /// The four wires, each driven from one end and read at the other
    /// against the opposite pull.
    static bool wired() {
        const bool sel = pads_linked<Sel2, Sel3>();
        const bool sck = pads_linked<Sck2, Sck3>();
        const bool miso = pads_linked<Miso2, Miso3>();
        const bool mosi = pads_linked<Mosi2, Mosi3>();
        print(serial, "  the wires PB12-PA15 ", sel ? "in place" : "ABSENT", ", PB13-PB3 ",
              sck ? "in place" : "ABSENT", ", PB14-PB4 ", miso ? "in place" : "ABSENT",
              ", PB15-PB5 ", mosi ? "in place" : "ABSENT", crlf);
        return sel && sck && miso && mosi;
    }
};

// ---------------------------------------------------------------------------
// h and i - blocks through the four channels
// ---------------------------------------------------------------------------

/// A block each way between SPI2 (host) and SPI3 (client), every frame
/// moved by a channel: DMA1's 4 and 5 for SPI2, DMA2's 1 and 2 for SPI3.
/// The channels are polled - no vector - and put away after.
struct BlockResult {
    bool done;
    uint32_t cycles;
    uint16_t host_wrong;
    uint16_t client_wrong;
    /// How the wrong frames are wrong. `host_late`: the host read the
    /// client's frame ONE BIT LATE - shifted one place toward the least
    /// significant end with the previous frame's last bit on top, which
    /// is what a sample taken before the answer's edge reads in MSB-first
    /// order. `client_shifted`: the client took the host's PREVIOUS frame,
    /// a frame lost or gained. The first wrong pair of each side is kept
    /// as printed evidence (expected, then read).
    uint16_t host_late;
    uint16_t client_shifted;
    uint16_t host_first[2];
    uint16_t client_first[2];
};

/// A frame the host sampled one bit early against the client's edge: the
/// client's frame `now` shifted one place right, `before`'s last bit on
/// top (MSB first, the order every block here runs in).
template <typename Elem>
constexpr Elem one_bit_late(Elem now, Elem before) {
    constexpr uint32_t top = 8u * sizeof(Elem) - 1u;
    return static_cast<Elem>((static_cast<uint32_t>(now) >> 1) |
                             ((static_cast<uint32_t>(before) & 1u) << top));
}

/// The four buffers of a block compared, frame by frame, into `res`.
template <typename Elem>
void judge_block(BlockResult& res, const Elem* host_out, const Elem* host_in,
                 const Elem* client_out, const Elem* client_in, uint16_t n) {
    for (uint16_t i = 0; i < n; ++i) {
        if (host_in[i] != client_out[i]) {
            if (res.host_wrong == 0u) {
                res.host_first[0] = client_out[i];
                res.host_first[1] = host_in[i];
            }
            ++res.host_wrong;
            if (i > 0u && host_in[i] == one_bit_late<Elem>(client_out[i], client_out[i - 1u])) {
                ++res.host_late;
            }
        }
        if (client_in[i] != host_out[i]) {
            if (res.client_wrong == 0u) {
                res.client_first[0] = host_out[i];
                res.client_first[1] = client_in[i];
            }
            ++res.client_wrong;
            if (i > 0u && client_in[i] == host_out[i - 1u]) {
                ++res.client_shifted;
            }
        }
    }
}

template <bool on, typename Elem>
struct BlockBuffers {
    static constexpr uint16_t count = 256u / sizeof(Elem);
    static inline Elem host_out[count];
    static inline Elem host_in[count];
    static inline Elem client_out[count];
    static inline Elem client_in[count];
};

template <bool on, typename Elem>
BlockResult block_run(SpiClock rate, bool high_speed) {
    using L = Link<on>;
    using B = BlockBuffers<on, Elem>;
    using H = typename L::S2;
    using C = typename L::S3;
    using HostTx = DmaChannel<H::dma_tx_slot.controller, H::dma_tx_slot.channel>;
    using HostRx = DmaChannel<H::dma_rx_slot.controller, H::dma_rx_slot.channel>;
    using ClientTx = DmaChannel<C::dma_tx_slot.controller, C::dma_tx_slot.channel>;
    using ClientRx = DmaChannel<C::dma_rx_slot.controller, C::dma_rx_slot.channel>;
    // Each channel programmed here is its own instance's request's, as the
    // instance's transport claims it (docs/design/dma.md, "The ownership rule").
    static_assert(dma_claim<DmaSlotId<H::dma_tx_slot.controller, H::dma_tx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, H::number, DmaSignal::tx>>);
    static_assert(dma_claim<DmaSlotId<H::dma_rx_slot.controller, H::dma_rx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, H::number, DmaSignal::rx>>);
    static_assert(dma_claim<DmaSlotId<C::dma_tx_slot.controller, C::dma_tx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, C::number, DmaSignal::tx>>);
    static_assert(dma_claim<DmaSlotId<C::dma_rx_slot.controller, C::dma_rx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, C::number, DmaSignal::rx>>);
    constexpr bool wide = sizeof(Elem) == 2u;
    constexpr DmaWidth w = wide ? DmaWidth::half : DmaWidth::byte;
    constexpr SpiDataSize bits = wide ? SpiDataSize::bits16 : SpiDataSize::bits8;
    constexpr uint16_t n = B::count;
    for (uint16_t i = 0; i < n; ++i) {
        B::host_out[i] = static_cast<Elem>(0x5AC3u + i * 0x0101u);
        B::client_out[i] = static_cast<Elem>(0x0F1Eu ^ (i * 0x0302u));
        B::host_in[i] = 0;
        B::client_in[i] = 0;
    }
    const DmaChannelConfig in_cfg{.direction = DmaDirection::peripheral_to_memory,
                                  .peripheral_width = w, .memory_width = w,
                                  .priority = DmaPriority::very_high};
    const DmaChannelConfig out_cfg{.direction = DmaDirection::memory_to_peripheral,
                                   .peripheral_width = w, .memory_width = w,
                                   .priority = DmaPriority::high};

    // The client: SPI3 framed by its NSS pad, both its requests on DMA2.
    C::bus_clock(true);
    C::reset();
    (void)C::remap(0);
    (void)C::configure({.role = SpiRole::client, .bits = bits, .nss = SpiNss::hardware_input});
    L::Sck3::input();
    L::Mosi3::input();
    L::Sel3::input(PinPull::up);
    L::Miso3::function();
    (void)ClientRx::load({.peripheral = C::data_address(), .memory = B::client_in, .count = n,
                          .config = in_cfg});
    (void)ClientTx::load({.peripheral = C::data_address(), .memory = B::client_out, .count = n,
                          .config = out_cfg});
    C::dma_requests(true, true);
    C::enable();

    // The host: SPI2, a GPIO select, the high-speed read where asked.
    H::bus_clock(true);
    H::reset();
    (void)H::configure({.role = SpiRole::host, .clock = rate, .bits = bits,
                        .nss = SpiNss::software});
    if (high_speed) {
        (void)H::high_speed_read(true);
    }
    L::Sel2::output(true);
    L::Sck2::function();
    L::Mosi2::function();
    L::Miso2::input();
    (void)HostRx::load({.peripheral = H::data_address(), .memory = B::host_in, .count = n,
                        .config = in_cfg});
    (void)HostTx::load({.peripheral = H::data_address(), .memory = B::host_out, .count = n,
                        .config = out_cfg});
    L::Sel2::clear();
    (void)delay_us(clock, 2);
    const uint32_t t0 = Ruler::now();
    H::enable();
    H::dma_requests(true, true);
    // On the tick, a poll turn of two loads, so the span ends a few cycles
    // behind the flag: 128 16-bit frames at /16 of PB1 are 0.46 ms.
    const bool done = wait_ticks<P>([] { return HostRx::flag(DmaFlag::complete); }, 5u);
    const uint32_t cycles = Ruler::now() - t0;
    (void)delay_us(clock, 5);
    L::Sel2::set();

    H::dma_requests(false, false);
    C::dma_requests(false, false);
    HostTx::stop();
    HostRx::stop();
    ClientTx::stop();
    ClientRx::stop();
    (void)H::high_speed_read(false);
    (void)H::disable();
    (void)C::disable();

    BlockResult res{done, cycles, 0, 0, 0, 0, {0, 0}, {0, 0}};
    judge_block<Elem>(res, B::host_out, B::host_in, B::client_out, B::client_in, n);
    L::all_released();
    return res;
}

/// SPI1 on its SECOND column as a POLLED host at `rate` over SPI2 as a
/// client both of whose requests a channel serves (DMA1's 4 and 5): frame
/// by frame, the gap between two frames the polled loop's, so what is
/// measured is the round trip INSIDE a frame at SPI1's own rate - 72 MHz of
/// SCK at /2 on its 144 MHz bus, the rate the high-speed read is for - and
/// not a client's reload. SPI3, whose default pads these are, stays gated
/// off; SPI1's column, clock and mode are put back before the return.
/// `mode2` adds HSRXEN2 on top of HSRXEN, for a die the probe found it on.
template <bool on>
BlockResult spi1_top_run(SpiClock rate, bool high_speed, bool mode2 = false) {
    using L = Link<on>;
    using B = BlockBuffers<on, uint8_t>;
    using H = typename L::S1;
    using C = typename L::S2;
    using ClientTx = DmaChannel<C::dma_tx_slot.controller, C::dma_tx_slot.channel>;
    using ClientRx = DmaChannel<C::dma_rx_slot.controller, C::dma_rx_slot.channel>;
    static_assert(dma_claim<DmaSlotId<C::dma_tx_slot.controller, C::dma_tx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, C::number, DmaSignal::tx>>);
    static_assert(dma_claim<DmaSlotId<C::dma_rx_slot.controller, C::dma_rx_slot.channel>,
                            DmaOwner<DmaPeriph::spi, C::number, DmaSignal::rx>>);
    constexpr uint16_t n = B::count;
    for (uint16_t i = 0; i < n; ++i) {
        B::host_out[i] = static_cast<uint8_t>(0x5Au + i * 0x0Bu);
        B::client_out[i] = static_cast<uint8_t>(0xC3u ^ (i * 0x07u));
        B::host_in[i] = 0;
        B::client_in[i] = 0;
    }
    const DmaChannelConfig in_cfg{.direction = DmaDirection::peripheral_to_memory,
                                  .peripheral_width = DmaWidth::byte,
                                  .memory_width = DmaWidth::byte,
                                  .priority = DmaPriority::very_high};
    const DmaChannelConfig out_cfg{.direction = DmaDirection::memory_to_peripheral,
                                   .peripheral_width = DmaWidth::byte,
                                   .memory_width = DmaWidth::byte,
                                   .priority = DmaPriority::high};

    // The client: SPI2 framed by its NSS pad, its first answer loaded by
    // the channel before the host's first clock.
    C::bus_clock(true);
    C::reset();
    (void)C::configure({.role = SpiRole::client, .nss = SpiNss::hardware_input});
    L::Sck2::input();
    L::Mosi2::input();
    L::Sel2::input(PinPull::up);
    L::Miso2::function();
    (void)ClientRx::load({.peripheral = C::data_address(), .memory = B::client_in, .count = n,
                          .config = in_cfg});
    (void)ClientTx::load({.peripheral = C::data_address(), .memory = B::client_out, .count = n,
                          .config = out_cfg});
    C::dma_requests(true, true);
    C::enable();

    // The host: SPI1 on code 1, a GPIO select on PA15, one frame at a time.
    H::bus_clock(true);
    H::reset();
    bool done = H::remap(1);
    (void)H::configure({.role = SpiRole::host, .clock = rate, .nss = SpiNss::software});
    if (high_speed) {
        done = H::high_speed_read(true) && done;
    }
    if (mode2) {
        done = H::high_speed_read2(true, SysClock::pclk2_hz) && done;
    }
    L::Sel3::output(true);
    L::Sck3::function();
    L::Mosi3::function();
    L::Miso3::input();
    L::Sel3::clear();
    (void)delay_us(clock, 2);
    H::enable();
    for (uint16_t i = 0; done && i < n; ++i) {
        H::data8(B::host_out[i]);
        // On the tick, a poll turn of two loads as the loop it replaces: the
        // gap between two frames stays the polled loop's. A frame at /8 is
        // under a microsecond; a tick or two is a frame that never came.
        if (!wait_ticks<P>([] { return H::rxne(); }, 1u)) {
            done = false;
        } else {
            B::host_in[i] = H::data8();
        }
    }
    (void)delay_us(clock, 5);
    L::Sel3::set();

    C::dma_requests(false, false);
    ClientTx::stop();
    ClientRx::stop();
    (void)H::high_speed_read(false);
    (void)H::disable();
    (void)C::disable();
    (void)H::remap(0);
    H::reset();
    H::bus_clock(false);

    BlockResult res{done, 0, 0, 0, 0, 0, {0, 0}, {0, 0}};
    judge_block<uint8_t>(res, B::host_out, B::host_in, B::client_out, B::client_in, n);
    L::all_released();
    return res;
}

/// One block's line: done or stalled, the core cycles where timed, and
/// each side's wrong frames with what kind of wrong they are.
template <bool on>
void print_block(const char* label, const BlockResult& r, bool timed) {
    print(serial, "    ", label, ": ", r.done ? "done" : "STALLED");
    if (timed) {
        print(serial, " in ", r.cycles, " cycles");
    }
    print(serial, ", host ", r.host_wrong, " wrong");
    if (r.host_wrong != 0u) {
        print(serial, " (", r.host_late, " one bit late; first ", hex(r.host_first[0]), " read ",
              hex(r.host_first[1]), ")");
    }
    print(serial, ", client ", r.client_wrong, " wrong");
    if (r.client_wrong != 0u) {
        print(serial, " (", r.client_shifted, " the previous frame; first ",
              hex(r.client_first[0]), " read ", hex(r.client_first[1]), ")");
    }
    print(serial, crlf);
}

template <bool on = has_spi3>
void th_high_speed_read() {
    if constexpr (on) {
        using L = Link<on>;
        L::all_released();
        // The verb's own rule first, with no wire: taken at /2, refused at
        // /4, the code read out of the register it stands in.
        L::S2::bus_clock(true);
        L::S2::reset();
        (void)L::S2::configure({.role = SpiRole::host, .clock = SpiClock::div2});
        const bool at2 = L::S2::high_speed_read(true);
        (void)L::S2::high_speed_read(false);
        (void)L::S2::configure({.role = SpiRole::host, .clock = SpiClock::div4});
        const bool at4 = L::S2::high_speed_read(true);
        L::S2::bus_clock(false);
        bench.verdict("the high-speed read is taken at BR /2 and refused at /4 - the one code "
                      "every lot of every class reads alike",
                      at2 && !at4);
        // HSRXEN2 is a lot's bit and wants a bus of 120 MHz or more, which
        // only SPI1's reaches: the die's answer to the probe, no wire.
        L::S1::bus_clock(true);
        L::S1::reset();
        (void)L::S1::configure({.role = SpiRole::host, .clock = SpiClock::div2});
        const bool mode2 = L::S1::high_speed_read2(true, SysClock::pclk2_hz);
        (void)L::S1::high_speed_read(false);
        L::S1::reset();
        L::S1::bus_clock(false);
        print(serial, "  HSRXEN2 on SPI1, its bus at ", SysClock::pclk2_hz / 1'000'000u, " MHz: ",
              mode2 ? "KEPT - this die's lot has the second high-speed mode"
                    : "not kept - this die's lot has no HSRXEN2",
              crlf);
        // Printed, not judged: 20.4.10 gives HSRXEN2 to some lots of this
        // class, and no register says which.
        if (!L::wired()) {
            bench.skip("the high-speed read's effect wants the four wires between SPI2 and SPI3");
            return;
        }
        const uint32_t pclk1 = SysClock::pclk1_hz;
        const BlockResult base = block_run<on, uint8_t>(SpiClock::div4, false);
        const BlockResult plain = block_run<on, uint8_t>(SpiClock::div2, false);
        const BlockResult fast = block_run<on, uint8_t>(SpiClock::div2, true);
        print(serial, "  256 bytes each way, SPI2 host over SPI3 client, every frame a "
                      "channel's; SCK ", pclk1 / 4u / 1000u, " kHz at /4 and ",
              pclk1 / 2u / 1000u, " kHz at /2:", crlf);
        print_block<on>("/4", base, true);
        print_block<on>("/2 without HSRXEN", plain, true);
        print_block<on>("/2 with HSRXEN", fast, true);
        // The block's time against its wire at the rate asked - PB1 over
        // the division, 256 frames - the channels' start inside it.
        const uint32_t pm4 = block_permille(base.cycles, 256, 8, 4);
        const uint32_t pm2 = block_permille(fast.cycles, 256, 8, 2);
        print(serial, "  in thousandths of the wire at the rate asked: /4 ", pm4,
              ", /2 with HSRXEN ", pm2, crlf);
        bench.verdict("and neither block is shorter than its wire: 256 frames at /4 and at /2 "
                      "take at least their SCK periods at PB1 over the division on the core's "
                      "counter (the excess, the block's fixed path, printed above)",
                      block_not_early(pm4) && block_not_early(pm2));
        bench.verdict("at BR /4 the wires carry the block exactly both ways - the baseline the /2 "
                      "runs are read against",
                      base.done && base.host_wrong == 0u && base.client_wrong == 0u);
        bench.verdict("at /2 - 36 MHz of SCK over the wires - the block with HSRXEN is exact both "
                      "ways; the run without it is printed beside it, its wrong frames sorted by "
                      "kind (a frame read one bit late is a sample taken before the answer's "
                      "edge)",
                      plain.done && fast.done && fast.host_wrong == 0u && fast.client_wrong == 0u);

        // SPI2's /2 is 36 MHz of SCK - PB1 runs at 72 - a rate a strap
        // already carries clean on the CH32V203; the mode is for SPI1's /2,
        // 72 MHz, reached here through SPI1's second column, whose four pads
        // are SPI3's default ones and so ride the same wires to SPI2.
        const uint32_t pclk2 = SysClock::pclk2_hz;
        const BlockResult top_base = spi1_top_run<on>(SpiClock::div8, false);
        const BlockResult top_plain = spi1_top_run<on>(SpiClock::div2, false);
        const BlockResult top_fast = spi1_top_run<on>(SpiClock::div2, true);
        print(serial, "  256 bytes, SPI1 on PA15/PB3/PB4/PB5 polled over SPI2's client; SCK ",
              pclk2 / 8u / 1000u, " kHz at /8 and ", pclk2 / 2u / 1000u, " kHz at /2:", crlf);
        print_block<on>("/8", top_base, false);
        print_block<on>("/2 without HSRXEN", top_plain, false);
        print_block<on>("/2 with HSRXEN", top_fast, false);
        if (mode2) {
            const BlockResult top_two = spi1_top_run<on>(SpiClock::div2, true, true);
            print_block<on>("/2 with HSRXEN and HSRXEN2", top_two, false);
        }
        bench.verdict("SPI1 on its second column carries the block exactly both ways at /8 over "
                      "SPI3's pads - the path the /2 runs are read against",
                      top_base.done && top_base.host_wrong == 0u && top_base.client_wrong == 0u);
        // At 72 MHz of SCK the far end is SPI2 on a 72 MHz bus, taking a
        // clock at its own bus rate: what IT received is printed beside
        // what the host read, and neither count is judged - a far end that
        // does not keep up says nothing about the host's read mode.
        bench.verdict("at SPI1's /2 - 72 MHz of SCK - both runs complete, frame by frame, and "
                      "their counts are printed and not judged: the client's own count says "
                      "whether the far end kept up with a clock at its bus rate",
                      top_plain.done && top_fast.done);
        L::all_released();
    }
}

template <bool on = has_spi3>
void ti_wide_frames() {
    if constexpr (on) {
        using L = Link<on>;
        L::all_released();
        if (!L::wired()) {
            bench.skip("the 16-bit block wants the four wires between SPI2 and SPI3");
            return;
        }
        // Five rows: /2 without the high-speed read and with it, then /4,
        // /8 and /16. Each moves the same 256 bytes twice - as 128
        // half-word frames and as 256 byte frames - so the cost per frame
        // and per byte are read against each other at one SCK.
        struct Row {
            SpiClock rate;
            uint8_t divisor;
            bool high_speed;
            const char* name;
        };
        const Row rows[5] = {{SpiClock::div2, 2, false, "/2 without HSRXEN"},
                             {SpiClock::div2, 2, true, "/2 with HSRXEN"},
                             {SpiClock::div4, 4, false, "/4"},
                             {SpiClock::div8, 8, false, "/8"},
                             {SpiClock::div16, 16, false, "/16"}};
        constexpr uint32_t halves = BlockBuffers<on, uint16_t>::count;
        constexpr uint32_t bytes = BlockBuffers<on, uint8_t>::count;
        bool exact = true;
        bool timed = true;
        for (const Row& row : rows) {
            const BlockResult wide = block_run<on, uint16_t>(row.rate, row.high_speed);
            const BlockResult narrow = block_run<on, uint8_t>(row.rate, row.high_speed);
            const uint32_t wire = 16u * row.divisor * (SysClock::hz / SysClock::pclk1_hz);
            // Tenths of a core cycle: the cost per frame is the wire's
            // plus whatever the engines add, and a tenth shows it.
            const uint32_t per_frame = (wide.cycles * 10u) / halves;
            const uint32_t per_byte_wide = (wide.cycles * 10u) / (2u * halves);
            const uint32_t per_byte_narrow = (narrow.cycles * 10u) / bytes;
            print(serial, "  ", row.name, ": a 16-bit frame ", per_frame / 10u, ".",
                  per_frame % 10u, " core cycles against the wire's ", wire, "; a byte ",
                  per_byte_wide / 10u, ".", per_byte_wide % 10u, " in 16-bit frames and ",
                  per_byte_narrow / 10u, ".", per_byte_narrow % 10u, " in 8-bit ones", crlf);
            print_block<on>("128 half-words", wide, true);
            print_block<on>("256 bytes", narrow, true);
            const bool judged = row.divisor != 2u || row.high_speed;
            if (judged && !(wide.done && wide.host_wrong == 0u && wide.client_wrong == 0u &&
                            narrow.done && narrow.host_wrong == 0u && narrow.client_wrong == 0u)) {
                exact = false;
            }
            const uint32_t pm_wide = block_permille(wide.cycles, halves, 16, row.divisor);
            const uint32_t pm_narrow = block_permille(narrow.cycles, bytes, 8, row.divisor);
            print(serial, "    in thousandths of the wire at the rate asked: ", pm_wide,
                  " in 16-bit frames, ", pm_narrow, " in 8-bit ones", crlf);
            if (!block_not_early(pm_wide) || !block_not_early(pm_narrow)) {
                timed = false;
            }
        }
        bench.verdict("half-words through all four channels - DMA1's for SPI2, DMA2's for SPI3, "
                      "every one moving 16-bit items into 16-bit frames - and the same bytes as "
                      "8-bit frames cross exactly both ways at /4, /8 and /16 and at /2 with the "
                      "high-speed read; the costs are printed as measured, the row without the "
                      "mode beside them",
                      exact);
        bench.verdict("and no row is shorter than its wire: both widths' blocks take at least "
                      "their SCK periods at PB1 over the division on the core's counter (the "
                      "excess, each block's fixed path, printed above)",
                      timed);
        L::all_released();
    }
}

/// The CH32V303's letters, registered where the part has SPI3.
template <bool on = has_spi3>
void register_spi3_letters() {
    if constexpr (on) {
        bench.letter('h', "the high-speed read: /2 with and without HSRXEN, /4 as the baseline",
                     th_high_speed_read<>);
        bench.letter('i', "16-bit frames through the four DMA channels", ti_wide_frames<>);
    }
}

// ===========================================================================
// The pair: d, j, k, l, m - the second set, against the far board's spi_peer
// ===========================================================================
//
// THE OTHER END IS THE DESK PARTNER running `spi_peer` (the CH32V303 for a
// CH32V203 DUT, the CH32V203 for a CH32V303 DUT), commanded IN BAND over
// the bus under test through avrxt/src/apps/spi_link.hpp. Every letter here
// FAILS loudly when the peer does not answer: it is in the second set, which
// `z` never runs.
//
// THE BOUNDS, derived from the two datasheets' SPI tables (the CH32V203's
// table 4-25, the CH32V303's table 4-27) and the two ends' loops:
//  - THE CLIENT HEARS from /4 down: the host's MOSI is valid 5 ns after its
//    edge (tV(MO)) and the client wants 5 ns of setup (tSU(SI)), 10 ns
//    inside the 13.9 ns half period even of /2 = 36 MHz, the client's own
//    ceiling in both tables - but the same tables let SCK rise and fall in
//    20 ns into 30 pF (tr(SCK), tf(SCK)), so a half period holds a whole
//    edge from 25 MHz down: /4 = 18 MHz is judged, /2 printed. The far
//    client's report is judged there wherever its serve keeps up (below).
//  - THE HOST READS BACK where the half period holds the client's answer:
//    the client's MISO is valid 25 ns after its edge (tV(SO)) and the host
//    wants 5 ns (tSU(MI)), 30 ns - inside the 55.6 ns half period of /8 =
//    9 MHz, outside the 27.8 ns of /4 = 18 MHz and the 13.9 ns of /2. So
//    this end's read-back is judged from /8 down; /4, /2 and /2 with
//    HSRXEN (20.4.10's late sampling, whose delay the chapter does not
//    state) are printed.
//  - THE FAR CLIENT'S SERVES: its DMA engines take a beat in some six
//    cycles (docs/ch32vx03/dma.md), two a frame, against the 64 core cycles
//    of an 8-bit frame at /4 - every judged code, its core leaving the bus
//    to them inside the window (spi_peer's header); its POLLED RUN is fifteen
//    instructions a frame with four APB accesses in the release listing
//    (docs/ch32vx03/spi.md), at most 46 cycles counted at two cycles an
//    instruction and six an access, plus the close's second read when the
//    select glitches (64 empty turns and a pad load, about 70 cycles), and a
//    frame must hold two such turns (a look that misses its flag is a whole
//    turn late): 232 cycles - an 8-bit frame from /16 (256), a 16-bit one
//    from /8 (256). Above that the run's rung is printed.

using spilink::Op;

/// The command channel's SCK: /256 of PB1 = 281.25 kHz, a character every
/// 28 us - an order of magnitude more than the peer's polled command
/// listener needs to turn one around.
constexpr SpiClock link_clock = SpiClock::div256;

uint8_t frame_buf[spilink::max_payload + 8];
uint8_t answer_buf[spilink::answer_bytes];
uint8_t raw_seen[16];
uint8_t raw_n = 0;
spilink::Decoder dec;
bool link_quiet = false;

volatile bool pair_dma_live = false;
volatile bool pair_err_live = false;
volatile uint32_t pair_err_entries = 0;
volatile uint32_t pair_err_flags = 0;

/// The hold around each select window: the engine releases the select
/// about a microsecond after the last edge, and a client whose
/// transaction the select edge frames loses a character it has not
/// fetched yet - so the protocol owns the chip select for these windows
/// (the Request carries a null PinRef) and pays 30 us on each side.
void link_hold() { (void)delay_us(clock, 30); }

/// R6, ONE COLUMN PER INSTANCE AT A TIME: on the CH32V303 the pair's SPI3
/// column 1 shares its remap field with column 0, whose pads carry the
/// evaluation board's jumpers to SPI2 - and are SPI1's second column too.
/// Every pair letter starts with both instances reset and those pads
/// floating; the host's init() then writes code 1.
template <bool on = (pair_spi == 3u)>
void pair_pads_alone() {
    if constexpr (on) {
        Link<on>::all_released();
    }
}

/// Letter o's clock round in force: the HCLK a DynamicClock switch left and the
/// ceiling that letter declares, 0 outside it. The command path initializes the
/// pair's host with the suite's static Clock type, whose arithmetic is 144 MHz's;
/// inside the round that would leave the host computing for a rate not in force
/// (the bus, the ceiling, the select's setup rate), so the path then commits the
/// rate in force behind the init() - the sequence a DynamicClock's own switch
/// runs.
uint32_t pair_rate_hz = 0;
uint32_t pair_ceiling_hz = 0;

bool link_command_mode() {
    pair_dma_live = false;
    const bool ok = PairHost::init(clock, pair_ceiling_hz);
    if (pair_rate_hz != 0u) {
        PairHost::commit(pair_rate_hz);
    }
    PairNss::output(true);
    dec.reset();
    return ok;
}

/// One protocol window: prime, select, hold, the transaction, hold,
/// deselect. THE MODE IS PRIMED BEFORE THE SELECT FALLS - a CPOL flip
/// inside an open window is one extra edge and the selected client
/// counts it into the frame.
bool link_xfer(const uint8_t* tx, uint8_t* rx, uint16_t n, SpiClock rate = link_clock,
               SpiMode mode = SpiMode::mode0) {
    if (n == 0) {
        return true;
    }
    PairHost::prime(mode, rate);
    PairNss::clear();
    link_hold();
    PairHost::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = n;
    r.clock = rate;
    r.mode = mode;
    r.bits = SpiDataSize::bits8;
    r.engine = SpiEngine::polled;
    const bool done = PairHost::start(r);
    link_hold();
    PairNss::set();
    return done;
}

void send_frame(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    spilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame_buf) {
                frame_buf[n++] = b;
            }
        },
        op, p, len);
    (void)link_xfer(frame_buf, nullptr, n);
}

/// One answer window: `answer_bytes` dummies in a single transaction (a
/// null out buffer: the engine's own 0xFF, which is no frame's magic),
/// then the decoder walks what came back.
bool recv_frame(spilink::Frame& out) {
    dec.reset();
    raw_n = 0;
    for (uint16_t i = 0; i < spilink::answer_bytes; ++i) {
        answer_buf[i] = 0xEE;
    }
    (void)link_xfer(nullptr, answer_buf, spilink::answer_bytes);
    for (uint16_t i = 0; i < spilink::answer_bytes; ++i) {
        if (raw_n < 16) {
            raw_seen[raw_n++] = answer_buf[i];
        }
        if (dec.feed(answer_buf[i]) == spilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

void settle() { settle_ms(spilink::settle_ms); }

bool command_once(Op op, const uint8_t* p, uint8_t len) {
    send_frame(op, p, len);
    settle();
    spilink::Frame f;
    if (!recv_frame(f)) {
        return false;
    }
    return f.op == Op::ack && f.len == 2 && f.data[0] == spilink::byte_of(op);
}

const uint8_t no_payload[1] = {0};

/// Three attempts, each separated by longer than the peer's own answer
/// window bound, so a peer that was serving into nothing is certainly
/// dark again before the retry - the protocol's own recovery guarantee.
bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    uint8_t first_n = 0;
    uint8_t first_seen[16];
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len)) {
            return true;
        }
        if (k == 0) {
            first_n = raw_n;
            for (uint8_t i = 0; i < raw_n; ++i) {
                first_seen[i] = raw_seen[i];
            }
        }
        (void)link_command_mode();
        settle_ms(400);
    }
    if (link_quiet) {
        return false;
    }
    print(serial, "    LINK FAILURE op ", hex(spilink::byte_of(op)), ": the first answer window carried");
    if (first_n == 0) {
        print(serial, " nothing");
    }
    for (uint8_t i = 0; i < first_n; ++i) {
        print(serial, " ", hex(first_seen[i]));
    }
    print(serial, crlf,
          "      the far board must be running `spi_peer`; its console '0' forces the dark client back.", crlf);
    (void)link_command_mode();
    return false;
}

bool query(Op op, spilink::Frame& data) {
    if (!command(op)) {
        return false;
    }
    settle();
    return recv_frame(data);
}

bool peer_ident(spilink::Ident& d) {
    spilink::Frame f;
    if (!query(Op::ident, f) || f.op != Op::ident_data || f.len != spilink::ident_size) {
        return false;
    }
    d = spilink::get_ident(f.data);
    return true;
}

bool peer_report(spilink::Report& r) {
    (void)link_command_mode();
    for (uint8_t k = 0; k < 4; ++k) {
        spilink::Frame f;
        if (query(Op::report, f) && f.op == Op::report_data && f.len == spilink::report_size) {
            r = spilink::get_report(f.data);
            return true;
        }
        settle_ms(60);
    }
    return false;
}

bool peer_act(Op op, const spilink::Params& a) {
    uint8_t p[spilink::params_size];
    spilink::put_params(p, a);
    if (!command(op, p, spilink::params_size)) {
        return false;
    }
    settle();
    return true;
}

/// The second set's peer proof (util/testbench.hpp, "The peer proved
/// first"): the pair's pads alone, then a ping spi_peer alone acknowledges
/// with an ack frame (no echo, loop-back, floating MISO or dark board
/// produces one). Quiet; no verdict; a silent peer leaves the pads
/// released, as need_peer() does.
bool pair_answers() {
    pair_pads_alone();
    PairHost::pad_speed(pair_pad_class);
    PairDma::pad_speed(pair_pad_class);
    link_quiet = true;
    (void)link_command_mode();
    bool up = false;
    for (uint8_t k = 0; k < 3 && !up; ++k) {
        up = command(Op::ping);
    }
    link_quiet = false;
    if (!up) {
        PairHost::release();
        PairNss::release();
    }
    return up;
}

/// The wire the peer proof names.
constexpr char peer_wire[] = "the pair's SPI wires (spi_peer's ping)";

/// Every two-board letter asks first, wherever it runs (by name, or under
/// the second key after the bench's own proof): the peer proof again, and
/// a peer that does not answer is a failing verdict - "no peer answered on
/// <wire>" (util/testbench.hpp's peer()) - never a skip.
bool need_peer() { return bench.peer(pair_answers, peer_wire, false); }

/// Every pair letter ends with its pads floating and its instance off.
void pair_done() {
    pair_dma_live = false;
    PairHost::release();
    PairNss::release();
    pair_pads_alone();
}

// ---- one exchange, commanded and then clocked ------------------------------

// ---- letter q's handler, armed around one polled window ----------------------

/// TIM3's update, HCLK at prescaler 0: its vector holds the core for
/// hog_cycles every hog_period while a window of letter q runs (the section's
/// arithmetic at the letter). Its DMA requests stay off.
using HogTim = Tim<3>;
static_assert(HogTim::clock_hz(SysClock{}) == SysClock::hz, "TIM3 counts HCLK at this clock");
constexpr uint32_t hog_period = 720;   ///< 5 us at 144 MHz
constexpr uint32_t hog_cycles = 300;
volatile bool hog_armed = false;       ///< letter q arms it; every other letter leaves the timer alone
volatile uint32_t hog_count = 0;
bool hog_overrun = false;              ///< OVR read right after the window

/// The timer on for the window alone, so the command channel around it is
/// not what it lands in; OVR read where the window ends, this end's direct
/// witness that no frame was lost.
void hog_window(bool open) {
    if (hog_armed) {
        HogTim::enable(open);
        if (!open) {
            hog_overrun = PairS::overrun();
        }
    }
}

/// How this end clocks the exchange: the polled request, or the DMA engines
/// (a request naming SpiEngine::dma on the engined host).
enum class Shape : uint8_t { polled, engines };

const char* shape_name(Shape s) { return s == Shape::polled ? "polled" : "engines"; }

/// Letter r's failures before a window, each on the pair's engined host with
/// the select high, the far client armed and not selected.
enum class Failure : uint8_t { none, stall, stall_command, fault_late, fault_tx_first, fault_rx_first };

/// What a failure answered, read by letter r after the window it preceded.
struct FailureSeen {
    uint8_t status = no_answer;   ///< the status the failed request ended on
    bool ended = false;           ///< the way the request ended was the expected one
    bool clean = false;           ///< a stall: the block a host again on start()'s return
    bool second_ok = false;       ///< queued: the replies were in order, the second spi_ok
};
FailureSeen failure_seen{};

struct Exchange {
    spilink::Cfg cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_buffer_wait};
    SpiMode host_mode = SpiMode::mode0;
    bool host_lsb = false;
    SpiClock rate = SpiClock::div64;
    uint16_t count = 32;   ///< frames
    uint8_t seed_a = 0x13;
    uint8_t seed_b = 0x57;
    uint8_t pattern = spilink::pattern_prbs;
    uint8_t flags = 0;
    uint8_t spare = 0;
    uint16_t ms = 400;
    Shape shape = Shape::polled;
    bool read = true;        ///< this end reads back (an in buffer)
    bool high_speed = false; ///< HSRXEN under /2
    Failure failure = Failure::none;   ///< letter r's, staged before the window
    bool queued = false;     ///< letter r's: behind the failure through the arbiter
    uint8_t command = 0;     ///< letter t's: the first frames as a command phase, on the engined host
    bool command_alone = false;   ///< letter t's: every frame a command phase, no data phase
    bool refused_first = false;   ///< letter t's: a request the engines refuse, inside the window
};

/// What the engined shape's start() answered, and what a refused request inside
/// the window did: letter t's.
bool exchange_went = false;
uint8_t exchange_refusal = no_answer;
bool exchange_refusal_sync = false;

struct Outcome {
    bool ran = false;        ///< the peer acked the action and the transaction finished
    bool reported = false;
    uint8_t status = 0;
    uint32_t cycles = 0;     ///< start() to the transaction's end, core cycles
    uint16_t mism = 0;       ///< this end's read-back, bytes wrong
    uint8_t idx = 0xFF;
    uint8_t got = 0;
    uint8_t exp = 0;
    spilink::Report r{};
};

constexpr uint16_t max_exchange = 64;   ///< frames; twice the bytes for 16-bit ones
alignas(4) uint8_t xtx[2u * max_exchange];
alignas(4) uint8_t xrx[2u * max_exchange];

bool wide_of(const Exchange& e) { return (e.spare & spilink::spare_wide) != 0u; }

uint8_t fault_sink[fault_block_frames];   ///< what a faulted block reads, never compared

FaultKind fault_kind_of(Failure f) {
    return f == Failure::fault_late ? FaultKind::late : f == Failure::fault_tx_first ? FaultKind::tx_first : FaultKind::rx_first;
}

/// The failed request of letter r, no select: on the pair's engined host, the
/// word primed. A stall: a polled write of four frames with the enable down, or
/// a command phase in the loop before a data block on the engines. A fault: 64
/// frames on the engines.
PairDma::Request failed_request(const Exchange& e, SpiDataSize bits) {
    PairDma::Request r{};
    r.cs = {};
    r.clock = e.rate;
    r.mode = e.host_mode;
    r.bits = bits;
    if (e.failure == Failure::stall) {
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
        r.len = 4;
        r.engine = SpiEngine::polled;
    } else if (e.failure == Failure::stall_command) {
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
        r.cmd_len = 1;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
        r.len = 32;
        r.engine = SpiEngine::dma;
    } else {
        const FaultKind k = fault_kind_of(e.failure);
        r.tx = lend<Lease::reply>(fault_out(k, static_cast<const uint8_t*>(xtx)));
        r.rx = lend<Lease::reply>(fault_in(k, fault_sink));
        r.len = fault_block_frames;
        r.engine = SpiEngine::dma;
    }
    return r;
}

/// THE WORD THE BLOCK HOLDS for a request's settings on the pair's host, SPE up.
uint16_t pair_word(SpiMode m, SpiClock rate, SpiDataSize bits) {
    return static_cast<uint16_t>(spi_ctlr1_of(SpiConfig{.mode = m, .clock = rate, .bits = bits}) | spi_spe);
}

/// The failure, ended and read, with nothing called after it. A block's bound:
/// 64 frames of 16 bits at /64 of PB1 are 2048 cycles each, 0.91 ms at 144 MHz,
/// a tick and the vector beside them: 5 ms.
void stage_failure(const Exchange& e, SpiDataSize bits) {
    const bool stalls = e.failure == Failure::stall || e.failure == Failure::stall_command;
    if (stalls) {
        take_enable_down<PairS>();
    }
    const PairDma::Request r = failed_request(e, bits);
    host_done = false;
    const bool sync = PairDma::start(r);
    if (stalls) {
        failure_seen.ended = sync;
        failure_seen.clean = PairS::regs().CTLR1 == pair_word(e.host_mode, e.rate, bits) &&
                             PairS::status() == spi_txe;
    } else {
        failure_seen.ended = !sync && done_within_ms(5);
        failure_seen.clean = true;
    }
    failure_seen.status = PairDma::status();
}

uint8_t clock_queued(const Exchange& e, uint16_t n, uint32_t& cycles);

/// Letter r's window on the engined host: the failure first with nothing on the
/// select, then the select framed by this end as every exchange is, and the
/// next request - no init, no prime, no recover() between them.
uint8_t clock_after_failure(const Exchange& e, uint16_t n, uint32_t& cycles) {
    if (e.queued) {
        return clock_queued(e, n, cycles);
    }
    const SpiDataSize bits = wide_of(e) ? SpiDataSize::bits16 : SpiDataSize::bits8;
    pair_dma_live = true;
    (void)PairDma::init(clock);
    PairNss::output(true);
    PairDma::prime(e.host_mode, e.rate, bits);
    stage_failure(e, bits);
    // A caller framing the select itself primes before it falls, here as in
    // every exchange: what a fault left owing is paid with the select high.
    PairDma::prime(e.host_mode, e.rate, bits);
    PairNss::clear();
    link_hold();
    PairDma::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
    r.rx = lend<Lease::reply>(e.read ? xrx : nullptr);
    r.len = n;
    r.clock = e.rate;
    r.mode = e.host_mode;
    r.bits = bits;
    r.engine = e.shape == Shape::polled ? SpiEngine::polled : SpiEngine::dma;
    host_done = false;
    const uint32_t t0 = Ruler::now();
    uint8_t st = no_answer;
    if (const BusStart answer = bus_start<PairDma>(r); answer.ended) {
        st = answer.status;
    } else if (done_within_ms(50)) {
        st = PairDma::status();
    }
    cycles = Ruler::now() - t0;
    link_hold();
    PairNss::set();
    PairDma::release();
    pair_dma_live = false;
    return st;
}

/// The transaction itself on the shape asked, the select framed by this
/// end, the time from start() to its end on the core's counter.
uint8_t clock_out(const Exchange& e, uint16_t n, uint32_t& cycles) {
    if (e.failure != Failure::none) {
        return clock_after_failure(e, n, cycles);
    }
    const SpiDataSize bits = wide_of(e) ? SpiDataSize::bits16 : SpiDataSize::bits8;
    uint8_t st = no_answer;
    if (e.shape == Shape::engines) {
        pair_dma_live = true;
        (void)PairDma::init(clock);
        PairNss::output(true);
        (void)PairDma::bit_order(e.host_lsb);
        PairDma::prime(e.host_mode, e.rate, bits);
        if (e.high_speed) {
            (void)PairS::high_speed_read(true);
        }
        PairNss::clear();
        link_hold();
        if (e.refused_first) {
            // Inside the window, the far client armed and selected: 16-bit frames
            // from an odd address, at another mode and rate. A frame it clocked,
            // or a word it wrote, would show in the far client's count.
            PairDma::Request no{};
            no.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx) + 1);
            no.len = 8;
            no.clock = SpiClock::div128;
            no.mode = e.host_mode == SpiMode::mode3 ? SpiMode::mode0 : SpiMode::mode3;
            no.bits = SpiDataSize::bits16;
            no.engine = SpiEngine::dma;
            exchange_refusal_sync = PairDma::start(no);
            exchange_refusal = PairDma::status();
        }
        const uint16_t head = e.command_alone ? n : e.command;
        const uint16_t head_bytes = wide_of(e) ? static_cast<uint16_t>(2u * head) : head;
        PairDma::Request r{};
        r.cs = {};
        r.cmd = lend<Lease::reply>(head != 0u ? static_cast<const uint8_t*>(xtx) : nullptr);
        r.cmd_len = static_cast<uint8_t>(head);
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx) + head_bytes);
        r.rx = lend<Lease::reply>(e.read ? xrx + head_bytes : nullptr);
        r.len = static_cast<uint16_t>(n - head);
        r.clock = e.rate;
        r.mode = e.host_mode;
        r.bits = bits;
        r.engine = SpiEngine::dma;
        host_done = false;
        const uint32_t t0 = Ruler::now();
        const bool sync = PairDma::start(r);
        exchange_went = !sync;
        if (sync) {
            cycles = Ruler::now() - t0;
            st = PairDma::status();
        } else {
            // 64 16-bit frames at /256 of PB1 are 3.6 ms: 50 ms is ample.
            const bool ended = done_within_ms(50);
            cycles = Ruler::now() - t0;
            st = ended ? PairDma::status() : no_answer;
            if (!host_done) {
                (void)PairDma::recover();
            }
        }
        link_hold();
        PairNss::set();
        (void)PairS::high_speed_read(false);
        PairDma::release();
        pair_dma_live = false;
        return st;
    }
    (void)PairHost::bit_order(e.host_lsb);
    PairHost::prime(e.host_mode, e.rate, bits);
    if (e.high_speed) {
        (void)PairS::high_speed_read(true);
    }
    PairNss::clear();
    link_hold();
    PairHost::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
    r.rx = lend<Lease::reply>(e.read ? xrx : nullptr);
    r.len = n;
    r.clock = e.rate;
    r.mode = e.host_mode;
    r.bits = bits;
    r.engine = SpiEngine::polled;
    hog_window(true);
    const uint32_t t0 = Ruler::now();
    (void)PairHost::start(r);
    cycles = Ruler::now() - t0;
    hog_window(false);
    st = PairHost::status();
    link_hold();
    PairNss::set();
    (void)PairS::high_speed_read(false);
    (void)PairHost::bit_order(false);
    return st;
}

/// Command the exchange, clock it, read the peer's report, judge this end's
/// read-back against the far stream in spi_link.hpp's first row (a
/// preloaded client: rx[i] = P_B(i)).
Outcome run_exchange(const Exchange& e) {
    Outcome o{};
    const bool wide = wide_of(e);
    spilink::Params a{};
    a.cfg = e.cfg;
    a.count = e.count;
    a.ms = e.ms;
    a.seed_a = e.seed_a;
    a.seed_b = e.seed_b;
    a.pattern = e.pattern;
    a.flags = e.flags;
    a.spare = e.spare;
    // A bit-order mismatch is not a shrug: told about it, each end checks
    // the EXACT bit-reverse of what the other sent.
    if (e.host_lsb != (e.cfg.dord != 0)) {
        a.flags |= spilink::flag_expect_reversed;
    }
    if (!peer_act(Op::exchange, a)) {
        return o;
    }
    const uint16_t n = e.count < max_exchange ? e.count : max_exchange;
    const uint16_t bytes = static_cast<uint16_t>(wide ? 2u * n : n);
    {
        spilink::Stream out(e.pattern, e.seed_a);
        for (uint16_t i = 0; i < sizeof xtx; ++i) {
            xtx[i] = 0;
            xrx[i] = 0xEE;
        }
        for (uint16_t i = 0; i < bytes; ++i) {
            xtx[i] = out.next();
        }
    }
    settle();
    o.status = clock_out(e, n, o.cycles);
    o.ran = o.status == spi_ok;
    (void)link_command_mode();
    o.reported = peer_report(o.r);
    const bool reversed = e.host_lsb != (e.cfg.dord != 0);
    if (e.read) {
        // A command phase's frames are not read: its answers go nowhere.
        for (uint16_t i = wide ? static_cast<uint16_t>(2u * e.command) : e.command; i < bytes; ++i) {
            const uint8_t want = spilink::wide_byte(e.pattern, e.seed_b, i, wide, reversed);
            if (xrx[i] != want) {
                if (o.mism == 0u) {
                    o.idx = static_cast<uint8_t>(i);
                    o.got = xrx[i];
                    o.exp = want;
                }
                ++o.mism;
            }
        }
    }
    return o;
}

/// The far client heard every frame exact.
bool heard(const Exchange& e, const Outcome& o) {
    return o.ran && o.reported && o.r.count == e.count && o.r.mism == 0u &&
           (o.r.flags & spilink::report_ran) != 0u;
}
/// ... and this end read the far stream back exact.
bool exact(const Exchange& e, const Outcome& o) { return heard(e, o) && (!e.read || o.mism == 0u); }

void dump(const Outcome& o) {
    print(serial, "      read:");
    for (uint8_t i = 0; i < 16u; ++i) {
        print(serial, " ", hex(xrx[i]));
    }
    print(serial, crlf, "      sent:");
    for (uint8_t i = 0; i < 16u; ++i) {
        print(serial, " ", hex(xtx[i]));
    }
    print(serial, crlf);
    print(serial, "      status ", o.status, ", here mism=", o.mism, " (first idx ", o.idx, " got ", hex(o.got),
          " exp ", hex(o.exp), "), the far client count=", o.r.count, " mism=", o.r.mism, " (idx ", o.r.idx,
          " got ", hex(o.r.got), " exp ", hex(o.r.exp), ") flags=", hex(o.r.flags), " aux=", hex(o.r.aux0), " ",
          o.r.aux1, " ", hex(o.r.aux2), crlf);
}

/// The wire's time for `frames` frames of `bits` at the code, in core
/// cycles: PB1's share of HCLK is two at 144 MHz.
uint32_t wire_cycles(SpiClock rate, uint16_t frames, uint8_t bits) {
    return static_cast<uint32_t>(static_cast<uint64_t>(frames) * bits * spi_division(rate) * SysClock::hz /
                                 SysClock::pclk1_hz);
}

/// Where the far client's hearing is judged (the section's bounds): from /4.
bool heard_judged(SpiClock rate) { return static_cast<uint8_t>(rate) >= static_cast<uint8_t>(SpiClock::div4); }
/// Where the host's read-back is judged (the section's bounds): from /8.
bool read_judged(SpiClock rate) { return static_cast<uint8_t>(rate) >= static_cast<uint8_t>(SpiClock::div8); }
/// Where the far client's POLLED run is judged: an 8-bit frame from /16, a
/// 16-bit one from /8.
bool run_judged(SpiClock rate, bool wide) {
    return static_cast<uint8_t>(rate) >= static_cast<uint8_t>(wide ? SpiClock::div8 : SpiClock::div16);
}

// ===========================================================================
// d - the peer: the command channel, the matrix, the dummy, the loss, the select
// ===========================================================================

void td_peer() {
    if (!need_peer()) {
        return;
    }
    print(serial, "  the peer answers a ping over the pair's four wires", crlf);

    spilink::Ident d{};
    const bool got = peer_ident(d);
    char label[9] = {};
    for (uint8_t i = 0; i < 8; ++i) {
        label[i] = d.label[i];
    }
    if (got) {
        print(serial, "  peer: label '", label, "' xtal=", d.xtal, " sanity=", hex(d.sanity), " fw=", hex(d.version),
              crlf);
    }
    bench.verdict("ident comes back and it IS spi_peer of this stratum (the sanity byte, kind 0x05), on its "
                  "crystal - the far part of the desk pair",
                  got && d.sanity == spilink::ident_sanity && spilink::peer_kind(d.version) == spilink::peer_ch32vx03 &&
                      d.xtal == 1u && d.label[0] == 'V');

    uint8_t pings = 0;
    for (uint8_t i = 0; i < 10; ++i) {
        if (command(Op::ping)) {
            ++pings;
        }
    }
    print(serial, "  ", pings, " of 10 pings answered at ", PairHost::sck_hz(link_clock) / 1000u,
          " kHz SCK, one frame per chip-select window", crlf);
    bench.verdict("the command channel is steady over ten frames", pings == 10u);

    // ---- the four modes and both bit orders, at each of this end's pad classes ----
    //
    // A data line's edge coupled into the clock is one sampling edge too
    // many on a bus of loose wires, so the matrix is a measurement of the
    // PADS as much as of the block: it is walked at each slew class of this
    // end's SCK and MOSI, and judged at the class every pair letter runs at
    // (pair_pad_class, its reason beside it). THE BOUND IS ZERO: at /64,
    // 1.125 MHz, the half period is 444 ns, and the far client's answer
    // (valid 25 ns after its edge, tV(SO)), this end's setup (5 ns,
    // tSU(MI)) and a medium-class edge (25 ns into 50 pF) take 55 ns of it,
    // so one frame wrong in any mode, either way, is a defect and not the
    // timing's margin. The far client answers in every mode at that class
    // too (spi_peer's boot choice).
    constexpr PinSpeed speeds[] = {PinSpeed::fast, PinSpeed::medium, PinSpeed::slow};
    const char* speed_names[] = {"fast (50 MHz)", "medium (10 MHz)", "slow (2 MHz)"};
    uint8_t good_at_class = 0;
    for (uint8_t si = 0; si < 3u; ++si) {
        PairHost::pad_speed(speeds[si]);
        PairDma::pad_speed(speeds[si]);
        (void)link_command_mode();
        uint8_t good = 0;
        for (uint8_t m = 0; m < 4; ++m) {
            for (uint8_t lsb = 0; lsb < 2; ++lsb) {
                Exchange e{};
                e.cfg.mode = m;
                e.cfg.dord = lsb;
                e.host_mode = static_cast<SpiMode>(m);
                e.host_lsb = lsb != 0u;
                e.seed_a = static_cast<uint8_t>(0x13u + 2u * m + lsb);
                e.seed_b = static_cast<uint8_t>(0x57u + 2u * m + lsb);
                const Outcome o = run_exchange(e);
                if (exact(e, o)) {
                    ++good;
                } else {
                    print(serial, "    ", speed_names[si], " mode ", m, lsb ? " LSb" : " MSb", " first:", crlf);
                    dump(o);
                }
            }
        }
        print(serial, "  SCK and MOSI at ", speed_names[si], ": ", good,
              " of 8 (four modes x two bit orders) exact both ways at ", PairHost::sck_hz(SpiClock::div64) / 1000u,
              " kHz, the far client on its engines", crlf);
        if (speeds[si] == pair_pad_class) {
            good_at_class = good;
        }
    }
    PairHost::pad_speed(pair_pad_class);
    PairDma::pad_speed(pair_pad_class);
    (void)link_command_mode();
    bench.verdict("ALL FOUR TRANSFER MODES AND BOTH BIT ORDERS carry 32 frames exact both ways between the two "
                  "chips, the far client ANSWERING in every one, at the pair's pad class",
                  good_at_class == 8u);

    Exchange mism{};
    mism.cfg.dord = 1;      // the far client LSb first
    mism.host_lsb = false;  // this end MSb first
    const Outcome mo = run_exchange(mism);
    print(serial, "  bit-order mismatch: here mism=", mo.mism, ", the far client mism=", mo.r.mism, " of ", mo.r.count,
          " (both checking the exact bit-reverse)", crlf);
    bench.verdict("a bit-order mismatch is an EXACT TWO-WAY BIT REVERSAL - each end reads the other's frames "
                  "with their bits in the opposite order",
                  exact(mism, mo));

    // ---- THE DUMMY, measured and not assumed ----
    //
    // Told not to preload (regime_normal), the far client starts its run
    // once the first frame has begun - its first answer written inside
    // that frame's first bit: the peer's turn from the SCK edge to the
    // store is some tens of cycles, against the 256 cycles of /256's half
    // period. What goes out is this silicon's answer to "what does a
    // client too slow for the first frame send?".
    {
        Exchange e{};
        e.cfg.regime = spilink::regime_normal;   // the far client does NOT preload
        e.rate = link_clock;
        e.count = 16;
        e.seed_a = 0x2B;
        e.seed_b = 0x6D;
        const Outcome o = run_exchange(e);
        uint16_t aligned = 0;   // later frames that are the far stream in place
        uint16_t late = 0;      // ... and one frame late
        for (uint16_t i = 1; i < e.count; ++i) {
            if (xrx[i] == spilink::pattern_value(e.pattern, e.seed_b, i)) {
                ++aligned;
            }
            if (xrx[i] == spilink::pattern_value(e.pattern, e.seed_b, static_cast<uint16_t>(i - 1u))) {
                ++late;
            }
        }
        const uint8_t first = spilink::pattern_value(e.pattern, e.seed_b, 0);
        const bool bit_late = (xrx[0] & 0x7Fu) == (first >> 1);
        print(serial, "    read:");
        for (uint8_t i = 0; i < 8u; ++i) {
            print(serial, " ", hex(xrx[i]));
        }
        print(serial, crlf, "    want:");
        for (uint8_t i = 0; i < 8u; ++i) {
            print(serial, " ", hex(spilink::pattern_value(e.pattern, e.seed_b, i)));
        }
        print(serial, crlf);
        print(serial, "  with NO preload the first frame read back is ", hex(xrx[0]), " (the stream starts ", hex(first),
              ": its top seven bits one place down, the shifter's leftover above them - ",
              bit_late ? "yes" : "NO", "); of the ", e.count - 1u, " later frames ", aligned, " are the stream in place, ",
              late, " one place late", crlf);
        uint16_t bit_behind = 0;   // later frames one BIT late: the frame before's last bit on top
        for (uint16_t i = 1; i < e.count; ++i) {
            const uint8_t now = spilink::pattern_value(e.pattern, e.seed_b, i);
            const uint8_t before = spilink::pattern_value(e.pattern, e.seed_b, static_cast<uint16_t>(i - 1u));
            if (xrx[i] == static_cast<uint8_t>((now >> 1) | ((before & 1u) << 7))) {
                ++bit_behind;
            }
        }
        print(serial, "    ", bit_behind, " of the later frames one BIT late; the far client heard ", o.r.count,
              " mism ", o.r.mism, crlf);
        // WHAT THE FAR CLIENT DOES WITH A LATE FIRST ANSWER IS A FINDING, NOT
        // A VERDICT. The manual does not say (20.2.3 describes a buffer
        // loaded before the first sampling edge), brio's client contract is
        // the preload (spi.hpp: the first answer in the buffer with the
        // select high) and the peer's late write lands inside the first bit
        // at a cycle that moves run to run. Two shapes have been measured:
        // the CH32V203C8T6 and the CH32V303VCT6 load the SHIFTER at once and
        // restart the frame one bit behind (every later answer one bit late,
        // n - 1 heard); the CH32V303CBT6 buffers the write until a frame
        // boundary of its own, which with SPE raised mid-frame falls one
        // frame later in most runs and at once in some. The verdict asks what
        // every die agrees on: the host never stalls (the window completes)
        // and the client's answers are wrong rather than missing.
        const bool far_frame_restarted = o.ran && o.reported && bit_behind == e.count - 1u &&
                                         o.r.count == e.count - 1u;
        const bool buffered_then_restart = o.ran && o.reported && xrx[0] == 0x00u && o.r.count == e.count - 1u;
        print(serial, "  FINDING: the far client's late first answer ",
              bit_late && far_frame_restarted ? "went into the SHIFTER AT ONCE and the frame restarted there"
              : buffered_then_restart       ? "was BUFFERED to a frame boundary of the client's own"
                                            : "took a shape neither of the two measured ones",
              crlf);
        bench.verdict("THE DUMMY IS MEASURED: a client whose first answer comes inside the first frame leaves the "
                      "host its window complete and its answers wrong rather than missing (the shape is the "
                      "finding above, not a verdict: the dies measured differ)",
                      o.ran && o.reported && o.r.count < e.count);
    }

    // ---- sink_slow: what a client that never drains does ----
    {
        spilink::Params a{};
        a.cfg = spilink::Cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_normal};
        a.count = 32;
        a.ms = 120;
        if (peer_act(Op::sink_slow, a)) {
            settle_ms(10);
            fill_pattern(xtx, max_exchange, 0x91);
            (void)link_xfer(xtx, xrx, 16);
            spilink::Report sr{};
            const bool rp = peer_report(sr);
            print(serial, "  sink_slow: the far client retained ", sr.count, " frame(s), its status during the flood ",
                  hex(sr.sum), ", after the drain ", hex(sr.exp), crlf);
            // What came back is printed, not judged: the far client preloaded
            // one 0x00 and never wrote again, and what its empty buffer sends
            // after that frame the chapter does not say.
            print(serial, "    this end read back:");
            for (uint8_t i = 0; i < 16u; ++i) {
                print(serial, " ", hex(xrx[i]));
            }
            print(serial, crlf);
            bench.verdict("A CLIENT THAT NEVER DRAINS keeps ONE frame and raises the overrun - no FIFO behind it "
                          "(figure 20-1), seen on the far chip",
                          rp && sr.count == 1u && (sr.flags & spilink::report_bufovf) != 0u);
        } else {
            bench.verdict("the peer accepted sink_slow", false);
        }
    }

    // ---- ss_pulse: the select seen from this end ----
    {
        spilink::Params a{};
        a.aux8 = 60;      // the lead-in, long enough for this end to let go
        a.aux16 = 4000;   // microseconds the peer holds the wire down
        // THE COMMAND GOES OUT FIRST, and only then does this end let the
        // wire go: the command travels over the bus this host owns.
        if (peer_act(Op::ss_pulse, a)) {
            PairHost::release();
            PairNss::input(PinPull::up);
            bool saw_low = false;
            const uint32_t t0 = Ticker::millis();
            while (Ticker::millis() - t0 < 300u) {
                if (!PairNss::read()) {
                    saw_low = true;
                    break;
                }
            }
            print(serial, "  ss_pulse: the shared select ", saw_low ? "went LOW" : "stayed high",
                  " while the peer drove it", crlf);
            bench.verdict("THE SELECT IS A REAL WIRE: the peer pulling it low is seen at this end", saw_low);
        } else {
            bench.verdict("the peer accepted ss_pulse", false);
        }
        settle_ms(20);
        (void)link_command_mode();
    }

    // ---- ten seconds of traffic, counted at both ends ----
    {
        uint32_t rounds = 0, bad = 0, frames = 0;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < 10'000u) {
            Exchange e{};
            e.count = 32;
            e.rate = SpiClock::div16;
            e.shape = (rounds & 1u) != 0u ? Shape::engines : Shape::polled;
            e.seed_a = static_cast<uint8_t>(0x11u + rounds);
            e.seed_b = static_cast<uint8_t>(0x77u + rounds);
            if (!exact(e, run_exchange(e))) {
                ++bad;
            }
            frames += e.count;
            ++rounds;
        }
        print(serial, "  ten seconds: ", rounds, " exchanges at ", PairHost::sck_hz(SpiClock::div16) / 1000u,
              " kHz (polled and engined in turn), ", frames, " frames, ", bad, " not exact at one end or the other",
              crlf);
        bench.verdict("A TEN-SECOND STRESS between the two chips: every exchange exact at both ends",
                      rounds > 0u && bad == 0u);
    }

    (void)link_command_mode();
    bench.verdict("the command channel is back after all of that", command(Op::ping));
    pair_done();
}

// ===========================================================================
// j - the ladder: every code, every host shape, both of the far serves
// ===========================================================================

void tj_ladder() {
    if (!need_peer()) {
        return;
    }
    print(serial, "  the far client's hearing is judged from /4, this end's read-back from /8, the far polled "
                  "run from /16 (the section's bounds); cycles are this end's start() to the end, the wire's "
                  "beside them",
          crlf);
    bool heard_all = true;
    bool read_all = true;
    bool run_all = true;
    for (uint8_t code = 8; code-- > 0;) {
        const SpiClock rate = static_cast<SpiClock>(code);
        print(serial, "  /", spi_division(rate), " = ", PairHost::sck_hz(rate) / 1000u, " kHz, 64 frames, the wire ",
              wire_cycles(rate, 64, 8), " cycles:", crlf);
        for (uint8_t k = 0; k < 3u; ++k) {
            Exchange e{};
            e.rate = rate;
            e.count = 64;
            e.seed_a = static_cast<uint8_t>(0x21u + code + 16u * k);
            e.seed_b = static_cast<uint8_t>(0x84u + code + 16u * k);
            // k: the polled host and the engines - against the far engines -
            // and the polled host against the far POLLED run.
            e.shape = k == 1u ? Shape::engines : Shape::polled;
            const bool far_run = k == 2u;
            if (far_run) {
                e.spare = spilink::spare_polled_pump;
            }
            const Outcome o = run_exchange(e);
            const bool h = heard(e, o);
            const bool x = exact(e, o);
            print(serial, "    ", shape_name(e.shape), far_run ? " / far run    " : " / far engines", ": ",
                  x ? "exact both ways" : (h ? "heard, read back WRONG" : "NOT heard"), ", ", o.cycles, " cycles (",
                  o.cycles / 64u, " a frame)", crlf);
            if (!x) {
                dump(o);
            }
            if (far_run) {
                if (run_judged(rate, false)) {
                    run_all = run_all && h && (!read_judged(rate) || x);
                }
            } else {
                if (heard_judged(rate)) {
                    heard_all = heard_all && h;
                }
                if (read_judged(rate)) {
                    read_all = read_all && x;
                }
            }
        }
        if (rate == SpiClock::div2) {
            for (uint8_t k = 0; k < 2u; ++k) {
                Exchange e{};
                e.rate = rate;
                e.count = 64;
                e.high_speed = true;
                e.shape = k == 0u ? Shape::polled : Shape::engines;
                e.seed_a = 0x5D;
                e.seed_b = 0xC3;
                const Outcome o = run_exchange(e);
                print(serial, "    ", shape_name(e.shape), " with HSRXEN / far engines: ",
                      exact(e, o) ? "exact both ways" : (heard(e, o) ? "heard, read back WRONG" : "NOT heard"), ", ",
                      o.cycles, " cycles (printed, not judged)", crlf);
                if (!exact(e, o)) {
                    dump(o);
                }
            }
        }
    }
    bench.verdict("THE FAR CLIENT HEARS EVERY CODE from /256 to /4, from both host shapes of this end - the "
                  "polled request and the engines - on its DMA serve",
                  heard_all);
    bench.verdict("THIS END READS THE FAR ANSWERS BACK EXACT from /8 down on every shape, the datasheets' answer "
                  "timing inside the half period",
                  read_all);
    bench.verdict("THE FAR CLIENT'S POLLED RUN keeps up from /16 down behind the polled host (its turn twice "
                  "inside a frame)",
                  run_all);
    (void)link_command_mode();
    bench.verdict("the command channel is back after the ladder", command(Op::ping));
    pair_done();
}

// ===========================================================================
// k - the extended exchange: 16-bit frames, the CRC, the receive-only window
// ===========================================================================

/// The chapter's CRC over FRAMES, bitwise: each frame's value MSb first
/// from its top bit, unreflected, from zero - `bytes` low byte first for
/// 16-bit frames (spi_link.hpp's frame i = P(2i) | P(2i + 1) << 8).
uint16_t crc_frames(uint16_t poly, bool wide, const uint8_t* bytes, uint16_t frames) {
    const uint8_t width = wide ? 16u : 8u;
    uint32_t crc = 0;
    const uint32_t top = 1UL << (width - 1u);
    const uint32_t mask = (1UL << width) - 1UL;
    for (uint16_t k = 0; k < frames; ++k) {
        const uint32_t v = wide ? (static_cast<uint32_t>(bytes[2u * k]) | (static_cast<uint32_t>(bytes[2u * k + 1u]) << 8))
                                : bytes[k];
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

struct CrcRun {
    bool accepted = false;
    bool frames_ok = false;   ///< every frame came back within its budget
    bool stream_ok = false;   ///< and they were the peer's stream
    uint16_t tx_crc = 0, rx_crc = 0, frame = 0;
    uint16_t tx_ref = 0, rx_ref = 0, peer_ref = 0;
    bool crcerr = false;
    spilink::Report peer{};
    bool reported = false;
};

/// Eight frames to the peer with both CRC units on: this end by hand on
/// the resource (CRCNEXT after the last data frame, the CRC frame read
/// back), the peer's CRC run with `peer_poly`.
CrcRun crc_exchange(bool wide, uint16_t poly, uint16_t peer_poly, uint8_t seed_a, uint8_t seed_b) {
    CrcRun c{};
    constexpr uint16_t n = 8;
    spilink::Params a{};
    a.cfg = spilink::Cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_buffer_wait};
    a.count = n;
    a.ms = 400;
    a.seed_a = seed_a;
    a.seed_b = seed_b;
    a.pattern = spilink::pattern_prbs;
    a.spare = static_cast<uint8_t>(spilink::spare_crc | (wide ? spilink::spare_wide : 0u));
    a.aux16 = peer_poly;
    c.accepted = peer_act(Op::exchange, a);
    if (!c.accepted) {
        return c;
    }
    const SpiDataSize bits = wide ? SpiDataSize::bits16 : SpiDataSize::bits8;
    const uint8_t w = wide ? 2u : 1u;
    uint8_t sent[2 * n], got[2 * n];
    {
        spilink::Stream out(a.pattern, a.seed_a);
        for (uint16_t i = 0; i < n * w; ++i) {
            sent[i] = out.next();
        }
    }
    settle();
    // The resource by hand: a host in mode 0 at /64 with the CRC on.
    PairHost::release();
    PairS::bus_clock(true);
    PairS::reset();
    (void)PairS::remap(pair_code);
    (void)PairS::configure({.role = SpiRole::host, .mode = SpiMode::mode0, .clock = SpiClock::div64,
                            .bits = bits, .crc = true, .crc_polynomial = poly});
    PairSck::function();
    PairMosi::function();
    PairMiso::input();
    PairS::enable();
    PairS::flush_rx();
    PairNss::output(true);
    (void)delay_us(clock, 20);
    PairNss::clear();
    link_hold();
    // Each frame written, spun on RXNE, read back, a gap behind it for the
    // client's run; CRCNEXT right after the last data frame is written
    // (20.2.5); then the CRC frame itself comes back.
    bool frames = true;
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t v = wide ? static_cast<uint16_t>(sent[2u * i] | (sent[2u * i + 1u] << 8)) : sent[i];
        PairS::data(bits, v);
        if (i == n - 1u) {
            PairS::crc_next();
        }
        // A 16-bit frame at /64 of PB1 is 14 us: a millisecond is ample.
        frames = wait_until<Ruler>([] { return PairS::rxne(); }, 1'000) && frames;
        const uint16_t r = PairS::data(bits);
        got[w * i] = static_cast<uint8_t>(r);
        if (wide) {
            got[2u * i + 1u] = static_cast<uint8_t>(r >> 8);
        }
        (void)delay_us(clock, spilink::gap_us);
    }
    frames = wait_until<Ruler>([] { return PairS::rxne(); }, 1'000) && frames;   // the CRC frame
    c.frame = PairS::data(bits);
    frames = wait_until<Ruler>([] { return !PairS::busy(); }, 1'000) && frames;
    link_hold();
    PairNss::set();
    c.tx_crc = PairS::tx_crc();
    c.rx_crc = PairS::rx_crc();
    c.crcerr = PairS::crc_error();
    (void)PairS::disable();
    PairS::reset();
    c.frames_ok = frames;
    uint8_t want[2 * n];
    for (uint16_t i = 0; i < n * w; ++i) {
        want[i] = spilink::pattern_value(a.pattern, a.seed_b, i);
    }
    c.stream_ok = true;
    for (uint16_t i = 0; i < n * w; ++i) {
        c.stream_ok = c.stream_ok && got[i] == want[i];
    }
    c.tx_ref = crc_frames(poly, wide, sent, n);
    c.rx_ref = crc_frames(poly, wide, got, n);
    c.peer_ref = crc_frames(peer_poly, wide, want, n);
    c.reported = peer_report(c.peer);
    return c;
}

void print_crc(const char* label, const CrcRun& c) {
    print(serial, "  ", label, ": TCRCR ", hex(c.tx_crc), " (bitwise ", hex(c.tx_ref), "), RCRCR ", hex(c.rx_crc),
          " (bitwise over what came ", hex(c.rx_ref), "), the CRC frame read ", hex(c.frame), " (the peer's, bitwise ",
          hex(c.peer_ref), "), CRCERR here ", c.crcerr ? "SET" : "clear", "; the peer heard ", c.peer.count, " mism ",
          c.peer.mism, " flags ", hex(c.peer.flags), " (CRCERR there ",
          (c.peer.flags & spilink::report_crcerr) != 0u ? "SET" : "clear", ", its RCRCR low byte ", hex(c.peer.aux3),
          ")", crlf);
}

void tk_extended() {
    if (!need_peer()) {
        return;
    }
    // ---- 16-bit frames, every shape, both of the far serves ----
    {
        uint8_t ok = 0;
        uint8_t ext = 0;
        constexpr uint8_t runs = 8;
        for (uint8_t k = 0; k < runs; ++k) {
            Exchange e{};
            e.spare = spilink::spare_wide;
            e.count = 32;
            e.rate = (k & 1u) != 0u ? SpiClock::div8 : SpiClock::div32;
            e.shape = (k >= 2u && k < 6u) ? Shape::engines : Shape::polled;
            if (k >= 6u) {
                // the far POLLED run, at its 16-bit bound and below (the
                // section's bounds)
                e.spare = static_cast<uint8_t>(e.spare | spilink::spare_polled_pump);
                e.rate = (k & 1u) != 0u ? SpiClock::div8 : SpiClock::div32;
            }
            e.cfg.mode = (k & 2u) != 0u ? 3u : 0u;
            e.host_mode = static_cast<SpiMode>(e.cfg.mode);
            e.seed_a = static_cast<uint8_t>(0x31u + k);
            e.seed_b = static_cast<uint8_t>(0xA7u + k);
            const Outcome o = run_exchange(e);
            if ((o.r.flags & spilink::report_extended) != 0u) {
                ++ext;
            }
            if (exact(e, o)) {
                ++ok;
            } else {
                print(serial, "    16-bit ", shape_name(e.shape), (k >= 6u) ? " / far run" : " / far engines", " /",
                      spi_division(e.rate), " mode ", e.cfg.mode, ":", crlf);
                dump(o);
            }
        }
        print(serial, "  16-bit frames: ", ok, " of ", runs,
              " exchanges of 32 frames exact both ways (polled and engines against the far engines; the polled "
              "host against the far run), report_extended in ",
              ext, crlf);
        bench.verdict("16-BIT FRAMES cross exact both ways on both shapes of this end and both far serves, and the "
                      "peer says it served the extended exchange",
                      ok == runs && ext == runs);
    }

    // ---- the CRC, against a foreign unit ----
    {
        const CrcRun c8 = crc_exchange(false, 0x0007u, 0x0007u, 0x31, 0xA7);
        print_crc("CRC-8 (0x07), eight frames", c8);
        const CrcRun c16 = crc_exchange(true, 0x8005u, 0x8005u, 0x52, 0x2D);
        print_crc("CRC-16 (0x8005), eight 16-bit frames", c16);
        auto agree = [](const CrcRun& c) {
            return c.accepted && c.frames_ok && c.stream_ok && c.reported &&
                   (c.peer.flags & spilink::report_extended) != 0u && c.peer.count == 8u && c.peer.mism == 0u;
        };
        bench.verdict("the peer served both CRC exchanges (report_extended) and the frames went both ways exact",
                      agree(c8) && agree(c16));
        bench.verdict("THE HARDWARE CRC IS THE ARITHMETIC at both widths: TCRCR over what went, RCRCR over what came",
                      c8.tx_crc == c8.tx_ref && c8.rx_crc == c8.rx_ref && c16.tx_crc == c16.tx_ref &&
                          c16.rx_crc == c16.rx_ref);
        bench.verdict("A FOREIGN CRC UNIT AGREES: the CRC frame read is the peer's bitwise CRC, CRCERR down here",
                      c8.frame == c8.peer_ref && !c8.crcerr && c16.frame == c16.peer_ref && !c16.crcerr);
        bench.verdict("and the peer checked THIS end's CRC frame and found it right (no CRCERR there)",
                      c8.reported && c16.reported && (c8.peer.flags & spilink::report_crcerr) == 0u &&
                          (c16.peer.flags & spilink::report_crcerr) == 0u);
        // THE CHECK IS REAL: the two units on different polynomials - each
        // end's CRC frame is then wrong for the other, and both must say so.
        const CrcRun bad = crc_exchange(false, 0x0007u, 0x0031u, 0x44, 0x9A);
        print_crc("CRC-8 here 0x07, the peer 0x31", bad);
        bench.verdict("a POLYNOMIAL MISMATCH is caught at BOTH ends: CRCERR set here and in the peer's report",
                      bad.accepted && bad.reported && bad.crcerr && (bad.peer.flags & spilink::report_crcerr) != 0u);
        (void)link_command_mode();
    }

    // ---- the receive-only window: this end's WRITE witnessed ----
    {
        uint8_t ok = 0;
        uint8_t judged = 0;
        constexpr uint8_t runs = 6;
        for (uint8_t k = 0; k < runs; ++k) {
            Exchange e{};
            e.spare = static_cast<uint8_t>(spilink::spare_receive_only | ((k & 1u) != 0u ? spilink::spare_wide : 0u));
            e.count = 64;
            e.read = false;   // a WRITE: no in buffer, the transmit-only loop writing ahead at every code
            e.rate = k < 2u ? SpiClock::div16 : (k < 4u ? SpiClock::div4 : SpiClock::div2);
            e.shape = (k & 2u) != 0u ? Shape::engines : Shape::polled;
            e.seed_a = static_cast<uint8_t>(0x61u + k);
            const Outcome o = run_exchange(e);
            const uint8_t w = (k & 1u) != 0u ? 16u : 8u;
            print(serial, "    receive-only, this end a ", shape_name(e.shape), " write of 64 ", w, "-bit frames at /",
                  spi_division(e.rate), ": the peer heard ", o.r.count, " mism ", o.r.mism, ", ", o.cycles,
                  " cycles against the wire's ", wire_cycles(e.rate, 64, w), crlf);
            // The far client's hearing is judged from /4 (heard_judged(),
            // the section's bounds); the two /2 runs are printed beside them.
            const bool fine = heard(e, o) && (o.r.flags & spilink::report_extended) != 0u;
            if (!heard_judged(e.rate)) {
                print(serial, "      (/2: printed, not judged - ", fine ? "heard exact" : "NOT heard exact", ")", crlf);
            } else {
                ++judged;
                if (fine) {
                    ++ok;
                } else {
                    dump(o);
                }
            }
        }
        bench.verdict("THE WRITE SHAPE IS WITNESSED: a client that only listens (receive-only, MISO dark) hears this "
                      "end's writes exact, polled and engined, both widths, at /16 and /4 (the /2 runs printed)",
                      judged > 0u && ok == judged);
    }
    (void)link_command_mode();
    bench.verdict("the command channel is back after the extended exchange", command(Op::ping));
    pair_done();
}

// ===========================================================================
// l - the roles invert: this chip's client runs under the far host
// ===========================================================================

alignas(4) uint8_t c_out[2u * max_exchange];
alignas(4) uint8_t c_in[2u * max_exchange];

struct ClientRun {
    bool accepted = false;
    PairClient::Run run{};
    uint16_t mism = 0;
    spilink::Report r{};
    bool reported = false;
    bool released = false;
};

/// This end as the CLIENT: the peer becomes the host after its lead-in and
/// clocks `count` frames of seed_a, one polled frame a request gap_us
/// apart, under a select it frames from its own NSS pad; this end answers
/// seed_b through SpiClient::exchange() - one frame ahead, preloaded with
/// the select high - and judges what it heard.
ClientRun as_client(SpiMode mode, bool lsb, bool wide, PinSpeed miso, uint8_t seed_a, uint8_t seed_b,
                    bool listen = false) {
    ClientRun c{};
    constexpr uint16_t n = 16;
    spilink::Params a{};
    a.cfg = spilink::Cfg{.apply = 1, .mode = static_cast<uint8_t>(mode), .dord = static_cast<uint8_t>(lsb ? 1u : 0u),
                         .regime = spilink::regime_buffer_wait};
    a.count = n;
    a.ms = 400;
    a.seed_a = seed_a;
    a.seed_b = seed_b;
    a.pattern = spilink::pattern_prbs;
    a.aux8 = 40;    // the lead-in: this end becomes a client inside it
    a.aux16 = 64;   // the instrument's SCK: at most HCLK/64 on its bus
    a.spare = wide ? spilink::spare_wide : uint8_t{0};
    c.accepted = peer_act(Op::host_burst, a);
    if (!c.accepted) {
        return c;
    }
    const uint8_t w = wide ? 2u : 1u;
    {
        spilink::Stream out(a.pattern, a.seed_b);
        for (uint16_t i = 0; i < n * w; ++i) {
            c_out[i] = out.next();
            c_in[i] = 0xEE;
        }
    }
    PairHost::release();
    PairNss::release();
    PairClient::pad_speed(miso);
    const bool up = PairClient::init(clock, {.mode = mode,
                                             .bits = wide ? SpiDataSize::bits16 : SpiDataSize::bits8,
                                             .lsb_first = lsb,
                                             .nss = SpiNss::hardware_input,
                                             .drive_output = !listen});
    Pfic::disable(PairS::irq);   // polled: the run is the whole of it
    if (up && listen) {
        PairClient::enable();
        const uint32_t spins = 900u * (SysClock::hz / 30'000u);
        c.run = PairClient::receive(std::span<uint8_t>(c_in, n), spins);
    } else if (up) {
        PairClient::enable();
        const uint32_t spins = 900u * (SysClock::hz / 30'000u);   // the lead-in and the burst, with room
        if (wide) {
            c.run = PairClient::exchange(std::span<const uint16_t>(reinterpret_cast<const uint16_t*>(c_out), n),
                                         std::span<uint16_t>(reinterpret_cast<uint16_t*>(c_in), n), spins);
        } else {
            c.run = PairClient::exchange(std::span<const uint8_t>(c_out, n), std::span<uint8_t>(c_in, n), spins);
        }
    }
    // The dark listener's half: the answer line handed back to the bus.
    const uint32_t t0 = Ticker::millis();
    while (PairClient::selected() && Ticker::millis() - t0 < 100u) {
    }
    PairClient::drive_output(false);
    c.released = !PairClient::output_driven();
    PairClient::release();
    PairClient::pad_speed(PinSpeed::fast);
    {
        const bool reversed = false;
        for (uint16_t i = 0; i < n * w; ++i) {
            if (c_in[i] != spilink::wide_byte(a.pattern, a.seed_a, i, wide, reversed)) {
                ++c.mism;
            }
        }
    }
    settle_ms(20);
    c.reported = peer_report(c.r);
    return c;
}

bool client_exact(const ClientRun& c) {
    return c.accepted && c.run.count == 16u && c.mism == 0u && c.reported && c.r.count == 16u && c.r.mism == 0u &&
           c.released;
}
/// A listening client: what it heard alone is judged.
bool client_heard(const ClientRun& c) { return c.accepted && c.run.count == 16u && c.mism == 0u; }

void tl_client() {
    if (!need_peer()) {
        return;
    }
    // ---- the answer line's slew class, at mode 0 ----
    // Walked at all three, judged at the pair's (pair_pad_class, its reason
    // beside it); the bound is letter d's: at the instrument's /64 the
    // answer's timing takes 55 ns of a 444 ns half period, so one frame
    // wrong is a defect.
    constexpr PinSpeed speeds[] = {PinSpeed::fast, PinSpeed::medium, PinSpeed::slow};
    const char* names[] = {"fast (50 MHz)", "medium (10 MHz)", "slow (2 MHz)"};
    bool class_ok = false;
    for (uint8_t si = 0; si < 3u; ++si) {
        uint8_t good = 0;
        for (uint8_t k = 0; k < 3u; ++k) {
            const ClientRun c = as_client(SpiMode::mode0, false, false, speeds[si], static_cast<uint8_t>(0x3Bu + k),
                                          static_cast<uint8_t>(0x6Du + k));
            if (client_exact(c)) {
                ++good;
            }
        }
        print(serial, "  this end's MISO at ", names[si], ": ", good, " of 3 bursts exact both ways", crlf);
        if (speeds[si] == pair_pad_class) {
            class_ok = good == 3u;
        }
    }
    bench.verdict("THIS CLIENT'S MISO AT THE PAIR'S PAD CLASS carries every burst exact both ways - the class the "
                  "letters below and the far peer use (the other two printed above)",
                  class_ok);

    // ---- every mode, both orders, and 16-bit frames ----
    uint8_t good = 0;
    for (uint8_t m = 0; m < 4; ++m) {
        for (uint8_t lsb = 0; lsb < 2; ++lsb) {
            const ClientRun c = as_client(static_cast<SpiMode>(m), lsb != 0u, false, pair_pad_class,
                                          static_cast<uint8_t>(0x45u + 2u * m + lsb), static_cast<uint8_t>(0x9Au + 2u * m + lsb));
            if (client_exact(c)) {
                ++good;
            } else {
                print(serial, "    mode ", m, lsb ? " LSb" : " MSb", ": the run took ", c.run.count, " (end ",
                      static_cast<uint8_t>(c.run.end), "), here mism=", c.mism, ", the far host read ", c.r.count,
                      " mism ", c.r.mism, crlf);
            }
        }
    }
    print(serial, "  this chip as the CLIENT: ", good, " of 8 (four modes x two orders) bursts exact both ways", crlf);
    bench.verdict("THE ROLES INVERT: this chip's SpiClient answers ONE FRAME AHEAD under the far chip's host in all "
                  "four modes and both bit orders, both ends agreeing frame for frame, and hands its MISO back after",
                  good == 8u);
    // The receive-only run, its MISO never driven: what it hears alone.
    uint8_t heard = 0;
    for (uint8_t m = 0; m < 4; ++m) {
        const ClientRun c = as_client(static_cast<SpiMode>(m), false, false, pair_pad_class,
                                      static_cast<uint8_t>(0x51u + m), static_cast<uint8_t>(0xA1u + m), true);
        if (client_heard(c)) {
            ++heard;
        }
    }
    bench.verdict("... and LISTENING (receive(), its MISO dark) this client hears all four modes exact",
                  heard == 4u);
    uint8_t wide_good = 0;
    for (uint8_t m = 0; m < 4; m += 3) {
        const ClientRun c = as_client(static_cast<SpiMode>(m), false, true, pair_pad_class, static_cast<uint8_t>(0x71u + m),
                                      static_cast<uint8_t>(0x1Fu + m));
        if (client_exact(c)) {
            ++wide_good;
        } else {
            print(serial, "    16-bit mode ", m, ": the run took ", c.run.count, " (end ", static_cast<uint8_t>(c.run.end),
                  "), here mism=", c.mism, ", the far host read ", c.r.count, " mism ", c.r.mism, " flags ",
                  hex(c.r.flags), crlf);
        }
    }
    bench.verdict("... and in 16-bit frames (modes 0 and 3), the run over half-words", wide_good == 2u);
    (void)link_command_mode();
    bench.verdict("the command channel is back after the roles inverted", command(Op::ping));
    pair_done();
}

// ===========================================================================
// m - the hardware select: MODF from a second chip, and SSOE framing a client
// ===========================================================================

void tm_select() {
    if (!need_peer()) {
        return;
    }
    // ---- MODF: a host whose NSS pad is the multi-host INPUT ----
    {
        spilink::Params a{};
        a.aux8 = 60;      // the lead-in
        a.aux16 = 2000;   // the far chip holds the select low this long
        const bool acked = peer_act(Op::ss_pulse, a);
        PairHost::release();
        PairS::bus_clock(true);
        PairS::reset();
        (void)PairS::remap(pair_code);
        (void)PairS::configure({.role = SpiRole::host, .clock = SpiClock::div64, .nss = SpiNss::hardware_input});
        PairSck::function();
        PairMosi::function();
        PairMiso::input();
        PairNss::input(PinPull::up);   // table 10-5: the NSS input pulled or floating
        pair_err_entries = 0;
        pair_err_flags = 0;
        pair_err_live = true;
        PairS::error_interrupt(true);
        Pfic::enable(PairS::irq);
        PairS::enable();
        const bool host_before = PairS::role() == SpiRole::host && PairS::enabled() && !PairS::mode_fault();
        const uint32_t t0 = Ticker::millis();
        uint32_t at = 0;
        while (Ticker::millis() - t0 < 300u) {
            if (PairS::mode_fault()) {
                at = Ticker::millis() - t0;
                break;
            }
        }
        const bool modf = PairS::mode_fault();
        const uint16_t ctlr1 = PairS::regs().CTLR1;
        const uint16_t statr = PairS::status();
        settle_ms(10);   // the pulse is over and the pad high again
        const bool chapter_clears = PairS::clear_mode_fault();
        PairS::error_interrupt(false);
        pair_err_live = false;
        Pfic::disable(PairS::irq);
        PairS::reset();
        const bool reset_clears = !PairS::mode_fault();   // printed: the flag is down already when it runs
        print(serial, "  MODF from the far chip's ss_pulse: ", modf ? "SET" : "not seen", " ", at,
              " ms after this end's enable (the peer's lead-in ", a.aux8, " ms), CTLR1=", hex(ctlr1), " STATR=",
              hex(statr), ", the error vector entered ", pair_err_entries, " time(s) with ", hex(pair_err_flags),
              "; clear_mode_fault() ", chapter_clears ? "cleared it" : "LEFT IT STANDING", ", the reset pulse ",
              reset_clears ? "cleared it" : "did not", crlf);
        bench.verdict("A SECOND HOST ON THE HARDWARE NSS INPUT: the far chip's low select raises MODF on this "
                      "host",
                      acked && host_before && modf);
        bench.verdict("... it is the DEMOTION - MSTR and SPE gone with it - and it reaches the instance's vector "
                      "under ERRIE",
                      (ctlr1 & spi_mstr) == 0u && (ctlr1 & spi_spe) == 0u && pair_err_entries >= 1u &&
                          (pair_err_flags & SpiFlag::mode_fault) != 0u);
        bench.verdict("... and clear_mode_fault() puts it down - 20.2.7's STATR read and CTLR1 write with nothing "
                      "between them, the sequence letter e judges on a fault of this end's own making",
                      modf && chapter_clears);
        PairSck::release();
        PairMosi::release();
        PairNss::release();
        settle_ms(20);
        (void)link_command_mode();
    }

    // ---- SSOE: the host's own select pad framing the far client ----
    {
        constexpr uint16_t n = 16;
        spilink::Params a{};
        a.cfg = spilink::Cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_buffer_wait};
        a.count = n;
        a.ms = 400;
        a.seed_a = 0x4E;
        a.seed_b = 0xB1;
        a.pattern = spilink::pattern_prbs;
        const bool acked = peer_act(Op::exchange, a);
        {
            spilink::Stream out(a.pattern, a.seed_a);
            for (uint16_t i = 0; i < n; ++i) {
                xtx[i] = out.next();
                xrx[i] = 0xEE;
            }
        }
        settle();
        PairHost::release();
        PairNss::release();
        PairS::bus_clock(true);
        PairS::reset();
        (void)PairS::remap(pair_code);
        (void)PairS::configure({.role = SpiRole::host, .clock = SpiClock::div64, .nss = SpiNss::hardware_output});
        PairSck::function();
        PairMosi::function();
        PairMiso::input();
        PairNss::function();   // SSOE drives it while SPE stands
        const bool high_before = PairNss::read();
        PairS::enable();
        (void)delay_us(clock, 30);
        const bool low_enabled = !PairNss::read();
        bool frames = true;
        for (uint16_t i = 0; i < n; ++i) {
            PairS::data8(xtx[i]);
            // A frame at /64 of PB1 is 7 us: a millisecond is ample.
            frames = wait_until<Ruler>([] { return PairS::rxne(); }, 1'000) && frames;
            xrx[i] = PairS::data8();
            (void)delay_us(clock, spilink::gap_us);
        }
        const bool low_between = !PairNss::read();
        (void)PairS::disable();
        (void)delay_us(clock, 30);
        const bool high_after = PairNss::read();
        PairS::reset();
        PairSck::release();
        PairMosi::release();
        PairNss::release();
        uint16_t mism = 0;
        for (uint16_t i = 0; i < n; ++i) {
            if (xrx[i] != spilink::pattern_value(a.pattern, a.seed_b, i)) {
                ++mism;
            }
        }
        spilink::Report r{};
        settle_ms(20);
        const bool rp = peer_report(r);
        print(serial, "  SSOE: the select pad ", high_before ? "high" : "LOW", " before SPE, ", low_enabled ? "LOW" : "high",
              " with SPE up, ", low_between ? "LOW" : "high", " between frames, ", high_after ? "high" : "LOW",
              " after SPE came down; this end read ", n - mism, " of ", n, " exact, the far client heard ", r.count,
              " mism ", r.mism, crlf);
        // WHEN the pad falls is a FINDING, not a verdict: 20.2.1 says it is
        // pulled down "when the SPI host sends the output outward" and
        // names no moment; the CH32V203C8T6 and the CH32V303VCT6 drop it
        // with the first frame, the CH32V303CBT6 with SPE itself. Nothing
        // in brio uses SSOE as an engine's select (spi.md declines it), so
        // the verdict asks what every die agrees on: high before SPE, low
        // between frames, high after SPE comes down, the exchange exact.
        print(serial, "  FINDING: SSOE's select falls ", low_enabled ? "WITH SPE" : "with the FIRST FRAME", crlf);
        bench.verdict("SSOE IS THE HOST'S OWN SELECT: the pad high before SPE, low between frames, high again "
                      "once SPE is down (when it falls is the finding above), and the far client it frames "
                      "carries the exchange exact both ways",
                      acked && frames && high_before && low_between && high_after && mism == 0u && rp &&
                          r.count == n && r.mism == 0u);
        settle_ms(20);
        (void)link_command_mode();
    }
    bench.verdict("the command channel is back after the select's letters", command(Op::ping));
    pair_done();
}

// ===========================================================================
// f - a polled wait that runs out, the next request, and the transmit
//     interrupt (z, no wire)
// ===========================================================================

/// Letter f's transmit stream, fed from SPI1's vector one frame a TXE.
volatile bool txe_mode = false;
volatile uint16_t txe_next = 0;
volatile uint32_t txe_entries = 0;
volatile uint16_t txe_count = 0;   ///< the frames of the stream in flight
constexpr uint16_t txe_frames = 64;
constexpr uint16_t txe_short_frames = 8;

/// THE POLLED WAIT'S LOOP, counted in the release listing (poll_write's
/// wait for TXE: the STATR load, the bit test, the budget's decrement and
/// its test, the branch back - five instructions, one an APB load): a spin
/// costs at least its five cycles (docs/ch32vx03/platform.md: an
/// instruction a cycle at the least), so a budget of S spins spent whole
/// takes at least 5 S cycles - the verdict. How much more the APB load
/// costs on PB2 no written figure states: the cycles a spin are printed.
constexpr uint32_t spin_min_cycles = 5;

/// A flag of the resource waited for, bounded: a millisecond on the ruler,
/// past any frame this letter or letter v clocks (the slowest, a byte at /64
/// of PB2, 512 cycles, 3.6 us).
template <typename Pred>
[[nodiscard]] bool resource_flag(Pred pred) {
    return wait_until<Ruler>(pred, 1'000);
}

/// THE LEVEL AT THE MISO PAD: the port holds it (the MOSI pad given back, the
/// strap's other end floating on the board that has one), so a frame read is
/// that level, and a frame clocked before the level moved reads as the old one.
void miso_level(bool high) {
    MisoPad::output(high);
    (void)delay_us(clock, 5);
}

/// Two frames with nothing read, the level high: RXNE and OVR stand, and the
/// buffer holds all ones. At most two frames at /64, 1024 cycles, inside the
/// wait's millisecond. True when both frames went.
bool frames_left_standing() {
    miso_level(true);
    S1::data8(0xA5u);
    bool went = resource_flag([] { return S1::txe(); });
    S1::data8(0x5Au);
    went = resource_flag([] { return !S1::busy(); }) && went;
    (void)delay_us(clock, 2);
    return went;
}

/// The request after the failure, the same word as the failed one so start()
/// writes nothing: a read of `len` frames, on PA8's latch as its select, the
/// out side the host's 0xFF. A completion on the engines waited out: at most
/// 64 frames at /64 of PB2, 0.23 ms, a tick and the vector beside them: 5 ms.
template <typename H>
uint8_t next_read(uint16_t len, SpiMode mode, SpiClock rate, bool polled, bool& went) {
    typename H::Request r{};
    r.cs = ThirdPad::ref();
    r.rx = lend<Lease::reply>(rx_buf);
    r.len = len;
    r.mode = mode;
    r.clock = rate;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    for (uint16_t i = 0; i < len; ++i) {
        rx_buf[i] = 0xEE;
    }
    host_done = false;
    went = !H::start(r);
    if (went && !done_within_ms(5)) {
        return no_answer;
    }
    return H::status();
}

/// The word SPI1's host holds for a mode and a rate in 8-bit frames, SPE up.
uint16_t spi1_word(SpiMode m, SpiClock rate) {
    return static_cast<uint16_t>(spi_ctlr1_of(SpiConfig{.mode = m, .clock = rate}) | spi_spe);
}

struct NextTally {
    uint8_t failed_right = 0;   ///< the failed request ended as it must, select released
    uint8_t clean = 0;          ///< the block found clean before the next request (stalls)
    uint8_t polled_exact = 0;
    uint8_t async_exact = 0;
    uint8_t runs = 0;
    uint32_t wall_min = 0xFFFFFFFFUL;
    uint32_t wall_max = 0;
};

/// One stall and the request after it, on host H: `command` a command phase run
/// polled before a data block, `read` a polled read, otherwise a polled write.
/// The stale frames stand first with the level high; the level is low when the
/// next request reads, so one of them in front of it would show as 0xFF.
template <typename H>
void stall_then(NextTally& t, SpiMode mode, SpiClock rate, bool read, bool command, bool next_polled) {
    (void)H::init(clock);
    NssPad::release();
    MosiPad::release();
    H::prime(mode, rate);
    const bool stood = frames_left_standing();
    take_enable_down<S1>();
    miso_level(false);
    ThirdPad::clear();
    typename H::Request r{};
    r.cs = ThirdPad::ref();
    r.mode = mode;
    r.clock = rate;
    if (command) {
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.cmd_len = 1;
        r.len = 32;
        r.engine = SpiEngine::dma;
    } else {
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(read ? rx_buf : nullptr);
        r.len = 16;
        r.engine = SpiEngine::polled;
    }
    // SpiHost's polled budget for this request, by its own arithmetic: its
    // frames of 8 bits at this rate of PB2 (HCLK), twice over, plus 256 polls.
    const uint32_t spins = 2u * (command ? 1u : 16u) * 8u * spi_division(rate) * (SysClock::hz / SysClock::pclk2_hz) + 256u;
    const uint32_t t0 = Ruler::now();
    const bool sync = H::start(r);
    const uint32_t wall = Ruler::now() - t0;
    const uint8_t st = H::status();
    const bool released = ThirdPad::read_out();
    const bool word_back = S1::regs().CTLR1 == spi1_word(mode, rate);
    const bool flags_clear = S1::status() == spi_txe;
    const bool sck_at_idle = SckPad::read() == spi_mode_cpol(mode);
    t.wall_min = wall < t.wall_min ? wall : t.wall_min;
    t.wall_max = wall > t.wall_max ? wall : t.wall_max;
    if (sync && st == spi_stalled && released && wall >= spin_min_cycles * spins) {
        ++t.failed_right;
    }
    if (word_back && flags_clear && sck_at_idle) {
        ++t.clean;
    }
    bool went = false;
    const uint8_t got = next_read<H>(32, mode, rate, next_polled, went);
    // Exact only behind frames that stood: with none left standing there was
    // nothing to read in front of the request.
    const bool exact = stood && got == spi_ok && all_bytes(rx_buf, 32, 0x00u) && went != next_polled;
    if (next_polled) {
        t.polled_exact = static_cast<uint8_t>(t.polled_exact + (exact ? 1u : 0u));
    } else {
        t.async_exact = static_cast<uint8_t>(t.async_exact + (exact ? 1u : 0u));
    }
    ++t.runs;
    if (!exact || !word_back || !flags_clear || !sck_at_idle) {
        print(serial, "    the stall's status ", st, " in ", wall, " cycles; CTLR1 ", hex(S1::regs().CTLR1), " STATR ",
              hex(S1::status()), "; the next ", next_polled ? "polled" : "asynchronous", " read ", got, ", first bytes ",
              hex(rx_buf[0]), " ", hex(rx_buf[1]), crlf);
    }
    H::release();
}

/// One transfer error and the request after it, on SPI1's engined host, the
/// level moved after the fault, so a frame of the faulted block read in front
/// of the next request shows as 0xFF. The block's bound: 64 frames at /64 of
/// PB2, 0.23 ms, a tick and the vector beside them: 5 ms.
void fault_then(NextTally& t, FaultKind k, SpiMode mode, bool next_polled) {
    constexpr SpiClock rate = SpiClock::div64;
    (void)Dma1::init(clock);
    NssPad::release();
    MosiPad::release();
    Dma1::prime(mode, rate);
    miso_level(true);
    ThirdPad::clear();
    Dma1::Request r{};
    r.cs = ThirdPad::ref();
    r.tx = lend<Lease::reply>(fault_out(k, static_cast<const uint8_t*>(tx_buf)));
    r.rx = lend<Lease::reply>(fault_in(k, rx_buf));
    r.len = fault_block_frames;
    r.mode = mode;
    r.clock = rate;
    r.engine = SpiEngine::dma;
    host_done = false;
    const bool went = !Dma1::start(r);
    const bool answered = went && done_within_ms(5);
    const uint8_t st = Dma1::status();
    const bool released = ThirdPad::read_out();
    const bool quiet = !Dma1::busy() && (S1::regs().CTLR2 & (spi_txdmaen | spi_rxdmaen)) == 0u;
    // The vector resets nothing: the enable stands until the next start().
    const bool enable_stands = S1::enabled();
    (void)resource_flag([] { return !S1::busy(); });   // frame_stood reads what the block left
    const bool frame_stood = S1::rxne();
    miso_level(false);
    if (answered && st == spi_dma_fault && released && quiet && enable_stands) {
        ++t.failed_right;
    }
    t.clean = static_cast<uint8_t>(t.clean + (frame_stood ? 1u : 0u));   // here: the runs that left a frame standing
    bool went_next = false;
    const uint8_t got = next_read<Dma1>(32, mode, rate, next_polled, went_next);
    const bool exact = got == spi_ok && all_bytes(rx_buf, 32, 0x00u) && went_next != next_polled;
    if (next_polled) {
        t.polled_exact = static_cast<uint8_t>(t.polled_exact + (exact ? 1u : 0u));
    } else {
        t.async_exact = static_cast<uint8_t>(t.async_exact + (exact ? 1u : 0u));
    }
    ++t.runs;
    if (!exact || !answered || st != spi_dma_fault) {
        print(serial, "    ", fault_name(k), ": went ", went ? "yes" : "NO", ", answered ", answered ? "yes" : "NO",
              ", status ", st, "; the next ", next_polled ? "polled" : "asynchronous", " read ", got, ", first bytes ",
              hex(rx_buf[0]), " ", hex(rx_buf[1]), crlf);
    }
    Dma1::release();
}

/// THE NEXT REQUEST WITH NOTHING CALLED (no wire): every stall path and three
/// real transfer errors, each with frames left to show themselves.
void next_request_with_nothing_called() {
    fill_pattern(tx_buf, chunk, 0x31);
    Dma<1>::open();
    dma_host_live = true;

    NextTally stalls{};
    // The engineless host, a write, the mode that does not move SCK; the engined
    // host, a read, in the mode whose reset does. /64 of PB2: the frames left
    // standing take 1024 cycles.
    stall_then<Host1>(stalls, SpiMode::mode0, SpiClock::div64, false, false, true);
    stall_then<Dma1>(stalls, SpiMode::mode3, SpiClock::div64, true, false, true);
    stall_then<Dma1>(stalls, SpiMode::mode3, SpiClock::div64, true, false, false);
    stall_then<Dma1>(stalls, SpiMode::mode2, SpiClock::div64, false, false, false);
    // A command phase in the loop before its data block on the engines.
    stall_then<Dma1>(stalls, SpiMode::mode0, SpiClock::div16, false, true, true);
    stall_then<Dma1>(stalls, SpiMode::mode0, SpiClock::div16, false, true, false);
    print(serial, "  ", stalls.runs, " stalls with the enable down, a write of 16 frames, a read of 16 and a command phase: ",
          stalls.wall_min, "..", stalls.wall_max, " cycles; ", stalls.failed_right, " spi_stalled after the whole budget with the "
          "select released, ", stalls.clean, " left the block's word back, its flags clear and SCK at the mode's idle; next "
          "polled ", stalls.polled_exact, " of 3 exact, next asynchronous ", stalls.async_exact, " of 3 exact", crlf);
    bench.verdict("A STALL ON A BLOCK A RESET CURES ends spi_stalled once its budget is spent, the select released, every path "
                  "(polled write, polled read, a command phase before a data block)",
                  stalls.failed_right == stalls.runs);
    bench.verdict("... the block back before start() returns: the applied word with SPE up in modes 0, 2 and 3, TXE "
                  "alone in STATR, SCK at the mode's idle level",
                  stalls.clean == stalls.runs);
    bench.verdict("... and with nothing called, the next polled request and the next asynchronous one exact: no frame "
                  "left standing read back in front of them",
                  stalls.polled_exact == 3u && stalls.async_exact == 3u);

    // The reset itself, on an idle block with nothing to drain: what a stall
    // adds to its budget's wall.
    (void)Host1::init(clock);
    NssPad::release();
    uint32_t reset_cycles = 0xFFFFFFFFUL;
    bool reset_true = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t t0 = Ruler::now();
        reset_true = Host1::recover() && reset_true;
        const uint32_t took = Ruler::now() - t0;
        reset_cycles = took < reset_cycles ? took : reset_cycles;
    }
    print(serial, "  the reset on an idle block, recover()'s whole call, the least of 8: ", reset_cycles, " cycles, answering ",
          reset_true ? "true" : "FALSE", crlf);
    bench.verdict("recover() on an idle block answers true, the sequence every failure's reset runs",
                  reset_true);
    Host1::release();

    NextTally faults{};
    for (const FaultKind k : {FaultKind::late, FaultKind::tx_first, FaultKind::rx_first}) {
        for (const SpiMode m : {SpiMode::mode0, SpiMode::mode3}) {
            fault_then(faults, k, m, true);
            fault_then(faults, k, m, false);
        }
    }
    print(serial, "  ", faults.runs, " real transfer errors at ", hex(late_end_address), " and ", hex(refused_address), ": ",
          faults.failed_right, " answered true by the vector's body with spi_dma_fault, the select released, the requests "
          "down, the enable standing; ", faults.clean, " left a frame standing in the receive buffer; next polled ",
          faults.polled_exact, " of 6 exact, next asynchronous ", faults.async_exact, " of 6 exact", crlf);
    bench.verdict("A REAL TRANSFER ERROR ON A BLOCK, off the memory's end and at either channel's first beat: the vector's "
                  "body answers true, spi_dma_fault, the select released, the requests down, nothing reset in the vector",
                  faults.failed_right == faults.runs);
    bench.verdict("... and with nothing called, the next polled request and the next asynchronous one exact: a frame of "
                  "the faulted block not read back in front of them",
                  faults.polled_exact == 6u && faults.async_exact == 6u);
    dma_host_live = false;
    MisoPad::release();
    ThirdPad::release();
    third_pad_idle();
}

/// The D/C letter f's failed requests carry: PA15, the pad letter g's D/C is
/// too, left an input - only its output latch is read.
using EndDc = Pin<'A', 15>;

/// THE END OF A FAILED REQUEST: host `H` primed, a request with a command
/// phase of two frames ahead of eight data frames on engine `e`, SPI1's gate
/// closed under it so the command phase stalls; the select (PA8, the strap
/// node's third pad, left an input) and the D/C (PA15, left an input) by
/// their output latches, cleared before the request - a latch read back set
/// is the host's own store. True when the request ended spi_stalled inside
/// start() with both latches set.
template <typename H>
bool dc_after_stall(SpiEngine e, uint8_t& status) {
    (void)H::init(clock);
    H::prime(SpiMode::mode0, SpiClock::div64);
    ThirdPad::clear();
    EndDc::clear();
    typename H::Request r{};
    r.cs = ThirdPad::ref();
    r.dc = EndDc::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.cmd_len = 2;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + 2));
    r.len = 8;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div64;
    r.engine = e;
    S1::bus_clock(false);
    const bool sync = H::start(r);
    status = H::status();
    const bool high = ThirdPad::read_out() && EndDc::read_out();
    S1::bus_clock(true);
    H::release();
    return sync && status == spi_stalled && high;
}

/// The same request on the engines with its data block's receive side at
/// refused_address: the command phase runs in the loop, the block faults,
/// and the receive channel's vector ends the request spi_dma_fault. True
/// when it did, with both latches set after.
bool dc_after_fault(uint8_t& status) {
    (void)Dma1::init(clock);
    Dma1::prime(SpiMode::mode0, SpiClock::div64);
    Dma<1>::open();
    dma_host_live = true;
    ThirdPad::clear();
    EndDc::clear();
    Dma1::Request r{};
    r.cs = ThirdPad::ref();
    r.dc = EndDc::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.cmd_len = 2;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + 2));
    r.rx = lend<Lease::reply>(reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(refused_address)));
    r.len = 8;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div64;
    r.engine = SpiEngine::dma;
    host_done = false;
    const bool went = !Dma1::start(r);
    const bool ended = went && done_within_ms(5);
    status = Dma1::status();
    const bool high = ThirdPad::read_out() && EndDc::read_out();
    dma_host_live = false;
    Dma1::release();
    return ended && status == spi_dma_fault && high;
}

/// recover() over a command alone on the engines, which holds the D/C low for
/// its whole block: 16 frames at /256 of PB2, 32768 HCLK cycles of wire against
/// the few a read of two latches takes, so the block is in flight when they are
/// read. True when both latches read clear in flight and set after recover().
bool dc_after_recover() {
    (void)Dma1::init(clock);
    Dma1::prime(SpiMode::mode0, SpiClock::div256);
    Dma<1>::open();
    dma_host_live = true;
    ThirdPad::clear();
    EndDc::clear();
    Dma1::Request r{};
    r.cs = ThirdPad::ref();
    r.dc = EndDc::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.cmd_len = 16;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div256;
    r.engine = SpiEngine::dma;
    host_done = false;
    const bool went = !Dma1::start(r);
    const bool low = !ThirdPad::read_out() && !EndDc::read_out();
    const bool in_flight = Dma1::busy();
    (void)Dma1::recover();
    const bool high = ThirdPad::read_out() && EndDc::read_out();
    dma_host_live = false;
    Dma1::release();
    return went && low && in_flight && high;
}

void tf_stalled_txe() {
    third_pad_idle();
    // ---- spi_stalled: the polled wait that runs out ----
    // The engine up and primed for the request's own word - so start()
    // writes nothing on the way in - and THEN SPI1's gate closed under it:
    // every STATR load reads zero, so TXE never comes.
    constexpr uint16_t frames = 16;
    const bool up = Host1::init(clock);
    Host1::prime(SpiMode::mode0, SpiClock::div64);
    fill_pattern(tx_buf, frames, 0x31);
    Host1::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.len = frames;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div64;
    r.engine = SpiEngine::polled;
    S1::bus_clock(false);
    const uint32_t t0 = Ruler::now();
    const bool sync = Host1::start(r);
    const uint32_t wall = Ruler::now() - t0;
    const uint8_t st = Host1::status();
    // The gate still closed: what follows stalls too, a reset opening no gate.
    const uint32_t t_again = Ruler::now();
    const bool sync_again = Host1::start(r);
    const uint32_t wall_again = Ruler::now() - t_again;
    const uint8_t st_again = Host1::status();
    S1::bus_clock(true);
    // SpiHost's polled budget for this request, by its own arithmetic: 16
    // frames of 8 bits at /64 of PB2 (HCLK), twice over, plus 256 polls.
    const uint32_t spins = 2u * frames * 8u * 64u * (SysClock::hz / SysClock::pclk2_hz) + 256u;
    // The gate open again: the same request runs to its end.
    const bool sync2 = Host1::start(r);
    const uint8_t st2 = Host1::status();
    print(serial, "  a polled write of ", frames, " frames with SPI1's gate closed: ",
          sync ? "returned" : "DID NOT RETURN", " with status ", st, " (spi_stalled is ", spi_stalled, ") after ",
          wall, " cycles - ", wall / spins, " a spin over the budget's ", spins, "; the next one, the gate still closed, ",
          st_again, " after ", wall_again, " cycles; the gate open, the same request ",
          st2 == spi_ok ? "spi_ok" : "FAILED", " (", st2, ")", crlf);
    bench.verdict("A POLLED WAIT THAT RUNS OUT returns and ends the transaction spi_stalled once its spin budget "
                  "is spent - at least five cycles a spin, the loop's own five instructions (the cycles a spin "
                  "printed)",
                  up && sync && st == spi_stalled && wall >= spin_min_cycles * spins);
    bench.verdict("A RESET OPENS NO GATE: the next request on the closed gate stalls too, on its own budget",
                  sync_again && st_again == spi_stalled && wall_again >= spin_min_cycles * spins);
    bench.verdict("... and the engine is left where start() is legal: with the gate open the same request "
                  "runs spi_ok",
                  sync2 && st2 == spi_ok);
    Host1::release();

    // ---- THE END OF A FAILED REQUEST: the D/C and the select high ----
    uint8_t st_polled = no_answer;
    uint8_t st_engined = no_answer;
    uint8_t st_fault = no_answer;
    const bool end_polled = dc_after_stall<Host1>(SpiEngine::polled, st_polled);
    const bool end_engined = dc_after_stall<Dma1>(SpiEngine::dma, st_engined);
    const bool end_fault = dc_after_fault(st_fault);
    const bool end_recover = dc_after_recover();
    print(serial, "  a command phase stalled: polled ", st_polled, end_polled ? ", D/C and select high" : ", NOT BOTH HIGH",
          "; ahead of a dma block ", st_engined, end_engined ? ", D/C and select high" : ", NOT BOTH HIGH",
          "; a dma block faulted behind its command phase ", st_fault,
          end_fault ? ", D/C and select high" : ", NOT BOTH HIGH", "; recover() over a command alone in flight",
          end_recover ? ", D/C and select high" : ", NOT LOW THEN HIGH", crlf);
    bench.verdict("A FAILED REQUEST ENDS WITH THE D/C AND THE SELECT HIGH: a command phase stalled on the polled "
                  "engine and in front of a dma block (spi_stalled), and a dma block faulted behind its command "
                  "phase (spi_dma_fault)",
                  end_polled && end_engined && end_fault);
    bench.verdict("... AND SO DOES recover() over a command alone in flight, the case a timed arbiter's spi_timeout "
                  "meets: both latches low while the block runs, both high after",
                  end_recover);
    ThirdPad::release();
    EndDc::release();
    third_pad_idle();

    next_request_with_nothing_called();

    // ---- TXEIE: a transmit-only stream fed by the transmit interrupt ----
    // SPI1 bare, no pad handed over, its CRC unit on: the vector writes the
    // next frame each time TXE rises and silences TXEIE after the last, so
    // the stream is judged by TCRCR - the CRC of every frame the shift
    // register sent - against a bitwise loop over the buffer, and timed:
    // at /64 a frame is 512 core cycles and a handler a small fraction of
    // it, so the frames go out back to back.
    //
    // THE SPAN, DERIVED. A run of N frames is timed from the stamp before
    // TXEIE is set to the wait seeing the vector's last entry, the one that
    // silences TXEIE - taken when the LAST frame moves into the shift
    // register, so the span holds N - 1 frames' time and one fixed path
    // (the enable, the first entry, the first SCK edge, the end's
    // detection). The ruler and SCK share HCLK, so a run of 64 frames lasts
    // 56 frames' time more than a run of 8 - 56 x 512 cycles - when the
    // vector keeps the stream back to back, give or take where each run's
    // two ends fall in the same code: the first SCK edge at most one SCK
    // period late on PB2's divider (64 cycles at /64), and the last entry
    // seen at most one poll turn of the wait after it, itself entered at
    // most one more turn's instruction late - E = 64 + 2 x 25 = 114
    // cycles. THAT WAIT'S TURN, in the release listing on both series'
    // builds: at most six instructions, two taken branches and two loads of
    // SRAM, at most 6 + 2 x 3 + 13 = 25 cycles by done_turn_cycles'
    // arithmetic. A frame the vector fed late shows on the + side.
    //
    // THE SPAN IS JUDGED ON QUIET RUNS (the lengtheners rule): the console
    // drained first, each run started on a fresh tick - a whole millisecond
    // against the stream's 228 us - and the tick and the console's vector
    // counted around it. A run either moved is printed with its figure, not
    // judged, and the stream runs again, four runs at most of each length;
    // the entries and the CRC are judged on every run.
    struct TxeRun {
        uint32_t took = 0;
        uint32_t entries = 0;
        uint32_t ticks = 0;
        uint32_t console = 0;
        uint16_t got = 0;
        bool finished = false;
    };
    const auto txe_run = [](uint16_t frames) {
        TxeRun t{};
        S1::reset();
        (void)S1::configure({.role = SpiRole::host, .clock = SpiClock::div64, .crc = true, .crc_polynomial = 0x07u});
        txe_next = 0;
        txe_entries = 0;
        txe_count = frames;
        txe_mode = true;
        S1::enable();
        Pfic::clear_pending(S1::irq);
        Pfic::enable(S1::irq);
        const uint32_t tick = P::now();
        (void)wait_ticks<P>([tick] { return P::now() != tick; }, 2u);   // a tick that lands anyway is counted below
        const uint32_t console0 = console_entries;
        const TickWitness<P> witness;
        const uint32_t t1 = Ruler::now();
        S1::txe_interrupt(true);
        // On the tick, a poll turn of two loads: 64 frames of 512 cycles
        // are 228 us.
        t.finished = wait_ticks<P>([] { return !txe_mode; }, 2u);
        t.took = Ruler::now() - t1;
        t.ticks = witness.ticks();
        t.console = console_entries - console0;
        // The last frame's own shift, after the span: the CRC wants it out.
        t.finished = wait_ticks<P>([] { return !S1::busy(); }, 1u) && t.finished;
        Pfic::disable(S1::irq);
        txe_mode = false;
        t.entries = txe_entries;
        t.got = S1::tx_crc();
        (void)S1::disable();
        return t;
    };
    S1::bus_clock(true);
    fill_pattern(tx_buf, txe_frames, 0x5C);
    const uint16_t want = crc_frames(0x07u, false, tx_buf, txe_frames);
    const uint16_t want_short = crc_frames(0x07u, false, tx_buf, txe_short_frames);
    const bool drained = brio::console_drain<Ruler, Serial>();
    TxeRun runs[8];
    uint8_t made = 0;
    bool right = true;
    // Up to four runs of `frames` until one is quiet: the quiet one's index,
    // or -1.
    const auto quiet_run = [&](uint16_t frames, uint16_t crc) {
        for (uint8_t k = 0; k < 4u; ++k) {
            const TxeRun t = txe_run(frames);
            runs[made] = t;
            right = right && t.finished && t.entries == frames + 1u && t.got == crc;
            if (drained && t.ticks == 0u && t.console == 0u) {
                return static_cast<int8_t>(made++);
            }
            ++made;
        }
        return static_cast<int8_t>(-1);
    };
    const int8_t long_k = quiet_run(txe_frames, want);
    const int8_t short_k = quiet_run(txe_short_frames, want_short);
    S1::reset();
    S1::bus_clock(false);
    const uint32_t frame_cycles = 8u * 64u * (SysClock::hz / SysClock::pclk2_hz);
    const uint32_t more = (txe_frames - txe_short_frames) * frame_cycles;
    constexpr uint32_t txe_turn_cycles = 6u + 2u * 3u + 13u;
    const uint32_t slack = 64u * (SysClock::hz / SysClock::pclk2_hz) + 2u * txe_turn_cycles;
    const bool quiet = long_k >= 0 && short_k >= 0;
    for (uint8_t k = 0; k < made; ++k) {
        const bool judged = static_cast<int8_t>(k) == long_k || static_cast<int8_t>(k) == short_k;
        print(serial, judged ? "    a quiet run: " : "    a lengthened run, not judged: ", runs[k].entries,
              " entries, TCRCR ", hex(runs[k].got), ", ", runs[k].took, " cycles", crlf);
        if (!judged) {
            print(serial, "      ", runs[k].ticks, " tick(s) and ", runs[k].console, " console entr",
                  runs[k].console == 1u ? "y" : "ies", " inside it", drained ? "" : ", the console not drained", crlf);
        }
    }
    print(serial, "  TXEIE on a host: ", txe_frames, " frames against ", txe_short_frames, " (TCRCR wanted ", hex(want),
          " and ", hex(want_short), ")", crlf);
    bench.verdict("THE TRANSMIT INTERRUPT ON A HOST: one entry a frame and one more to silence it, every frame "
                  "out in order (the CRC unit's sum the buffer's), on every run",
                  right);
    if (quiet) {
        const uint32_t diff = runs[long_k].took - runs[short_k].took;
        print(serial, "  the 56 frames more took ", diff, " cycles against ", more, " (bound ", slack, ")", crlf);
        bench.verdict("... and the stream back to back: on quiet runs, 56 frames more take their 56 frames' time, "
                      "within one SCK period and two poll turns (the derived bound)",
                      diff + slack >= more && diff <= more + slack);
    } else {
        bench.skip("the stream's span: no quiet run of each length in four, a tick or the console's vector inside each");
    }
    host_ready();
}

// ===========================================================================
// v - OVR and its clear, on the resource (z, no wire)
// ===========================================================================
//
// What the resource's two sequences rest on: 20.2.7, "Reading the data register
// followed by the status register will clear this bit". Two frames clocked at
// /32 with nothing read, the first left in the buffer, the second lost; then the
// ways a program goes at the flag. MISO is not read as data. A frame takes 256
// cycles at PB2's 144 MHz and the delay 15 us, 2160 cycles, so both are over when
// the delay ends. Every judged load comes a microsecond after the read before it,
// past the flag's own settling.

/// True when the first frame went; the second is over when the delay ends.
bool two_frames_unread() {
    SpiRegs& regs = S1::regs();
    regs.DATAR = 0x11u;
    const bool went = resource_flag([] { return S1::txe(); });
    regs.DATAR = 0x22u;
    (void)delay_us(clock, 15);
    return went;
}

void tv_overrun() {
    third_pad_idle();
    host_ready();
    Host1::prime(SpiMode::mode0, SpiClock::div32);
    SpiRegs& regs = S1::regs();
    auto settled = [&regs] {
        (void)delay_us(clock, 1);
        return static_cast<uint16_t>(regs.STATR);
    };
    // Every stage's frames went, or a flag judged clear below would be
    // clear for want of a frame.
    bool staged = true;
    // A load that shows the flag, then a read, then two loads.
    staged = two_frames_unread() && staged;
    const uint16_t raised = regs.STATR;
    (void)regs.DATAR;
    const uint16_t shown_read_1 = settled();
    const uint16_t shown_read_2 = settled();
    // 20.2.7's order, no load first: a read, then two loads, then a read again.
    staged = two_frames_unread() && staged;
    (void)regs.DATAR;
    const uint16_t order_1 = settled();
    const uint16_t order_2 = settled();
    (void)regs.DATAR;
    const uint16_t order_read = settled();
    // A zero written to it, which 20.4.3 does not offer.
    staged = two_frames_unread() && staged;
    regs.STATR = static_cast<uint16_t>(~spi_ovr);
    const uint16_t wrote_zero = settled();
    (void)regs.DATAR;
    (void)regs.STATR;
    (void)regs.DATAR;
    const uint16_t after_zero_cleared = settled();
    // The two verbs, each from the standing flags.
    staged = two_frames_unread() && staged;
    S1::clear_overrun();
    const uint16_t verb_clear = settled();
    staged = two_frames_unread() && staged;
    S1::flush_rx();
    const uint16_t verb_flush = settled();
    // The host's polled write: the answers overrun the buffer from the second
    // frame, and its tail leaves neither flag. Sixteen frames at /8.
    fill_pattern(tx_buf, 16, 0x5A);
    const uint8_t write_status = host_xfer(nullptr, 0, tx_buf, nullptr, 16, SpiMode::mode0, SpiClock::div8,
                                           SpiDataSize::bits8, true);
    const uint16_t after_write = settled();
    print(serial, "  two frames unread at /32: STATR ", hex(raised), "; a read after that load, then two loads ",
          hex(shown_read_1), " ", hex(shown_read_2), crlf, "  no load first, a read then two loads ", hex(order_1), " ",
          hex(order_2), ", a read again ", hex(order_read), crlf, "  a zero written to OVR ", hex(wrote_zero),
          ", then the sequence ", hex(after_zero_cleared), crlf, "  clear_overrun() ", hex(verb_clear), ", flush_rx() ",
          hex(verb_flush), crlf, "  a polled write of 16 frames, status ", write_status, ": STATR ", hex(after_write),
          crlf);
    const uint16_t both = spi_ovr | spi_rxne;
    bench.verdict("OVR RISES on a frame completed with one standing unread, the buffer still full",
                  (raised & both) == both);
    bench.verdict("20.2.7'S ORDER CLEARS IT: DATAR takes RXNE down at once, and the STATR load after it still reads OVR "
                  "up and puts it down, the next load reading neither - with a load before DATAR or none",
                  staged && (shown_read_1 & both) == spi_ovr && (shown_read_2 & both) == 0u &&
                      (order_1 & both) == spi_ovr && (order_2 & both) == 0u && (order_read & both) == 0u);
    bench.verdict("A ZERO WRITTEN TO OVR DOES NOTHING: both flags stand, and the sequence then clears them",
                  (wrote_zero & both) == both && (after_zero_cleared & both) == 0u);
    bench.verdict("clear_overrun() and flush_rx() each leave neither flag, from both standing",
                  staged && (verb_clear & both) == 0u && (verb_flush & both) == 0u);
    bench.verdict("the polled write's tail leaves neither flag: sixteen frames, spi_ok",
                  write_status == spi_ok && (after_write & both) == 0u);
    host_ready();
}

// ===========================================================================
// u - a receive channel starved under an engined block: the request ends
// ===========================================================================
//
// THE STAGE, no wire: an engined block on SPI1, its frames clocked out by
// the transmit channel whatever MISO reads, and a memory-to-memory copy
// started on DMA1's channel 1 right after start() returns, at VERY_HIGH -
// the receive channel's own level - and on a lower channel number, which
// wins every arbitration between equal levels (11.2.1). For the copy's
// whole run neither SPI channel gets a beat: the frame standing in the
// transmit buffer is clocked out anyway, its answer lands on the unread one
// before it - OVR, that frame lost (20.2.7) - and the receive channel's
// count can no longer reach zero by frames. A request on the engines is
// ended by that count's completion alone unless something else ends it;
// what the letter judges is that it ENDS, with any status, within the time
// the block takes plus the stall the copy put into it.

/// The copy that starves the SPI channels: DMA1's channel 1, the copy tag's
/// for the whole image (no other owner here names it), at the receive
/// channel's level, its completion asked by busy() with no vector bound.
using Starver = DmaCopyEngine<1, 1>;
static_assert(Starver::channel < S1::dma_rx_channel && Starver::channel < S1::dma_tx_channel,
              "the copy must sit on a LOWER channel than both of SPI1's: at equal levels the "
              "lower number wins (11.2.1)");

/// The block: 1024 frames at /16 of PB2 (9 MHz), 128 HCLK cycles a frame
/// with the data flow kept (20.2.2), 131 072 cycles - 0.91 ms - of wire,
/// long enough that the copy starts well inside it.
constexpr uint16_t starve_frames = 1024;
constexpr SpiClock starve_rate = SpiClock::div16;
constexpr uint32_t starve_frame_cycles = 8u * 16u * (SysClock::hz / SysClock::pclk2_hz);

/// The copy: tx_buf into rx_buf, 256 bytes, which the block does not name
/// (its engines pour their fixed cell and fill their sink). Six cycles a
/// beat whatever the width (docs/ch32vx03/dma.md): 1536 cycles, 12 frames'
/// time at /16 - at least the TWO frames an overrun needs.
constexpr uint32_t starve_copy_bytes = chunk;
static_assert(starve_copy_bytes * 6u >= 2u * starve_frame_cycles,
              "the copy must outlast two frames, or no answer lands on an unread one");

/// One turn of the wait on host_done (wait_until over Ruler): one
/// Ruler::now() - 31 cycles, bench_vx03's "ruler" line on the CH32V203C8T6,
/// 23 on the CH32V303CBT6 - and the flag's load, a subtraction, a compare and
/// two branches, at most six instructions and three cycles more for the
/// taken branch (docs/ch32vx03/platform.md): 40 cycles.
constexpr uint32_t starve_turn_cycles = 31u + 6u + 3u;

/// THE SLACK BEYOND THE REFERENCE AND THE STALL, derived. The staged block
/// and the reference take the same path at both ends, and the wire of the
/// staged one is the reference's plus the stall, which lasts no longer than
/// the copy whose span the letter reads (from just before copy() to the turn
/// that saw busy() false: an upper bound on the copy's real run). What does
/// not cancel between the two readings: a tick's entry in either window (at
/// most two in the staged one, which lasts under 1.5 ms: some 200 cycles
/// each, docs/ch32vx03/i2c.md's figure, as test_vx03_dma_paced weighs it);
/// each end's poll turn (starve_turn_cycles at most, twice); and where the
/// stall falls inside a frame - the transmit side restarts on a frame's edge,
/// one frame at most.
constexpr uint32_t starve_slack_cycles = 2u * 200u + 2u * starve_turn_cycles + starve_frame_cycles;

/// One request on the engines of Dma1, neither buffer named, with or without
/// the copy started right after start() returned: how long from before
/// start() to the turn that saw the receive channel's vector end it (or the
/// 20 ms budget: a block that never ends reads as a wall past every bound),
/// the copy's own span, and what the block and the channels show at the end.
struct StarveRun {
    bool went = false;        ///< start() handed the block to the engines
    bool ended = false;       ///< the receive channel's vector ended it
    bool copied = false;      ///< the copy started and finished
    uint32_t cycles = 0;      ///< start() to the end seen
    uint32_t copy_cycles = 0; ///< copy() to busy() seen false
    uint8_t status = no_answer;
    uint16_t statr = 0;       ///< STATR at the end (or at the budget)
    uint16_t rx_left = 0;     ///< the receive channel's CNTR then
    uint16_t tx_left = 0;     ///< the transmit channel's CNTR then
};

StarveRun starve_run(bool with_copy) {
    StarveRun s{};
    Dma1::Request r{};
    r.cs = {};
    r.len = starve_frames;
    r.mode = SpiMode::mode0;
    r.clock = starve_rate;
    r.bits = SpiDataSize::bits8;
    r.engine = SpiEngine::dma;
    host_done = false;
    console_drain();
    const uint32_t t0 = Ruler::now();
    const bool sync = Dma1::start(r);
    s.went = !sync;
    if (with_copy && s.went) {
        const uint32_t c0 = Ruler::now();
        const bool began = Starver::copy(rx_buf, static_cast<const uint8_t*>(tx_buf), starve_copy_bytes);
        // 1536 cycles of copy; a millisecond allowed, and a copy that never
        // ends reads as not copied.
        const bool over = wait_until<Ruler>([] { return !Starver::busy(); }, 1'000);
        s.copy_cycles = Ruler::now() - c0;
        s.copied = began && over;
    }
    if (s.went) {
        s.ended = wait_until<Ruler>([] { return host_done; }, 20'000);
    }
    s.cycles = Ruler::now() - t0;
    s.statr = S1::status();
    s.rx_left = DmaChannel<1, S1::dma_rx_channel>::remaining();
    s.tx_left = DmaChannel<1, S1::dma_tx_channel>::remaining();
    s.status = (s.ended || sync) ? Dma1::status() : no_answer;
    return s;
}

void print_starve(const char* what, const StarveRun& s) {
    print(serial, "  ", what, ": ", s.ended ? "ended" : "NEVER ENDED", " after ", s.cycles,
          " cycles, status ", s.status, ", STATR ", hex(s.statr), ", receive CNTR ", s.rx_left,
          ", transmit CNTR ", s.tx_left);
    if (s.copy_cycles != 0u) {
        print(serial, "; the copy ", s.copied ? "ran " : "FAILED, ", s.copy_cycles, " cycles");
    }
    print(serial, crlf);
}

void tu_starved() {
    third_pad_idle();
    // The strap looked for first: the probe takes the pads from the host,
    // and the request after the stage must find the block as the stage left
    // it, nothing called.
    const bool strap = pads_linked<MosiPad, MisoPad>();
    third_pad_idle();
    Dma<1>::open();
    dma_host_live = true;
    (void)Dma1::init(clock);
    NssPad::release();   // the select pad stays an input (the header)
    Starver::arm(DmaPriority::very_high, false);
    fill_pattern(tx_buf, chunk, 0x31);

    // THE REFERENCE: the same block with nothing beside it.
    const StarveRun ref = starve_run(false);
    print_starve("the block alone", ref);
    bench.verdict("the reference: 1024 frames at /16 on the engines end spi_ok, no frame lost",
                  ref.went && ref.ended && ref.status == spi_ok && (ref.statr & SpiFlag::overrun) == 0u);

    // THE STAGE.
    const StarveRun st = starve_run(true);
    print_starve("the block with the copy beside it", st);
    const uint32_t bound = ref.cycles + st.copy_cycles + starve_slack_cycles;
    print(serial, "  the bound: the reference ", ref.cycles, " + the copy ", st.copy_cycles,
          " + the slack ", starve_slack_cycles, " = ", bound, " cycles", crlf);
    // A frame lost: OVR up where the block never ended, or the end answering
    // other than spi_ok - whichever way a driver tells it.
    const bool lost = (!st.ended && (st.statr & SpiFlag::overrun) != 0u) ||
                      (st.ended && st.status != spi_ok);
    bench.verdict("THE COPY STARVES THE RECEIVE CHANNEL: an unpaced copy at the same level on a "
                  "lower channel runs whole while the block is on the engines, and a frame of the "
                  "block is lost under it",
                  st.went && st.copied && lost);
    bench.verdict("AND THE REQUEST ENDS, any status, within the reference block's time plus the "
                  "copy's plus the derived slack - an engined request never waits for a count the "
                  "lost frame took away",
                  st.ended && st.cycles <= bound);

    // THE NEXT REQUEST WITH NOTHING CALLED where the block ended - its
    // start() pays the reset the fault owes - and recover() only where it
    // never did (the timed arbiter's verb): a block on the engines, judged by
    // its bytes through the strap where the board has one, by its status
    // alone where it has not.
    const bool recovered = st.ended || Dma1::recover();
    Starver::stop();
    fill_pattern(tx_buf, chunk, 0x47);
    for (uint16_t i = 0; i < chunk; ++i) {
        rx_buf[i] = 0;
    }
    const uint8_t next = dma_xfer(nullptr, 0, tx_buf, rx_buf, chunk, SpiClock::div16, SpiDataSize::bits8, false);
    const bool next_exact = !strap || same(tx_buf, rx_buf, chunk);
    print(serial, "  then ", st.ended ? "nothing called" : (recovered ? "recover()" : "recover() FAILED"),
          ", and 256 bytes on the engines: status ", next,
          strap ? (next_exact ? ", read back exact through the strap" : ", read back WRONG through the strap")
                : ", no strap PA7-PA6: the status alone", crlf);
    bench.verdict("and the next request on the engines runs: spi_ok, its bytes exact where the strap "
                  "carries them back",
                  recovered && next == spi_ok && next_exact);

    dma_host_live = false;
    Dma1::release();
    third_pad_idle();
}

// ===========================================================================
// g - the engine a request names, and what each costs the core (z, no wire)
// ===========================================================================

/// One request through host `H`, on the engine `polled` says, waited out: the
/// receive channel's vector ends one on the engines (the engined hosts' while
/// dma_host_live). The ONE CALL every cost of letter g is timed through, so
/// that its own cycles stand on both sides of a difference and cancel. `went`
/// says whether start() handed it to the engines.
template <typename H>
uint8_t xfer_on(const uint8_t* cmd, uint8_t cmd_len, const uint8_t* tx, uint8_t* rx, uint16_t len,
                SpiClock rate, SpiDataSize bits, bool polled, bool* went = nullptr) {
    typename H::Request r{};
    r.cs = {};
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = len;
    r.mode = SpiMode::mode0;
    r.clock = rate;
    r.bits = bits;
    r.engine = polled ? SpiEngine::polled : SpiEngine::dma;
    host_done = false;
    const bool sync = H::start(r);
    if (went != nullptr) {
        *went = !sync;
    }
    if (sync) {
        return H::status();
    }
    // On the tick, a poll turn of two loads that stands on both sides of
    // every difference: the longest block here, 256 frames at /4, is 57 us,
    // and 32 at /64 of PB1 0.23 ms.
    if (!done_within_ms(10)) {
        (void)H::recover();
        return no_answer;
    }
    return H::status();
}

/// The polled lines' two lengths: the frame their difference, F the wall
/// extrapolated to no frames, the dead bus falling out with the frames.
constexpr uint16_t line_short = 4;
constexpr uint16_t line_long = 12;

/// THE POLL TURN of the host's loops in the release listing (ch32vx03/spi.hpp's
/// poll_write and poll_duplex, each of their waits): five instructions - the
/// load of STATR across the bus, the mask, the branch on it, the budget's
/// decrement and the branch back - two of them taken branches, the second onto
/// the load. At most 5 + 2 x 3 + 1 + 2 = 14 cycles (docs/ch32vx03/platform.md:
/// an instruction a cycle, a taken branch one to three more, and up to two more
/// onto a 32-bit instruction that lies across two words; the load across the
/// bus one more than an instruction, bench_vx03's "the bus's price" line). On
/// SPI1 the read frames this letter prints, code by code, fit a turn of 11
/// cycles on the CH32V203C8T6 and of 9 or 10 on the CH32V303CBT6 - 9 with the
/// poll on a word boundary, 10 with its load across two, in images of one
/// source whose loops are the same instructions at the two placements - and
/// of 12 there with the core's branch prediction off (docs/ch32vx03/spi.md,
/// "Bench findings"). The 14 is the V4B's worst case, taken for both cores:
/// the V4F's own figures on that page make the turn 10 at most, so on the
/// CH32V303 the slack below stands on a turn four cycles longer than its
/// loops take.
constexpr uint32_t poll_turn_cycles = 5u + 2u * 3u + 1u + 2u;

/// A POLLED READING ENDS ON A SAMPLE. A polled request returns at the first
/// poll of its last wait at or after the flag, so its reading lies between the
/// straight line F + n x frame and one poll turn above it; and the loop's
/// closing branch, taken at every frame but the last, costs a short line and a
/// long one differently by at most a taken branch's three cycles. Which sample
/// catches the flag moves with the length, the code and the image's layout:
/// one source built as two images prints two tables.
constexpr uint32_t reading_late_cycles = poll_turn_cycles + 3u;

/// How far under the arithmetic's count the walk starts and how far over it
/// goes. A walk that finds its length at the first one it tries has not shown
/// it the fewest, and one that finds none has no length: both fail the
/// verdict, so the reach only has to exceed the slack walk_slack() answers on
/// the figures these parts read - four frames at most, a write at /2 whose
/// frame reads 14.6 cycles and more, walked to 26 frames and fewer.
constexpr uint16_t walk_reach = 8;

/**
 * THE WALK'S BOUND, derived. The arithmetic draws its line through two
 * readings, at line_short and line_long frames; the walk reads a third at its
 * own length w, and each of the three lies in [line, line + reading_late_cycles).
 * Against the line through the first two, the third is then off by less than
 * reading_late_cycles x max(1, r), r = (w - line_short) / (line_long - line_short)
 * past the long length and (line_long - w) / (line_long - line_short) under
 * the short one: between the two lengths the three errors amount to one
 * reading's, and outside them the first two are levered by the distance to
 * the far one. The frame x10 is
 * truncated to a tenth of a cycle, which lowers the line by under w tenths at
 * w frames. The walk stops at the first length whose reading reaches E, so that
 * length and the arithmetic's ceil are both within a frame of where the line
 * crosses E, give or take that offset in frames:
 *
 *   |walked - calc| <= 1 + (reading_late_cycles x max(1, r) + w / 10) / frame
 *
 * A read at /4 keeps one frame of it and a read at /2 one or two (a frame
 * there is 25 cycles and more, the walked length within a few frames of
 * line_long); a write at /2, 16 cycles a frame walked to twice line_long,
 * two to four.
 *
 * WHAT THIS VERDICT JUDGES, AND WHAT IT CANNOT: E, F and the frame stand on
 * both sides of it - the arithmetic is drawn from them and the walk stops
 * against the same E - so an engine, a loop or a fixed part slower by any
 * amount moves both alike and leaves it green. It judges that the polled
 * line is straight from its two readings to where it crosses E, and
 * nothing of any cost. The costs are the next two verdicts'
 * (costs_in_listing(), frames_in_listing()).
 */
constexpr uint16_t walk_slack(uint16_t walked, uint32_t frame_x10) {
    if (frame_x10 == 0u) {
        return 0;
    }
    const uint32_t span = line_long - line_short;
    const uint32_t lever = walked > line_long    ? static_cast<uint32_t>(walked) - line_short
                           : walked < line_short ? static_cast<uint32_t>(line_long) - walked
                                                 : span;
    const uint32_t off_x10 = (reading_late_cycles * 10u * lever + span - 1u) / span + walked;
    return static_cast<uint16_t>(1u + off_x10 / frame_x10);
}

/// One code's figures: each loop's frame x10 and its fixed part F, and the
/// length from which the engines cost the core fewer cycles,
/// ceil((E - F) / frame), at least one.
struct RungCosts {
    uint32_t read_frame_x10 = 0, read_fixed = 0, write_frame_x10 = 0, write_fixed = 0;
    uint16_t from_read = 0, from_write = 0;
};

/// WHAT EACH ENGINE COSTS THE CORE on one engined host, every figure through
/// xfer_on<H>, the best of five: E, the engines' fixed cost for a read and for
/// a write (a request of 256 and of 32 byte frames at /4, the frame their
/// difference over 224, E the 32-frame request less its frames); each code's
/// RungCosts; and the length walked at three shapes - a read at /4 and at /2, a
/// write at /2 - the fewest frames whose polled line costs at least E, from
/// walk_reach under the arithmetic's count, with the slack walk_slack() gives
/// each; `fewest` is false where the walk found no length, or found it at the
/// first one it tried above one frame, which shows no shorter one below E.
struct EngineCosts {
    uint32_t e_read = 0, e_write = 0, block_frame_x10 = 0;
    RungCosts rung[8];
    uint16_t walked[3] = {};
    uint16_t calc[3] = {};
    uint16_t slack[3] = {};
    bool fewest[3] = {};
};

constexpr uint32_t ceil_frames(uint32_t e, uint32_t f, uint32_t frame_x10) {
    if (frame_x10 == 0u || e <= f) {
        return 1u;
    }
    const uint32_t n = ((e - f) * 10u + frame_x10 - 1u) / frame_x10;
    return n > 1u ? n : 1u;
}

/**
 * THE COST GUARD: the engines' fixed cost and the loops' frames judged
 * against counts drawn over the release listing, as test_vx03_rubato draws
 * its paths' and with its cost model - an instruction one cycle, a load or a
 * taken branch two, a call or a return three, the trap's entry 16 and its
 * MRET 25 with the hardware prologue (docs/ch32vx03/platform.md), 19 and 32
 * without it (that suite's comment) - and a fifth of the count as the
 * margin: a cost a fifth over its count is a finding, and this is where it
 * goes red.
 *
 * E, SPI1's host through xfer_on<Dma1>, between the two reads of the ruler.
 * The block's 32 frames are the wire's and leave with them; what stays:
 *
 *                                        CH32V203          CH32V303
 *   THE LAUNCH, from the first read's
 *   return to the store that raises both
 *   requests (engine_requests(true,
 *   true)): the lambda's arguments, the
 *   wrapper and its Request cleared and
 *   filled, start() with its busy check,
 *   the word compared and found applied,
 *   both channels programmed and counted
 *   as bus masters under their two
 *   masked windows - a read                  349               467
 *   (instructions; loads; taken; calls
 *   and returns)                       (268; 36; 21; 12) (361; 48; 26; 16)
 *   a write, its receive channel onto
 *   the sink                                 353               453
 *   THE TRAP: entry and MRET            16 + 25 (19 + 32 without the prologue)
 *   THE RECEIVE CHANNEL'S HANDLER, from
 *   the vector to its MRET: the entry
 *   counted, the flags read and cleared,
 *   finish_dma() - the requests down,
 *   both engines completed and counted
 *   out -, the end's stamp, host_done        151               161
 *   (instructions; loads; taken; calls
 *   and returns)                       (100; 22; 13; 8)  (105; 23; 13; 10)
 *   the same handler saving its
 *   registers in software                    199               264
 *   THE TAIL: the wait's poll that finds
 *   host_done, its return, the status,
 *   the wrapper's epilogue and one whole
 *   read of the ruler                         58                60
 *   that poll up to one turn late (six
 *   instructions, two loads, a taken
 *   branch)                                    9                 9
 *   the controller's two beats outside
 *   the frames, the first sent and the
 *   last stored, six cycles each
 *   (docs/ch32vx03/dma.md)                    12                12
 *                                            ---               ---
 *   a read, a write                       620, 624          750, 736
 *   with the fifth                        744, 748          900, 883
 *   in software                           678, 682          863, 849
 *   with the fifth                        813, 818         1035, 1018
 *
 * The CH32V303's column is the count of its one-image build, a cycle over
 * the two-image build's in the launch and in the handler. The CH32V203's
 * launch and handler count the same in its two images that carry this
 * letter, and its tail is the 32 KB tier's image's, where the wait is
 * compiled into a helper: a cycle over the other image's 56 and a turn of
 * 10. The listings counted: test_vx03_spi-2.lst of the CH32V203C8 and
 * test_vx03_spi-4.lst of the CH32V203C6, test_vx03_spi-1.lst of the
 * CH32V303CB and test_vx03_spi.lst of the CH32V303VC, and the CH32V203C8's
 * and the CH32V303CB's images built without the hardware prologue for the
 * handler's second figure. The letter reads 601 to 614 cycles on the
 * CH32V203C8T6 and 645 to 689 on the two CH32V303 (docs/ch32vx03/spi.md),
 * so the bound sees an engine slower by some 135 cycles on the first, a
 * fifth, and by 210 to 240 on the second, a third: there the model prices
 * the taken branches dearer than the core's predictor makes them.
 *
 * THE LOOPS' FRAMES (ch32vx03/spi.hpp's poll_duplex and poll_write, the same
 * instructions on both parts). A polled read keeps one frame in flight: the
 * next goes out only after the last came in, so a frame is never shorter
 * than its wire, and what it adds - the dead bus - is at most the loop's
 * turn with no wait and one turn of the poll that sees the flag late: twelve
 * instructions with three loads and two taken branches, 17, and five with a
 * load and two taken, 8; 25, and 30 with the fifth. A polled write refills
 * the buffer a frame ahead, so its frame is the wire's own wherever the
 * loop's period fits a frame: nine instructions with two loads and two
 * taken, 13, and a poll turn, 21, 25 with the fifth - under the 32 cycles
 * of /4 and of every slower code, and the bound itself at /2, whose wire is
 * 16. Each frame printed is the difference of two readings over the frames
 * between them, each reading up to reading_late_cycles late, and the
 * division truncates: reading_late_cycles x 10 / 8 tenths and one,
 * frame_reading_x10. The letter reads a dead bus of 8.5 to 23.3 cycles and
 * a written frame within 2.2 cycles of its wire at every code, so the
 * read's bound sees a loop some nine cycles a frame slower at its worst
 * code - a call a frame, a second wait - and the write's a loop whose
 * period passes 27 cycles at /2 or no longer keeps the wire at /4.
 *
 * SPI2's figures are printed and not judged: its registers answer across a
 * bus at half of HCLK, an access taking whole periods of it, and no count
 * is drawn for that.
 */
#if defined(BRIO_CH32_HPE) && BRIO_CH32_HPE
constexpr bool hpe_build = true;
#else
constexpr bool hpe_build = false;
#endif
constexpr bool fpu_part = device::has_fpu;
constexpr uint32_t with_fifth(uint32_t count) { return count + count / 5u; }
constexpr uint32_t e_launch_read = fpu_part ? 467u : 349u;
constexpr uint32_t e_launch_write = fpu_part ? 453u : 353u;
constexpr uint32_t e_trap = hpe_build ? 16u + 25u : 19u + 32u;
constexpr uint32_t e_handler = hpe_build ? (fpu_part ? 161u : 151u) : (fpu_part ? 264u : 199u);
constexpr uint32_t e_tail = (fpu_part ? 60u : 58u) + 9u;
constexpr uint32_t e_beats = 2u * 6u;
constexpr uint32_t e_read_most = with_fifth(e_launch_read + e_trap + e_handler + e_tail + e_beats);
constexpr uint32_t e_write_most = with_fifth(e_launch_write + e_trap + e_handler + e_tail + e_beats);
static_assert(!hpe_build || fpu_part || (e_read_most == 744u && e_write_most == 748u));
static_assert(!hpe_build || !fpu_part || (e_read_most == 900u && e_write_most == 883u));

constexpr uint32_t read_dead_most = with_fifth((12u + 3u + 2u) + (5u + 1u + 2u));
constexpr uint32_t write_turn_most = with_fifth((9u + 2u + 2u) + (5u + 1u + 2u));
constexpr uint32_t frame_reading_x10 =
    (reading_late_cycles * 10u + (line_long - line_short) - 1u) / (line_long - line_short) + 1u;
static_assert(read_dead_most == 30u && write_turn_most == 25u && frame_reading_x10 == 23u);

/// The engines' fixed cost, a read's and a write's, each measured and under
/// its count with the fifth.
bool costs_in_listing(const EngineCosts& c) {
    return c.e_read != 0u && c.e_read <= e_read_most && c.e_write != 0u && c.e_write <= e_write_most;
}

/// SPI1's polled frames at the eight codes (PB2 = HCLK: a byte frame 16 << code
/// cycles of wire), each inside the bounds above.
bool frames_in_listing(const EngineCosts& c) {
    for (uint8_t code = 0; code < 8u; ++code) {
        const RungCosts& k = c.rung[code];
        const uint32_t wire = 16UL << code;
        const uint32_t least = wire * 10u - frame_reading_x10;
        const uint32_t own = wire > write_turn_most ? wire : write_turn_most;
        if (k.read_frame_x10 < least || k.read_frame_x10 > (wire + read_dead_most) * 10u + frame_reading_x10 ||
            k.write_frame_x10 < least || k.write_frame_x10 > own * 10u + frame_reading_x10) {
            return false;
        }
    }
    return true;
}

template <typename H>
EngineCosts measure_costs() {
    EngineCosts c{};
    auto best = [](uint16_t n, SpiClock rate, bool read, bool polled) {
        uint32_t least = 0xFFFF'FFFFUL;
        for (uint8_t k = 0; k < 5u; ++k) {
            const uint32_t t0 = Ruler::now();
            (void)xfer_on<H>(nullptr, 0, tx_buf, read ? rx_buf : nullptr, n, rate, SpiDataSize::bits8, polled);
            const uint32_t took = Ruler::now() - t0;
            least = took < least ? took : least;
        }
        return least;
    };
    auto fixed_part = [&](bool read) {
        const uint32_t big = best(256, SpiClock::div4, read, false);
        const uint32_t small = best(32, SpiClock::div4, read, false);
        const uint32_t frame_x10 = big > small ? (big - small) * 10u / 224u : 0u;
        const uint32_t wire = 32u * frame_x10 / 10u;
        if (read) {
            c.block_frame_x10 = frame_x10;
        }
        return small > wire ? small - wire : 0u;
    };
    c.e_read = fixed_part(true);
    c.e_write = fixed_part(false);
    auto line = [&](SpiClock rate, bool read, uint32_t& frame_x10, uint32_t& fixed) {
        const uint32_t p4 = best(line_short, rate, read, true);
        const uint32_t p12 = best(line_long, rate, read, true);
        frame_x10 = p12 > p4 ? (p12 - p4) * 10u / (line_long - line_short) : 0u;
        const uint32_t frames4 = line_short * frame_x10 / 10u;
        fixed = p4 > frames4 ? p4 - frames4 : 0u;
    };
    for (uint8_t code = 0; code < 8u; ++code) {
        RungCosts& k = c.rung[code];
        const SpiClock rate = static_cast<SpiClock>(code);
        line(rate, true, k.read_frame_x10, k.read_fixed);
        line(rate, false, k.write_frame_x10, k.write_fixed);
        k.from_read = static_cast<uint16_t>(ceil_frames(c.e_read, k.read_fixed, k.read_frame_x10));
        k.from_write = static_cast<uint16_t>(ceil_frames(c.e_write, k.write_fixed, k.write_frame_x10));
    }
    c.calc[0] = c.rung[1].from_read;
    c.calc[1] = c.rung[0].from_read;
    c.calc[2] = c.rung[0].from_write;
    const SpiClock shape_rate[3] = {SpiClock::div4, SpiClock::div2, SpiClock::div2};
    const uint32_t shape_e[3] = {c.e_read, c.e_read, c.e_write};
    const uint32_t shape_frame_x10[3] = {c.rung[1].read_frame_x10, c.rung[0].read_frame_x10,
                                         c.rung[0].write_frame_x10};
    for (uint8_t k = 0; k < 3u; ++k) {
        const uint16_t from =
            c.calc[k] > walk_reach ? static_cast<uint16_t>(c.calc[k] - walk_reach) : uint16_t{1};
        for (uint16_t n = from; n <= c.calc[k] + walk_reach && c.walked[k] == 0u; ++n) {
            if (best(n, shape_rate[k], k != 2u, true) >= shape_e[k]) {
                c.walked[k] = n;
            }
        }
        // The fewest only where the length under it was read below E, or
        // there is none under it.
        c.fewest[k] = c.walked[k] != 0u && (c.walked[k] > from || from == 1u);
        c.slack[k] = walk_slack(c.walked[k], shape_frame_x10[k]);
    }
    return c;
}

void print_costs(const EngineCosts& c) {
    print(serial, "    E (the engines' fixed cost, /4): a read ", c.e_read, " cycles, a write ", c.e_write,
          "; a frame inside the block ", c.block_frame_x10 / 10u, ".", c.block_frame_x10 % 10u, crlf,
          "    each code: a frame x10 / F / the engines cost less from, a read; the same, a write", crlf);
    for (uint8_t code = 0; code < 8u; ++code) {
        const RungCosts& k = c.rung[code];
        print(serial, "      /", spi_division(static_cast<SpiClock>(code)), ": ", k.read_frame_x10, " / ", k.read_fixed,
              " / ", k.from_read, " frames; ", k.write_frame_x10, " / ", k.write_fixed, " / ", k.from_write, " frames",
              crlf);
    }
    print(serial, "    that length walked / the arithmetic (the frames a poll turn allows between them): read /4 ",
          c.walked[0], "/", c.calc[0], " (", c.slack[0], "), read /2 ", c.walked[1], "/", c.calc[1], " (", c.slack[1],
          "), written /2 ", c.walked[2], "/", c.calc[2], " (", c.slack[2], ")", crlf);
}

/// D/C's pad in this letter: a latch while it is a floating input, and
/// TIM2's channel 1 under the partial remap while it is an output (letter a's
/// counter on PB3 beside it, its count captured at D/C's edge).
using DcPad = Pin<'A', 15>;

/// A request the host must refuse: start() true, spi_rejected, the select's and
/// D/C's latches where they stood, CTLR1 as primed, no frame clocked, no request
/// raised, no channel interrupt. `r` asks for mode 3 and /8 over a block primed
/// at mode 0 and /64, so a run of it would rewrite the word.
template <typename H>
bool refused_untouched(const char* what, const typename H::Request& r) {
    H::prime(SpiMode::mode0, SpiClock::div64);
    ThirdPad::clear();
    DcPad::clear();
    const uint16_t word = S1::regs().CTLR1;
    spi1_dma_entries = 0;
    const bool sync = H::start(r);
    const uint8_t st = H::status();
    const bool untouched = !ThirdPad::read_out() && !DcPad::read_out() && S1::regs().CTLR1 == word;
    const bool quiet = !S1::busy() && !S1::rxne() && !H::busy() &&
                       (S1::regs().CTLR2 & (spi_txdmaen | spi_rxdmaen)) == 0u && spi1_dma_entries == 0u;
    const bool ok = sync && st == spi_rejected && untouched && quiet;
    print(serial, "    ", what, ": status ", st, ok ? "" : " - NOT REFUSED CLEAN", crlf);
    return ok;
}

/// What a request refused on `H` must have left: the next dma read exact, MISO
/// held low, on the engines. 16 frames at /64 of PB2, 8192 cycles, a tick and the
/// vector beside them: done_within_ms(5) in next_read.
bool next_exact() {
    bool went = false;
    const uint8_t got = next_read<Dma1>(16, SpiMode::mode0, SpiClock::div64, false, went);
    return got == spi_ok && went && all_bytes(rx_buf, 16, 0x00u);
}

/// What a timer saw of D/C and SCK in one request on the second column's
/// engined host: the SCK count at D/C's edge of that polarity, the count at the
/// end, whether the edge came, whether the engines took it.
struct DcSeen {
    uint8_t status = no_answer;
    bool went = false;
    bool edge = false;
    uint32_t at_edge = 0;
    uint32_t total = 0;
    uint32_t entries = 0;
};

DcSeen dc_run(const uint8_t* cmd, uint8_t cmd_len, const uint8_t* tx, uint16_t len, SpiClock rate, SpiDataSize bits,
              SpiEngine engine, TimCapturePolarity polarity) {
    (void)SckCounter::capture_channel(0, {.select = TimChannelSelect::direct,
                                          .polarity = polarity,
                                          .prescaler = TimCapturePrescaler::every,
                                          .filter = 0,
                                          .enable = true});
    DcPad::output(true);   // high before the request, as a bus idles it
    MovedDma::prime(SpiMode::mode0, rate, bits);
    SckCounter::set_count(0);
    SckCounter::clear_flags(SckCounter::compare_flag(0));
    MovedDma::Request r{};
    r.dc = DcPad::ref();
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = cmd_len;
    r.tx = lend<Lease::reply>(tx);
    r.len = len;
    r.mode = SpiMode::mode0;
    r.clock = rate;
    r.bits = bits;
    r.engine = engine;
    DcSeen d{};
    spi1_dma_entries = 0;
    host_done = false;
    d.went = !MovedDma::start(r);
    if (d.went) {
        (void)done_within_ms(5);
    }
    d.status = MovedDma::status();
    d.edge = (SckCounter::flags() & SckCounter::compare_flag(0)) != 0u;
    d.at_edge = SckCounter::compare(0);
    d.total = SckCounter::count();
    d.entries = spi1_dma_entries;
    return d;
}

void print_dc(const char* what, const DcSeen& d) {
    print(serial, "    ", what, ": status ", d.status, d.went ? ", the engines" : ", inside start()", ", ", d.entries,
          " channel interrupt(s), SCK edges at D/C's edge ", d.edge ? d.at_edge : 0xFFFFu, ", in all ", d.total, crlf);
}

void tg_two_ways() {
    third_pad_idle();
    DcPad::release();
    // ---- THE REFUSAL: a dma request on the engineless host ----
    // The select is PA8, the strap node's third pad, a floating input for
    // the whole letter: a store to its output latch drives nothing, and the
    // latch, left LOW, is the witness - a transaction ends with the select
    // released, the latch high. The block primed at mode 0 and /64 first;
    // the request asks for mode 3, /8 and 16-bit frames, so a run of it
    // would rewrite CTLR1.
    (void)Host1::init(clock);
    NssPad::release();
    Host1::prime(SpiMode::mode0, SpiClock::div64);
    ThirdPad::clear();
    const uint16_t ctlr1_before = S1::regs().CTLR1;
    Host1::Request r{};
    r.cs = ThirdPad::ref();
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.rx = lend<Lease::reply>(rx_buf);
    r.len = 16;
    r.mode = SpiMode::mode3;
    r.clock = SpiClock::div8;
    r.bits = SpiDataSize::bits16;
    r.engine = SpiEngine::dma;
    const bool refused_sync = Host1::start(r);
    const uint8_t refused_status = Host1::status();
    const bool latch_untouched = !ThirdPad::read_out();
    const bool ctlr1_untouched = S1::regs().CTLR1 == ctlr1_before;
    const bool idle = !S1::busy() && !S1::rxne();
    r.engine = SpiEngine::polled;
    const bool polled_sync = Host1::start(r);
    const uint8_t polled_status = Host1::status();
    const bool polled_ran = ThirdPad::read_out() && S1::mode() == SpiMode::mode3;
    ThirdPad::release();
    print(serial, "  the engineless host (has_dma ", Host1::has_dma ? "true" : "false",
          "): a dma request answered ", refused_sync ? "at once" : "LATER", " with status ", refused_status,
          " (spi_rejected is ", spi_rejected, "), the select's latch ", latch_untouched ? "untouched" : "MOVED",
          ", CTLR1 ", ctlr1_untouched ? "unchanged" : "REWRITTEN", "; the same request polled ", polled_status,
          crlf);
    bench.verdict("A HOST WITH NO ENGINES REFUSES a dma request - start() true at once, spi_rejected, the select, the "
                  "block and the bus untouched",
                  !Host1::has_dma && refused_sync && refused_status == spi_rejected && latch_untouched &&
                      ctlr1_untouched && idle);
    bench.verdict("... and runs the same request polled, spi_ok, the select framing it and the block at its mode",
                  polled_sync && polled_status == spi_ok && polled_ran);
    Host1::release();

    // ---- SpiEngine::dma MEANS DMA AT THE SHORTEST LENGTH ----
    // One frame read and one written, at /2, /4 and /16 of PB2, where the loop
    // costs the core far less than the engines (the figures below): start()
    // false, one channel interrupt the end, a read exact at both levels of the
    // port-held MISO. Each bound: a frame at /16 is 128 cycles, so 5 ms is a
    // tick and the vector many times over (next_read).
    Dma<1>::open();
    dma_host_live = true;
    (void)Dma1::init(clock);
    NssPad::release();
    MosiPad::release();
    fill_pattern(tx_buf, chunk, 0x47);
    constexpr SpiClock one_frame_rates[3] = {SpiClock::div2, SpiClock::div4, SpiClock::div16};
    uint8_t one_right = 0;
    for (uint8_t k = 0; k < 3u; ++k) {
        const SpiClock rate = one_frame_rates[k];
        for (uint8_t level = 0; level < 2u; ++level) {
            miso_level(level != 0u);
            bool went = false;
            spi1_dma_entries = 0;
            const uint8_t st = next_read<Dma1>(1, SpiMode::mode0, rate, false, went);
            const uint32_t entries = spi1_dma_entries;
            const uint8_t got = rx_buf[0];
            if (st == spi_ok && went && entries == 1u && got == (level != 0u ? 0xFFu : 0x00u)) {
                ++one_right;
            } else {
                print(serial, "    one frame read at /", spi_division(rate), ": status ", st, went ? ", engines" : ", inside start()",
                      ", ", entries, " channel interrupt(s), read ", hex(got), crlf);
            }
        }
        bool went = false;
        spi1_dma_entries = 0;
        const uint8_t st = xfer_on<Dma1>(nullptr, 0, tx_buf, nullptr, 1, rate, SpiDataSize::bits8, false, &went);
        const uint32_t entries = spi1_dma_entries;
        if (st == spi_ok && went && entries == 1u) {
            ++one_right;
        } else {
            print(serial, "    one frame written at /", spi_division(rate), ": status ", st, went ? ", engines" : ", inside start()",
                  ", ", entries, " channel interrupt(s)", crlf);
        }
    }
    print(serial, "  one frame named dma at /2, /4 and /16, read at both MISO levels and written: ", one_right, " of 9 on the engines, exact",
          crlf);
    bench.verdict("SpiEngine::dma MEANS DMA AT ONE FRAME: at /2, /4 and /16, read and written, start() false, one channel "
                  "interrupt the end, spi_ok, the frame read exact",
                  one_right == 9u);

    // ---- WHAT THE ENGINES CANNOT CARRY IS REFUSED ----
    print(serial, "  the refusals, each from mode 0 at /64 with the request at mode 3 and /8:", crlf);
    miso_level(false);
    bool refusals = true;
    bool nexts = true;
    Dma1::Request q{};
    q.cs = ThirdPad::ref();
    q.dc = DcPad::ref();
    q.mode = SpiMode::mode3;
    q.clock = SpiClock::div8;
    q.bits = SpiDataSize::bits16;
    q.engine = SpiEngine::dma;
    q.len = 16;
    q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf) + 1);
    q.rx = lend<Lease::reply>(rx_buf);
    refusals = refused_untouched<Dma1>("16-bit frames, the out buffer odd", q) && refusals;
    nexts = next_exact() && nexts;
    q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    q.rx = lend<Lease::reply>(rx_buf + 1);
    refusals = refused_untouched<Dma1>("16-bit frames, the in buffer odd", q) && refusals;
    nexts = next_exact() && nexts;
    q.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    q.len = 0;
    q.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf) + 1);
    q.cmd_len = 8;
    refusals = refused_untouched<Dma1>("16-bit frames, a command alone at an odd address", q) && refusals;
    nexts = next_exact() && nexts;
    // THE ONE BUSY CHECK, the host's own block in flight (docs/design/spi-bus.md,
    // "One busy check, before anything moves"): sixteen frames at /256, 32768
    // cycles of wire, on the engines; a request naming either engine started
    // behind it is refused with the select's and the D/C's latches and CTLR1
    // unmoved, and the block goes on to its end, spi_ok.
    q.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
    q.cmd_len = 0;
    q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    q.rx = lend<Lease::reply>(rx_buf);
    q.len = 16;
    q.bits = SpiDataSize::bits8;
    Dma1::Request running{};
    running.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    running.rx = lend<Lease::reply>(rx_buf);
    running.len = 16;
    running.mode = SpiMode::mode0;
    running.clock = SpiClock::div256;
    running.engine = SpiEngine::dma;
    Dma1::prime(SpiMode::mode0, SpiClock::div256);
    host_done = false;
    const bool went = !Dma1::start(running);
    ThirdPad::clear();
    DcPad::clear();
    const uint16_t running_word = S1::regs().CTLR1;
    // The refusal is start()'s returned value alone (util/spi_bus.hpp's SpiStart).
    const SpiStart dma_answer = Dma1::start(q);
    const bool refused_dma = dma_answer.ended;
    const uint8_t st_refused_dma = dma_answer.status;
    q.engine = SpiEngine::polled;
    const SpiStart polled_answer = Dma1::start(q);
    const bool refused_polled = polled_answer.ended;
    const uint8_t st_refused_polled = polled_answer.status;
    q.engine = SpiEngine::dma;
    const bool still = Dma1::busy() && !ThirdPad::read_out() && !DcPad::read_out() &&
                       S1::regs().CTLR1 == running_word;
    const bool ended = done_within_ms(5);
    const uint8_t st_running = Dma1::status();
    const bool busy_refused = went && refused_dma && st_refused_dma == spi_rejected && refused_polled &&
                              st_refused_polled == spi_rejected && still && ended && st_running == spi_ok;
    print(serial, "    a block of the host's own in flight: a dma request ", st_refused_dma, ", a polled one ",
          st_refused_polled, ", the latches and CTLR1 ", still ? "unmoved" : "MOVED", ", the block's own end ", st_running,
          crlf);
    refusals = busy_refused && refusals;
    nexts = next_exact() && nexts;
    // A REFUSAL IS NEVER READ AS spi_ok (util/test_spi_refusal.hpp): 64 leads of
    // 8 frames at /16 on the engines (1024 HCLK cycles of wire, tens of calls of
    // some tens of cycles each), each overrun by polled two-frame requests until
    // one starts after its end. The stage is met at least once every 64 rounds: the helper
    // sweeps the calls' phase (util/test_spi_refusal.hpp).
    {
        Dma1::Request lead = running;
        lead.len = 8;
        lead.clock = SpiClock::div16;
        Dma1::Request over = running;
        static uint8_t over_rx[2];
        over.rx = lend<Lease::reply>(static_cast<uint8_t*>(over_rx));
        over.len = 2;
        over.engine = SpiEngine::polled;
        const SpiRefusalTally t =
            spi_refusal_stage<Dma1, Ruler>(lead, over, host_done, over_rx, 2, 64);
        print(serial, "    64 leads: ", t.refusals, " refused, ", t.ran, " ran after the lead, ", t.lies,
              " answered spi_ok with nothing received, ", t.wrong, " other faults, leads ended spi_ok ", t.leads_ok, " of ", t.leads_seen, " read",
              "; the lead's end beside a refused call in ", t.staged, " rounds", crlf);
        bench.verdict("A REFUSAL IS NEVER READ AS spi_ok: every request over a lead on the engines is answered "
                      "spi_rejected inside start(), or runs once the lead has ended; every lead whose own status could be read ended spi_ok",
                      t.lies == 0u && t.wrong == 0u && t.refusals != 0u && t.leads_ok == t.leads_seen);
        bench.verdict("the stage: the lead's end landed beside a refused call in at least one of 64 rounds",
                      t.staged != 0u);
    }
    // On the CH32V303's DMA1 a span across 64 KB (11.2.3's note (1)). The real
    // run is in flash across 0x0801 0000, which every CH32V303's window (128 KB
    // at least) carries past the image's own bytes wherever the image ends; the
    // in side's run straddles 0x2001 0000 - the SRAM's end on the 64 KB parts,
    // past it on the CH32V303CB's 32 KB - refused before anything is written
    // or read. On the spans that end on the boundary or start on it nothing is
    // refused.
    if constexpr (DmaRxEngine<1, S1::dma_rx_channel>::bounded_to_64k) {
        const auto* const flash_top = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(0x0801'0000UL));
        q.tx = lend<Lease::reply>(flash_top - 16);
        q.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
        q.len = 32;
        refusals = refused_untouched<Dma1>("a byte run across 64 KB, the out buffer", q) && refusals;
        nexts = next_exact() && nexts;
        q.len = 17;
        refusals = refused_untouched<Dma1>("one byte past the boundary", q) && refusals;
        nexts = next_exact() && nexts;
        q.bits = SpiDataSize::bits16;
        q.len = 9;
        refusals = refused_untouched<Dma1>("a half-word run across 64 KB, one half-word past it", q) && refusals;
        nexts = next_exact() && nexts;
        q.bits = SpiDataSize::bits8;
        q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(nullptr));
        q.rx = lend<Lease::reply>(reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(0x2001'0000UL - 16UL)));
        q.len = 32;
        refusals = refused_untouched<Dma1>("a byte run across 64 KB, the in buffer", q) && refusals;
        nexts = next_exact() && nexts;
        bool below = false, above = false, wide_below = false;
        const uint8_t st_below = xfer_on<Dma1>(nullptr, 0, flash_top - 16, nullptr, 16, SpiClock::div64, SpiDataSize::bits8,
                                               false, &below);
        const uint8_t st_above = xfer_on<Dma1>(nullptr, 0, flash_top, nullptr, 16, SpiClock::div64, SpiDataSize::bits8,
                                               false, &above);
        const uint8_t st_wide = xfer_on<Dma1>(nullptr, 0, flash_top - 16, nullptr, 8, SpiClock::div64, SpiDataSize::bits16,
                                              false, &wide_below);
        print(serial, "    runs ending on the boundary and starting on it, bytes, and half-words ending on it: status ", st_below,
              ", ", st_above, ", ", st_wide, crlf);
        bench.verdict("ONE SIDE OF THE BOUNDARY IS CARRIED: a run ending at 0x0800 FFFF and one starting at 0x0801 0000, on the "
                      "engines, spi_ok",
                      below && above && wide_below && st_below == spi_ok && st_above == spi_ok && st_wide == spi_ok);
        if constexpr (pair_spi == 3u) {
            // DMA2 has no such restriction (11.2.3's note (3)): the same run on
            // SPI3's channels, the pair's select held high so that a far
            // client hears nothing of it.
            Dma1::release();
            dma_host_live = false;
            pair_dma_live = true;
            PairNss::output(true);
            (void)PairDma::init(clock);
            bool crossed = false;
            const uint8_t st_cross = xfer_on<PairDma>(nullptr, 0, flash_top - 16, nullptr, 32, SpiClock::div64,
                                                      SpiDataSize::bits8, false, &crossed);
            PairDma::release();
            PairNss::release();
            pair_dma_live = false;
            print(serial, "    the same byte run on DMA2, SPI3's channels: status ", st_cross, crlf);
            bench.verdict("... AND DMA2 CARRIES THE RUN ACROSS IT: note (3) of 11.2.3 gives it no such rule, spi_ok on the engines",
                          crossed && st_cross == spi_ok);
            dma_host_live = true;
            (void)Dma1::init(clock);
            NssPad::release();
            MosiPad::release();
            miso_level(false);
        }
    } else {
        print(serial, "    no channel of this part is held to 11.2.3's 64 KB rule", crlf);
    }
    // Engines of bytes: 16-bit frames have no beat. The block is put back for
    // the engined host after it.
    Dma1::release();
    (void)ByteDma1::init(clock);
    NssPad::release();
    MosiPad::release();
    miso_level(false);
    ByteDma1::Request b{};
    b.cs = ThirdPad::ref();
    b.dc = DcPad::ref();
    b.mode = SpiMode::mode3;
    b.clock = SpiClock::div8;
    b.bits = SpiDataSize::bits16;
    b.engine = SpiEngine::dma;
    b.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    b.rx = lend<Lease::reply>(rx_buf);
    b.len = 16;
    refusals = refused_untouched<ByteDma1>("16-bit frames over engines of uint8_t, aligned", b) && refusals;
    ByteDma1::release();
    (void)Dma1::init(clock);
    NssPad::release();
    MosiPad::release();
    miso_level(false);
    nexts = next_exact() && nexts;
    bench.verdict("WHAT THE ENGINES CANNOT CARRY IS REFUSED: start() true, spi_rejected, the select and the D/C unmoved, the "
                  "block's word unchanged, no frame clocked, no request raised, no channel interrupt",
                  refusals);
    bench.verdict("... and the next request, after each, runs exact on the engines", nexts);

    // A POLLED read runs the loop on the engined host at any length, the
    // engines untouched: 256 frames at /4 and at /64, no channel interrupt. So
    // it depends on no vector: the same read with global interrupts masked
    // completes inside start(), spi_ok.
    (void)Dma1::init(clock);
    NssPad::release();
    fill_pattern(tx_buf, 256, 0x93);
    spi1_dma_entries = 0;
    const uint8_t p_long = xfer_on<Dma1>(nullptr, 0, tx_buf, rx_buf, 256, SpiClock::div4, SpiDataSize::bits8, true);
    const uint8_t p_slow = xfer_on<Dma1>(nullptr, 0, tx_buf, rx_buf, 256, SpiClock::div64, SpiDataSize::bits8, true);
    const uint32_t e_polled = spi1_dma_entries;
    uint8_t p_masked = no_answer;
    {
        InterruptGuard masked;
        p_masked = xfer_on<Dma1>(nullptr, 0, tx_buf, rx_buf, 256, SpiClock::div4, SpiDataSize::bits8, true);
    }
    print(serial, "  polled reads of 256 frames on the engined host at /4 and /64: status ", p_long, " and ", p_slow, ", ",
          e_polled, " channel interrupts; at /4 under a mask: status ", p_masked, crlf);
    bench.verdict("A LONG POLLED READ runs the loop whatever its length, the engines untouched: spi_ok at /4 and /64, "
                  "no channel interrupt",
                  p_long == spi_ok && p_slow == spi_ok && e_polled == 0u);
    bench.verdict("... and it depends on no interrupt vector: the same read with global interrupts masked completes "
                  "inside start(), spi_ok",
                  p_masked == spi_ok);

    // ---- WHAT EACH ENGINE COSTS THE CORE ----
    console_drain();
    const EngineCosts c = measure_costs<Dma1>();
    print(serial, "  SPI1 (PB2 = HCLK), the figures through one call:", crlf);
    print_costs(c);
    bool lengths = true;
    for (uint8_t k = 0; k < 3u; ++k) {
        lengths = lengths && c.fewest[k] && c.walked[k] + c.slack[k] >= c.calc[k] &&
                  c.walked[k] <= c.calc[k] + c.slack[k];
    }
    bench.verdict("THE ADVICE'S ARITHMETIC HOLDS: at three shapes the fewest frames whose polled line costs the engines' "
                  "fixed cost is ceil((E - F) / frame) on the same figures, to within the frames printed beside each - "
                  "what one poll turn of the loops moves a reading by",
                  lengths);
    print(serial, "  the listing's bounds: E a read ", e_read_most, ", a write ", e_write_most,
          "; a read frame its wire to ", read_dead_most, " over it, a written frame its wire (", write_turn_most,
          " at /2), each within ", frame_reading_x10 / 10u, ".", frame_reading_x10 % 10u, crlf);
    bench.verdict("THE ENGINES' FIXED COST IS UNDER ITS PATH'S COUNT in this image's listing and a fifth, a read and a "
                  "write",
                  costs_in_listing(c));
    bench.verdict("THE LOOPS' FRAMES ARE THE WIRE'S AND THE LISTING'S at every code: a polled read's frame never under "
                  "its wire and over it by no more than the loop's turn and one poll turn, a polled write's the "
                  "wire's own from /4 down and the loop's period at /2",
                  frames_in_listing(c));
    Dma1::release();
    if constexpr (has_two_spi) {
        // The PB1 instance's figures, printed: its register accesses cross to
        // a bus at half of HCLK, its frames twice as long at a code.
        (void)Spi2Dma::init(clock);
        console_drain();
        const EngineCosts c2 = measure_costs<Spi2Dma>();
        print(serial, "  SPI", second_spi, " (PB1 = HCLK / 2), printed:", crlf);
        print_costs(c2);
        Spi2Dma::release();
    }
    dma_host_live = false;

    // ---- THE COMMAND RULE, D/C's edge against the count of SCK's ----
    // TIM2 counts SCK's rising edges on PB3 (letter a's counter), and its
    // channel 1 captures that count at D/C's edge, on PA15, with no core in
    // the path: mode 0, eight rising edges a frame in 8-bit frames. A command
    // phase then a data phase: D/C falls before the first edge and rises with
    // the command's last edge behind it and the data's first ahead. The rates
    // are /64 and /8 of PB2, inside the counter's ceiling at half the timer
    // clock, 2 frames of command and 4 of data 6 x 512 cycles at /64; 5 ms is a
    // tick and the vector many times over.
    if (!sck_counter_arm()) {
        bench.verdict("TIM2 counts SCK on PB3, for the command rule", false);
    } else {
        moved_dma_live = true;
        (void)MovedDma::init(clock);
        fill_pattern(tx_buf, 64, 0x6B);
        constexpr uint8_t cmd2 = 2;
        constexpr uint16_t data4 = 4;
        const uint8_t* const cmd_at = tx_buf;
        const uint8_t* const data_at = tx_buf + 16;
        const DcSeen polled = dc_run(cmd_at, cmd2, data_at, data4, SpiClock::div64, SpiDataSize::bits8, SpiEngine::polled,
                                     TimCapturePolarity::rising);
        const DcSeen on_slow = dc_run(cmd_at, cmd2, data_at, data4, SpiClock::div64, SpiDataSize::bits8, SpiEngine::dma,
                                      TimCapturePolarity::rising);
        const DcSeen on_fast = dc_run(cmd_at, cmd2, data_at, data4, SpiClock::div8, SpiDataSize::bits8, SpiEngine::dma,
                                      TimCapturePolarity::rising);
        const DcSeen falls = dc_run(cmd_at, cmd2, data_at, data4, SpiClock::div64, SpiDataSize::bits8, SpiEngine::dma,
                                    TimCapturePolarity::falling);
        // A command at an odd address, 16-bit frames: the loop reads bytes, so
        // only the data phase is the engines', and only its address is asked.
        const DcSeen odd_cmd = dc_run(tx_buf + 1, 1, data_at, data4, SpiClock::div64, SpiDataSize::bits16, SpiEngine::dma,
                                      TimCapturePolarity::rising);
        const DcSeen alone = dc_run(cmd_at, 4, nullptr, 0, SpiClock::div64, SpiDataSize::bits8, SpiEngine::dma,
                                    TimCapturePolarity::rising);
        const DcSeen alone_polled = dc_run(cmd_at, 4, nullptr, 0, SpiClock::div64, SpiDataSize::bits8, SpiEngine::polled,
                                           TimCapturePolarity::rising);
        print(serial, "  the command rule, D/C on PA15 against SCK on PB3:", crlf);
        print_dc("2 + 4 frames polled at /64", polled);
        print_dc("2 + 4 frames dma at /64", on_slow);
        print_dc("2 + 4 frames dma at /8", on_fast);
        print_dc("2 + 4 frames dma at /64, D/C's fall", falls);
        print_dc("1 + 4 16-bit frames dma, the command at an odd address", odd_cmd);
        print_dc("a command alone of 4 frames dma", alone);
        print_dc("a command alone of 4 frames polled", alone_polled);
        auto boundary = [](const DcSeen& d, bool went, uint32_t at, uint32_t total) {
            return d.status == spi_ok && d.went == went && d.entries == (went ? 1u : 0u) && d.edge && d.at_edge == at &&
                   d.total == total;
        };
        bench.verdict("THE COMMAND IN THE LOOP, THE DATA ON THE ENGINES, D/C RIGHT AT THE BOUNDARY: named dma, at /64 and /8, "
                      "one channel interrupt, D/C rising at exactly 16 SCK edges of 48, as the polled run of the same request",
                      boundary(on_slow, true, 16u, 48u) && boundary(on_fast, true, 16u, 48u) &&
                          boundary(polled, false, 16u, 48u));
        bench.verdict("... D/C falling before the first edge", boundary(falls, true, 0u, 48u));
        bench.verdict("... a command's address no matter for 16-bit frames: odd, in the loop, the data on the engines",
                      boundary(odd_cmd, true, 16u, 80u));
        bench.verdict("A COMMAND ALONE RIDES THE ENGINES as the whole request: one channel interrupt, D/C rising at its end, "
                      "at the 32nd SCK edge of 32, as the polled run of the same request",
                      boundary(alone, true, 32u, 32u) && boundary(alone_polled, false, 32u, 32u));
        MovedDma::release();
        moved_dma_live = false;
        (void)Afio::remap(Remap::spi1, 0);
        SckCounter::enable(false);
        SckCounter::release();
        DcPad::release();
    }
    host_ready();
}

// ===========================================================================
// s - when a request ends, the wire has ended (z, no wire)
// ===========================================================================

/*
 * THE READING AND HOW FAR IT SEES. The pad's input is read on the first
 * instruction after the request ended: start() returned true, or in the vector
 * the line after dma_isr() answered true. In modes 0 and 2 a frame's last half
 * bit holds SCK at the level away from idle, so a request that ended half a bit
 * early, as 26.3.9 has it on another family's silicon, is a pad read away from
 * idle, as long as the reading comes inside that half bit:
 *
 *     half a bit, in HCLK cycles  =  division x (HCLK / the bus) / 2
 *        SPI1 (PB2 = HCLK)            /256: 128, /64: 32
 *        SPI2, SPI3 (PB1 = HCLK / 2)  /256: 256, /64: 64
 *
 * What lies between a flag and the reading: on a polled path a few instructions - the read of DATAR, the
 * stores, the return - counted in the release listing and stated on the page;
 * on the engines the channel's last beat, the vector's entry, the body, which is
 * measured below as the delay from SCK's last edge to the vector's reading. A rung
 * whose half bit is shorter than that delay cannot show an early end by this
 * reading, so RXNE and BSY are also sampled directly against the pad on the
 * resource, in a masked loop, which sees to within one turn of that loop.
 */

enum class EndShape : uint8_t { read, write, command };
/// Frames a request: four. The longest, four at /256 of PB1, is 16384 cycles, so
/// done_within_ms(5) leaves a tick and the vector many times over.
constexpr uint16_t end_frames = 4;

struct EndTally {
    uint16_t runs = 0;
    uint16_t way_right = 0;   ///< start() answered as the engine says, spi_ok
    uint16_t idle = 0;        ///< the pad at the mode's idle level at the reading
    uint16_t released = 0;    ///< the select's latch high at the reading
};

template <typename H>
void end_case(EndTally& t, SpiMode mode, SpiClock rate, EndShape shape, bool dma, bool select) {
    using Sck = Pin<H::pin_pads.sck.port, H::pin_pads.sck.pin>;
    typename H::Request r{};
    r.cs = select ? ThirdPad::ref() : PinRef{};
    r.mode = mode;
    r.clock = rate;
    r.engine = dma ? SpiEngine::dma : SpiEngine::polled;
    if (shape == EndShape::command) {
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.cmd_len = end_frames;
    } else {
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(shape == EndShape::read ? rx_buf : nullptr);
        r.len = end_frames;
    }
    const PinRef sck = Sck::ref();
    H::prime(mode, rate);
    ThirdPad::clear();
    end_probe = sck;
    host_done = false;
    const bool sync = H::start(r);
    const bool at_return = sck.read();
    const bool released_at_return = ThirdPad::read_out();
    bool level = at_return;
    bool released = released_at_return;
    bool ended = sync;
    if (!sync) {
        ended = done_within_ms(5);
        level = end_level;
        released = ThirdPad::read_out();
    }
    end_probe = PinRef{};
    const bool want_level = spi_mode_cpol(mode);
    ++t.runs;
    if (ended && sync != dma && H::status() == spi_ok) {
        ++t.way_right;
    }
    if (level == want_level) {
        ++t.idle;
    } else {
        print(serial, "    SCK AWAY FROM IDLE at the end: mode ", static_cast<uint8_t>(mode), ", /", spi_division(rate),
              dma ? ", dma" : ", polled", select ? ", a select" : ", no select", ", shape ", static_cast<uint8_t>(shape), crlf);
    }
    if (!select || released) {
        ++t.released;
    }
}

/// SCK against STATR on the resource, one frame, the loop masked: the last
/// sample of the pad away from idle, the first with RXNE up and the last with
/// BSY up, in cycles from the DATAR store, and the turn of the loop.
struct EdgeTrace {
    uint32_t last_active = 0, rxne = 0xFFFF'FFFFUL, last_busy = 0, turn = 0;
};

template <typename H>
EdgeTrace edge_trace(SpiMode mode, SpiClock rate) {
    using S = typename H::Resource;
    using Sck = Pin<H::pin_pads.sck.port, H::pin_pads.sck.pin>;
    constexpr uint32_t stk_period = SysClock::hz / Ticker::ticks_per_second;
    const uint32_t frame = 8u * spi_division(rate) * (SysClock::hz / H::reference_hz());
    const bool idle_level = spi_mode_cpol(mode);
    EdgeTrace e{};
    H::prime(mode, rate);
    SpiRegs& regs = S::regs();
    uint32_t turns = 0;
    {
        InterruptGuard masked;
        const uint32_t t0 = stk()->CNTL;
        regs.DATAR = 0xA5u;
        uint32_t d = 0;
        while (d < 2u * frame) {
            const uint32_t t = stk()->CNTL;
            const uint16_t st = regs.STATR;
            const bool level = Sck::read();
            d = t >= t0 ? t - t0 : t + stk_period - t0;
            if (level != idle_level) {
                e.last_active = d;
            }
            if (e.rxne == 0xFFFF'FFFFUL && (st & spi_rxne) != 0u) {
                e.rxne = d;
            }
            if ((st & spi_bsy) != 0u) {
                e.last_busy = d;
            }
            ++turns;
        }
        e.turn = d / turns;
    }
    (void)regs.DATAR;
    return e;
}

/// The delay from SCK's last edge to the vector's reading, the least of eight:
/// a dma write at /256, mode 0, the thread sampling the pad until the vector
/// has stamped. A tick in a run only lengthens it.
template <typename H>
uint32_t vector_delay() {
    using Sck = Pin<H::pin_pads.sck.port, H::pin_pads.sck.pin>;
    constexpr uint32_t stk_period = SysClock::hz / Ticker::ticks_per_second;
    uint32_t least = 0xFFFF'FFFFUL;
    for (uint8_t k = 0; k < 8u; ++k) {
        typename H::Request r{};
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.len = 1;
        r.mode = SpiMode::mode0;
        r.clock = SpiClock::div256;
        r.engine = SpiEngine::dma;
        H::prime(SpiMode::mode0, SpiClock::div256);
        end_probe = Sck::ref();
        host_done = false;
        uint32_t last = stk()->CNTL;
        if (H::start(r)) {
            continue;
        }
        // A loop count, on purpose: each turn samples the pad, and a ruler
        // read in it would coarsen the sample. 400 000 turns of a few cycles
        // are many times one frame at /256 of PB1 (4096 cycles).
        for (uint32_t i = 0; i < 400'000UL && !host_done; ++i) {
            const uint32_t t = stk()->CNTL;
            if (Sck::read()) {
                last = t;
            }
        }
        const uint32_t end = end_stamp;
        const uint32_t d = end >= last ? end - last : end + stk_period - last;
        least = d < least ? d : least;
    }
    end_probe = PinRef{};
    return least;
}

/// Half a bit at a code, in HCLK cycles.
template <typename H>
constexpr uint32_t half_bit(SpiClock rate) {
    return spi_division(rate) * (SysClock::hz / (H::number == 1u ? SysClock::pclk2_hz : SysClock::pclk1_hz)) / 2u;
}

/// One instance: the matrix through both engines, the traces, the delay.
template <typename H>
void end_matrix(const char* name, bool& polled_all, bool& dma_all, bool& flags_all) {
    print(serial, "  ", name, ":", crlf);
    EndTally polled{}, on_dma{};
    constexpr SpiClock rungs_of_s[2] = {SpiClock::div256, SpiClock::div64};
    constexpr EndShape shapes[3] = {EndShape::read, EndShape::write, EndShape::command};
    for (uint8_t repeat = 0; repeat < 4u; ++repeat) {
        for (uint8_t m = 0; m < 4u; ++m) {
            for (uint8_t rung = 0; rung < 2u; ++rung) {
                for (uint8_t sh = 0; sh < 3u; ++sh) {
                    for (uint8_t sel = 0; sel < 2u; ++sel) {
                        end_case<H>(polled, static_cast<SpiMode>(m), rungs_of_s[rung], shapes[sh], false, sel != 0u);
                        end_case<H>(on_dma, static_cast<SpiMode>(m), rungs_of_s[rung], shapes[sh], true, sel != 0u);
                    }
                }
            }
        }
    }
    print(serial, "    polled: ", polled.idle, " of ", polled.runs, " at idle, the select's latch high on ", polled.released,
          ", ", polled.way_right, " inside start() spi_ok; dma: ", on_dma.idle, " of ", on_dma.runs, " at idle, the latch high on ",
          on_dma.released, ", ", on_dma.way_right, " on the engines spi_ok", crlf);
    polled_all = polled_all && polled.idle == polled.runs && polled.released == polled.runs && polled.way_right == polled.runs;
    dma_all = dma_all && on_dma.idle == on_dma.runs && on_dma.released == on_dma.runs && on_dma.way_right == on_dma.runs;
    for (uint8_t rung = 0; rung < 2u; ++rung) {
        const SpiClock rate = rungs_of_s[rung];
        for (uint8_t m = 0; m < 4u; ++m) {
            const EdgeTrace e = edge_trace<H>(static_cast<SpiMode>(m), rate);
            // One turn of the sampling loop is the most by which RXNE can read
            // ahead of the last sample away from idle without leading the edge:
            // the STATR load comes before the pad's in a turn.
            const bool not_early = e.rxne != 0xFFFF'FFFFUL && e.rxne + e.turn >= e.last_active;
            flags_all = flags_all && not_early;
            print(serial, "    mode ", m, " /", spi_division(rate), ": SCK's last sample away from idle ", e.last_active,
                  ", RXNE first seen ", e.rxne, ", BSY last seen ", e.last_busy, ", a turn ", e.turn, " (half a bit ",
                  half_bit<H>(rate), ")", not_early ? "" : " - RXNE EARLY", crlf);
        }
    }
    const uint32_t delay = vector_delay<H>();
    print(serial, "    SCK's last edge to the vector's reading ", delay, " cycles, the least of 8; half a bit at /256 ",
          half_bit<H>(SpiClock::div256), ", so the vector's reading ",
          delay < half_bit<H>(SpiClock::div256) ? "would see" : "could NOT see", " an end half a bit early at /256", crlf);
}

/// THE TRANSMIT-ONLY TAIL, STAGED: `rounds` polled writes of two frames on host
/// `H` (its resource `R`) in each of the four modes at /256 and /64, a null
/// select, and STATR read on the instruction after start() returned. The loop
/// writes the second frame while the first shifts and reads neither, so the
/// second lands on the unread first: OVR, and RXNE with it. The tail must see
/// that landing before it clears the receive side - a flag still up here is a
/// frame that landed after the tail looked: an OVR left standing ends the next
/// request on the engines at its start through the guard it raises, a frame
/// left would be its receive channel's first item. A flag found is cleared
/// (flush_rx()) so no count carries into the next write.
struct TailTally {
    uint16_t writes = 0;
    uint16_t left = 0;
    uint16_t by_mode[4] = {};
};
template <typename H, typename R>
void write_tails(uint16_t rounds, TailTally& t) {
    const SpiClock rungs[2] = {SpiClock::div256, SpiClock::div64};
    for (const SpiClock c : rungs) {
        for (uint8_t m = 0; m < 4u; ++m) {
            const SpiMode mode = static_cast<SpiMode>(m);
            for (uint16_t k = 0; k < rounds; ++k) {
                typename H::Request r{};
                r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
                r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
                r.len = 2;
                r.mode = mode;
                r.clock = c;
                r.engine = SpiEngine::polled;
                (void)H::start(r);
                const uint16_t st = R::status();
                ++t.writes;
                if ((st & (spi_ovr | spi_rxne)) != 0u) {
                    ++t.left;
                    ++t.by_mode[m];
                    R::flush_rx();
                }
            }
        }
    }
}

void ts_select_rule() {
    third_pad_idle();
    fill_pattern(tx_buf, 16, 0xA6);
    Dma<1>::open();
    bool polled_all = true, dma_all = true, flags_all = true;
    dma_host_live = true;
    (void)Dma1::init(clock);
    NssPad::release();
    end_matrix<Dma1>("SPI1 (half a bit at /256: 128 cycles)", polled_all, dma_all, flags_all);
    TailTally tails{};
    write_tails<Dma1, S1>(256, tails);
    const uint32_t delay_spi1 = vector_delay<Dma1>();
    Dma1::release();
    uint32_t delay_pb1 = 0;
    if constexpr (has_two_spi) {
        (void)Spi2Dma::init(clock);
        console_drain();
        end_matrix<Spi2Dma>("SPI2 (half a bit at /256: 256 cycles)", polled_all, dma_all, flags_all);
        write_tails<Spi2Dma, S2>(256, tails);
        delay_pb1 = vector_delay<Spi2Dma>();
        Spi2Dma::release();
    }
    dma_host_live = false;
    if constexpr (pair_spi == 3u) {
        // The pair's instance, its select held high: a far client hears nothing.
        pair_dma_live = true;
        PairNss::output(true);
        (void)PairDma::init(clock);
        console_drain();
        end_matrix<PairDma>("SPI3 (half a bit at /256: 256 cycles)", polled_all, dma_all, flags_all);
        write_tails<PairDma, PairS>(256, tails);
        PairDma::release();
        PairNss::release();
        pair_dma_live = false;
    }
    bench.verdict("A POLLED REQUEST ENDS AFTER THE WIRE: SCK already at the mode's idle level when start() returns, the select "
                  "released, the four modes at /256 and /64, read, write and a command alone, through a select and through a "
                  "null one, on every instance",
                  polled_all);
    bench.verdict("A DMA REQUEST ENDS AFTER THE WIRE: the same, read in the vector on the line after dma_isr() answered true",
                  dma_all);
    bench.verdict("THIS SILICON'S RXNE DOES NOT LEAD SCK'S LAST EDGE: sampled on the resource, within one turn of the sampling "
                  "loop, in all four modes at /256 and /64 on every instance",
                  flags_all);
    print(serial, "  ", tails.writes, " polled writes of two frames over every instance: a receive flag left after start() ",
          tails.left, " (modes 0..3: ", tails.by_mode[0], " ", tails.by_mode[1], " ", tails.by_mode[2], " ",
          tails.by_mode[3], ")", crlf);
    bench.verdict("THE TRANSMIT-ONLY TAIL SEES ITS LAST FRAME LAND: no OVR and no RXNE left after a polled write, all four "
                  "modes, /256 and /64, on every instance",
                  tails.writes != 0u && tails.left == 0u);
    const uint32_t half_pb1 = has_two_spi ? half_bit<Spi2Dma>(SpiClock::div256) : 0xFFFF'FFFFUL;
    print(serial, "  the vector's delay against half a bit at /256: SPI1 ", delay_spi1, " against ", half_bit<Dma1>(SpiClock::div256),
          "; the PB1 instance ", delay_pb1, " against ", half_pb1, crlf);
    bench.verdict("THE READING CAN SEE: on the PB1 instance, half a bit at /256 is longer than the delay from SCK's last edge "
                  "to the vector's reading (no PB1 instance: nothing to judge)",
                  !has_two_spi || (delay_pb1 != 0xFFFF'FFFFUL && delay_pb1 < half_pb1));
    host_ready();
}

// ===========================================================================
// t - the engine a request names, the far client's judgement (y)
// ===========================================================================

void tt_engine_named() {
    if (!need_peer()) {
        return;
    }
    // ONE FRAME ON THE ENGINES, at /8, /16 and /32 of PB1: the rates the section's
    // read-back bound judges, with a byte frame of 128 to 512 cycles against an E
    // of hundreds (letter g), each way.
    constexpr SpiClock rates[3] = {SpiClock::div8, SpiClock::div16, SpiClock::div32};
    uint8_t one_right = 0;
    for (uint8_t k = 0; k < 3u; ++k) {
        for (uint8_t dir = 0; dir < 2u; ++dir) {
            Exchange e{};
            e.rate = rates[k];
            e.count = 1;
            e.shape = Shape::engines;
            e.read = dir == 0u;
            e.seed_a = static_cast<uint8_t>(0x31u + 3u * k + dir);
            e.seed_b = static_cast<uint8_t>(0x75u + 5u * k + dir);
            exchange_went = false;
            const Outcome o = run_exchange(e);
            if (exact(e, o) && exchange_went) {
                ++one_right;
            } else {
                print(serial, "    one frame at /", spi_division(rates[k]), dir == 0u ? ", read" : ", written",
                      exchange_went ? ", the engines" : ", inside start()", crlf);
                dump(o);
            }
        }
    }
    print(serial, "  one frame named dma at /8, /16 and /32, read and written: ", one_right, " of 6 on the engines, exact", crlf);
    bench.verdict("SpiEngine::dma MEANS DMA AT ONE FRAME: start() false, the far client heard the frame, this end read its answer",
                  one_right == 6u);

    // A REFUSAL INSIDE THE WINDOW, the far client armed and selected: it counts
    // what a refused request clocked, which must be nothing, and judges the next
    // request's frames. Each mode at /32, 32 frames.
    uint8_t refused_right = 0, next_right = 0;
    for (uint8_t m = 0; m < 4u; ++m) {
        Exchange e{};
        e.cfg.mode = m;
        e.host_mode = static_cast<SpiMode>(m);
        e.rate = SpiClock::div32;
        e.count = 32;
        e.shape = Shape::engines;
        e.refused_first = true;
        e.seed_a = static_cast<uint8_t>(0x19u + m);
        e.seed_b = static_cast<uint8_t>(0x63u + m);
        exchange_refusal_sync = false;
        exchange_refusal = no_answer;
        const Outcome o = run_exchange(e);
        if (exchange_refusal_sync && exchange_refusal == spi_rejected) {
            ++refused_right;
        }
        if (exact(e, o)) {
            ++next_right;
        } else {
            dump(o);
        }
    }
    print(serial, "  16-bit frames from an odd address inside the window, four modes: ", refused_right, " refused, ", next_right,
          " windows exact at both ends", crlf);
    bench.verdict("WHAT THE ENGINES CANNOT CARRY IS REFUSED ON THE WIRE'S JUDGEMENT: spi_rejected inside the select's window in all "
                  "four modes, the far client counting nothing of it",
                  refused_right == 4u && next_right == 4u);

    // THE COMMAND RULE: four frames in the loop then 28 on the engines; every
    // frame heard in order by the far client, the data phase's answers read
    // exact. The four modes, both widths.
    uint8_t rule_right = 0;
    for (uint8_t m = 0; m < 4u; ++m) {
        for (uint8_t wide = 0; wide < 2u; ++wide) {
            Exchange e{};
            e.cfg.mode = m;
            e.host_mode = static_cast<SpiMode>(m);
            e.rate = SpiClock::div32;
            e.count = 32;
            e.command = 4;
            e.shape = Shape::engines;
            e.spare = wide != 0u ? spilink::spare_wide : uint8_t{0};
            e.seed_a = static_cast<uint8_t>(0x25u + 7u * m + wide);
            e.seed_b = static_cast<uint8_t>(0x4Bu + 11u * m + wide);
            exchange_went = false;
            const Outcome o = run_exchange(e);
            if (exact(e, o) && exchange_went) {
                ++rule_right;
            } else {
                print(serial, "    a command then data, mode ", m, wide != 0u ? ", 16-bit" : ", 8-bit",
                      exchange_went ? ", the engines" : ", inside start()", crlf);
                dump(o);
            }
        }
    }
    uint8_t alone_right = 0;
    for (uint8_t m = 0; m < 4u; ++m) {
        Exchange e{};
        e.cfg.mode = m;
        e.host_mode = static_cast<SpiMode>(m);
        e.rate = SpiClock::div32;
        e.count = 32;
        e.command_alone = true;
        e.read = false;
        e.shape = Shape::engines;
        e.seed_a = static_cast<uint8_t>(0x37u + m);
        e.seed_b = static_cast<uint8_t>(0x8Du + m);
        exchange_went = false;
        const Outcome o = run_exchange(e);
        if (heard(e, o) && exchange_went) {
            ++alone_right;
        } else {
            dump(o);
        }
    }
    print(serial, "  a command then data, four modes by two widths: ", rule_right, " of 8 exact on the engines; a command alone, four modes: ",
          alone_right, " of 4 heard, on the engines", crlf);
    bench.verdict("A COMMAND THEN DATA, the command in the loop and the data on the engines: every frame heard in order at the far "
                  "client, the data phase's answers read exact, four modes by two widths",
                  rule_right == 8u);
    bench.verdict("A COMMAND ALONE ON THE ENGINES: every frame heard in order at the far client, four modes", alone_right == 4u);
    pair_done();
}

// ===========================================================================
// n - recover() with the far chip holding the bus (y)
// ===========================================================================

volatile bool pair_bus_live = false;

namespace kt {

/// The per-bus timeout: twice the longest transaction this letter asks
/// for (the 2000 dummies below at /256 of PB1, 57 ms) - so only a
/// transaction that will never end runs into it.
constexpr uint32_t timeout_ms = 120;
using PairArb = SpiBus<PairDma, P, 2, BusPassThrough, ticks_from_ms<P>(timeout_ms)>;

/// Letter r's: the client posts its two requests from one dispatch.
struct PostTwo {};

class Probe {
public:
    using Event = std::variant<SpiDone, PostTwo>;
    static inline EventQueue<Event, 4, P> queue;
    static inline uint8_t n = 0;
    static inline uint8_t last = 0;
    static inline uint8_t first = 0;   ///< the first reply's status
    static inline uint32_t at_ms = 0;
    static inline PairDma::Request two[2] = {[] { PairDma::Request r{}; r.engine = SpiEngine::dma; return r; }(), [] { PairDma::Request r{}; r.engine = SpiEngine::dma; return r; }()};
    static inline bool take_enable_down_first = false;

    static void init() { n = 0; }
    static void dispatch(const Event& e) {
        brio::match(
            e,
            [](const SpiDone& d) {
                last = d.status;
                if (n == 0u) {
                    first = d.status;
                }
                at_ms = Ticker::millis();
                ++n;
            },
            [](const PostTwo&) {
                if (take_enable_down_first) {
                    take_enable_down<PairS>();
                }
                post<PairArb>(two[0]);
                post<PairArb>(two[1]);
            });
    }
};

using BusKernel = Tenuto<P, Probe, PairArb>;

void pump() {
    TimeEvents<P>::process();
    while (BusKernel::step()) {
        TimeEvents<P>::process();
    }
}

/// `len` frames of dummies at /256 with nothing read back - a write on the
/// engines, and no select of its own: the select wire is the far chip's in
/// this letter.
PairDma::Request dummies(uint16_t len) {
    PairDma::Request r{};
    r.cs = {};
    r.len = len;
    r.mode = SpiMode::mode0;
    r.clock = SpiClock::div256;
    r.engine = SpiEngine::dma;
    r.reply = reply_to<Probe, SpiDone>();
    return r;
}

}  // namespace kt

void tn_recover() {
    if (!need_peer()) {
        return;
    }
    // THE STAGING: this host's NSS pad made the multi-host INPUT (SSM
    // cleared under the engine, the request's own word primed first so
    // start() rewrites nothing) and the far chip's ss_pulse taking that
    // wire low 30 ms after its ack - in the middle of an engined write of
    // 2000 frames (57 ms). MODF takes SPE and MSTR away and no frame comes
    // back for the receive channel to count: the error interrupt the host
    // raises under every block ends it there (SpiHost::error_isr()),
    // spi_dma_fault, and the next request's start() pays the reset it owes.
    constexpr uint8_t pulse_after_ms = 30;
    spilink::Params a{};
    a.aux8 = pulse_after_ms;
    a.aux16 = 2000;
    const bool acked = peer_act(Op::ss_pulse, a);
    (void)PairDma::init(clock);
    PairDma::prime(SpiMode::mode0, SpiClock::div256);
    PairNss::input(PinPull::up);
    (void)PairS::disable();
    PairS::regs().CTLR1 = static_cast<uint16_t>(PairS::regs().CTLR1 & ~spi_ssm);
    PairS::enable();
    kt::BusKernel::init_all();
    pair_bus_live = true;
    const uint32_t t0 = Ticker::millis();
    post<kt::PairArb>(kt::dummies(2000));
    uint32_t modf_at = 0;
    while (Ticker::millis() - t0 < 600u && kt::Probe::n == 0u) {
        kt::pump();
        if (modf_at == 0u && PairS::mode_fault()) {
            modf_at = Ticker::millis() - t0;
        }
    }
    const uint8_t first = kt::Probe::last;
    const uint32_t answered = kt::Probe::at_ms - t0;
    // The same arbiter carries the next transaction to its end, on the block
    // its start() reset.
    kt::Probe::n = 0;
    post<kt::PairArb>(kt::dummies(16));
    const uint32_t t1 = Ticker::millis();
    while (Ticker::millis() - t1 < 200u && kt::Probe::n == 0u) {
        kt::pump();
    }
    const uint8_t second = kt::Probe::n != 0u ? kt::Probe::last : no_answer;
    const bool back = PairS::role() == SpiRole::host && PairS::enabled() && !PairS::mode_fault() &&
                      (PairS::regs().CTLR1 & spi_ssm) != 0u;
    pair_bus_live = false;
    PairDma::release();
    print(serial, "  an engined write of 2000 frames, the far chip's select pulse 30 ms into it: MODF ",
          modf_at != 0u ? "seen " : "NOT SEEN", modf_at, " ms in; the arbiter answered ", first,
          " (spi_dma_fault is ", spi_dma_fault, ") ", answered, " ms after the post; the next request ",
          second, ", the block after it ", back ? "a host again, enabled, software-selected" : "NOT BACK", crlf);
    PairNss::release();
    settle_ms(20);
    (void)link_command_mode();
    // THE BOUNDS, derived. The answer: MODF raises the error interrupt at
    // once, its body ends the block and posts the completion, and the pump
    // dispatches it and the reply on its next turns - a few hundred cycles;
    // the loop reads MODF in the same turn that sees the reply at the
    // latest, each stamp a whole millisecond: the answer within one
    // millisecond of MODF's stamp, before it never. MODF: the far chip takes the select
    // low aux8 = 30 ms after the ack window closes, on its 144 MHz from the
    // crystal (a quartz crystal, 100 ppm with its temperature stability -
    // the board names no part - 3 us here), its path from the window's
    // close to the spin a few register writes; this end closes that window
    // in command(), then peer_act()'s settle - spilink::settle_ms of ticks,
    // 5 to 6 ms - and the setup above, a few register writes, before t0;
    // each of t0 and the stamp a whole millisecond. So MODF lands 30 - 6 -
    // 1 = 23 to 30 - 5 + 1 = 26 ms after t0, and a millisecond each way for
    // the two paths of register writes: 22 to 27.
    constexpr uint32_t modf_due_ms = pulse_after_ms - spilink::settle_ms;
    bench.verdict("A HOST DEMOTED MID-TRANSACTION BY A SECOND DEVICE ON ITS SELECT ends its block at the mode "
                  "fault: spi_dma_fault within a millisecond of MODF, MODF seen 22 to 27 ms in - the far chip's 30 "
                  "ms after the ack less this end's settle (the derived bounds) - long before the arbiter's timeout",
                  acked && modf_at + 3u >= modf_due_ms && modf_at <= modf_due_ms + 2u && first == spi_dma_fault &&
                      answered + 1u >= modf_at && answered <= modf_at + 1u);
    bench.verdict("... and the same arbiter carries the next transaction spi_ok, its start() paying the reset the "
                  "fault owed - the block a software-selected host again, MODF down",
                  back && second == spi_ok);
    bench.verdict("the command channel is back after the staged demotion", command(Op::ping));
    pair_done();
}

// ===========================================================================
// r - the next request with nothing called, judged by the far client (y)
// ===========================================================================

/// One client, two requests from one dispatch: the failure, no select; the
/// window, its select in the Request with the protocol's 30 us of setup. The
/// arbiter runs the second in the dispatch that answers the first, before the
/// client has run. Its bound: both requests' wire at /64 of PB1, 128 ms at the
/// outside for 64 frames of 16 bits twice over, under the 300 ms here.
uint8_t clock_queued(const Exchange& e, uint16_t n, uint32_t& cycles) {
    const SpiDataSize bits = wide_of(e) ? SpiDataSize::bits16 : SpiDataSize::bits8;
    (void)PairDma::init(clock);
    PairNss::output(true);
    PairDma::prime(e.host_mode, e.rate, bits);
    kt::BusKernel::init_all();
    pair_bus_live = true;
    PairDma::Request first = failed_request(e, bits);
    first.reply = reply_to<kt::Probe, SpiDone>();
    PairDma::Request second{};
    second.cs = PairNss::ref();
    second.cs_setup_us = 30;
    second.tx = lend<Lease::reply>(static_cast<const uint8_t*>(xtx));
    second.rx = lend<Lease::reply>(e.read ? xrx : nullptr);
    second.len = n;
    second.clock = e.rate;
    second.mode = e.host_mode;
    second.bits = bits;
    second.engine = e.shape == Shape::polled ? SpiEngine::polled : SpiEngine::dma;
    second.reply = reply_to<kt::Probe, SpiDone>();
    kt::Probe::two[0] = first;
    kt::Probe::two[1] = second;
    kt::Probe::take_enable_down_first = e.failure == Failure::stall || e.failure == Failure::stall_command;
    const uint32_t t0 = Ruler::now();
    post<kt::Probe>(kt::PostTwo{});
    const uint32_t ms0 = Ticker::millis();
    while (Ticker::millis() - ms0 < 300u && kt::Probe::n < 2u) {
        kt::pump();
    }
    cycles = Ruler::now() - t0;
    pair_bus_live = false;
    failure_seen.status = kt::Probe::first;
    failure_seen.ended = kt::Probe::n == 2u;
    failure_seen.second_ok = kt::Probe::n == 2u && kt::Probe::last == spi_ok;
    failure_seen.clean = true;
    PairDma::release();
    return kt::Probe::n == 2u ? kt::Probe::last : no_answer;
}

/// One window behind a failure; `want` the failed request's code. True when the
/// failure ended on it and the far client and this end read each other exact.
bool window_after(Failure f, uint8_t want, SpiMode mode, Shape shape, SpiClock rate, uint8_t seed, bool queued) {
    Exchange e{};
    e.cfg.mode = static_cast<uint8_t>(mode);
    e.host_mode = mode;
    e.rate = rate;
    e.count = 32;
    e.seed_a = seed;
    e.seed_b = static_cast<uint8_t>(seed + 0x44u);
    e.shape = shape;
    e.failure = f;
    e.queued = queued;
    failure_seen = FailureSeen{};
    const Outcome o = run_exchange(e);
    const bool x = exact(e, o);
    const bool right = failure_seen.ended && failure_seen.status == want && failure_seen.clean;
    if (!x || !right) {
        print(serial, "    mode ", static_cast<uint8_t>(mode), " ", shape_name(shape), queued ? " queued" : "", ": the failure ",
              failure_seen.ended ? "ended" : "DID NOT END", " status ", failure_seen.status, failure_seen.clean ? "" : " block NOT clean",
              ", the window ", x ? "exact" : "NOT EXACT", crlf);
        if (!x) {
            dump(o);
        }
    }
    return x && right;
}

void tr_next_request() {
    if (!need_peer()) {
        return;
    }
    uint8_t stall_good = 0;
    uint8_t seed = 0x31;
    for (const SpiMode m : {SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3}) {
        for (const Shape sh : {Shape::polled, Shape::engines}) {
            stall_good = static_cast<uint8_t>(stall_good + (window_after(Failure::stall, spi_stalled, m, sh, SpiClock::div64, seed, false) ? 1u : 0u));
            seed = static_cast<uint8_t>(seed + 3u);
        }
    }
    print(serial, "  a stall with the enable down, then a window of 32 frames at /64: ", stall_good,
          " of 8 exact both ways, the four modes, polled and on the engines", crlf);
    bench.verdict("A STALL, THEN THE NEXT WINDOW WITH NOTHING CALLED, in all four modes: spi_stalled and the block back, "
                  "the far client hearing every frame and this end reading every answer, polled and on the engines",
                  stall_good == 8u);
    uint8_t command_good = 0;
    for (const Shape sh : {Shape::polled, Shape::engines}) {
        command_good = static_cast<uint8_t>(command_good + (window_after(Failure::stall_command, spi_stalled, SpiMode::mode0, sh, SpiClock::div8, seed, false) ? 1u : 0u));
        seed = static_cast<uint8_t>(seed + 3u);
    }
    bench.verdict("A STALL IN A COMMAND PHASE RUN POLLED BEFORE A DATA BLOCK, and the same: both windows exact",
                  command_good == 2u);
    uint8_t fault_good = 0;
    for (const Failure f : {Failure::fault_late, Failure::fault_tx_first, Failure::fault_rx_first}) {
        for (const SpiMode m : {SpiMode::mode0, SpiMode::mode3}) {
            for (const Shape sh : {Shape::polled, Shape::engines}) {
                fault_good = static_cast<uint8_t>(fault_good + (window_after(f, spi_dma_fault, m, sh, SpiClock::div64, seed, false) ? 1u : 0u));
                seed = static_cast<uint8_t>(seed + 3u);
            }
        }
    }
    print(serial, "  a real transfer error, then a window: ", fault_good, " of 12 exact both ways", crlf);
    bench.verdict("A REAL TRANSFER ERROR, THEN THE NEXT WINDOW WITH NOTHING CALLED: spi_dma_fault, and no frame of the "
                  "faulted block in front of the window, at either end",
                  fault_good == 12u);
    uint8_t queued_stall = 0;
    uint8_t queued_fault = 0;
    for (const Shape sh : {Shape::polled, Shape::engines}) {
        for (const SpiMode m : {SpiMode::mode0, SpiMode::mode3}) {
            queued_stall = static_cast<uint8_t>(queued_stall + (window_after(Failure::stall, spi_stalled, m, sh, SpiClock::div64, seed, true) ? 1u : 0u));
            seed = static_cast<uint8_t>(seed + 3u);
            queued_fault = static_cast<uint8_t>(queued_fault + (window_after(Failure::fault_late, spi_dma_fault, m, sh, SpiClock::div64, seed, true) ? 1u : 0u));
            seed = static_cast<uint8_t>(seed + 3u);
        }
    }
    print(serial, "  queued through SpiBus from one dispatch: behind a stall ", queued_stall, " of 4 exact, behind a transfer "
                  "error ", queued_fault, " of 4 exact", crlf);
    bench.verdict("QUEUED BEHIND A STALL through SpiBus, from one dispatch: replies in order, spi_stalled then spi_ok, the "
                  "second window exact, nothing called",
                  queued_stall == 4u);
    bench.verdict("QUEUED BEHIND A TRANSFER ERROR through SpiBus, from one dispatch: replies in order, spi_dma_fault then "
                  "spi_ok, the second window exact, nothing called",
                  queued_fault == 4u);
    (void)link_command_mode();
    bench.verdict("the command channel is back", command(Op::ping));
    pair_done();
}

// ===========================================================================
// o - commit(): the engine under a DynamicClock (y)
// ===========================================================================

/// The suite's own rate first - so the pack starts where main() left the
/// machine - then two lower PLL rates on the same HSI. The console and the
/// tick are users so the letter speaks at every rate, and the pair's host
/// is the one this letter commits; SPI1's second column is letter p's,
/// listed here so that the two letters share one clock and one round's
/// code (letter p leaves it with no ceiling, so it never refuses this one's
/// rates). The last rate is none of the letter's own (rebase_rates): it is
/// the bare HSI a switch lands on when neither the rate asked nor the rate
/// left would take, which a pack of PLL rates must name.
using Dyn = DynamicClock<Rates<Clock<ClockSource::pll, 144'000'000>, Clock<ClockSource::pll, 96'000'000>,
                               Clock<ClockSource::pll, 48'000'000>, Clock<ClockSource::internal, 8'000'000>>,
                         Ticker, Serial, PairHost, Moved>;
constexpr uint8_t rebase_rates = 3;   // 144, 96 and 48 MHz
using DynRounds = brio::RateRound<brio::Managed<brio::Ch32vx03Platform<>, Dyn>>;   // its one switch: a clock round

/// The ceiling this letter declares: 6 MHz, which /8 honours on a 48 MHz
/// bus and /16 on a 72 MHz one.
constexpr uint32_t rebase_ceiling = 6'000'000;

/// THE SELECT'S SETUP TIME AT THE RATE IN FORCE: a polled write of one frame on
/// the pair's host with no select (cs null, the far client's select held high by
/// the suite, so it hears nothing), its start() timed on Ticker::cycles() - HCLK
/// cycles at the rate in force, the ticker being one of the clock's users - with
/// `setup_us` asked; the least of four runs, so that a tick entry (one in a 50 us
/// window about once in twenty runs) lengthens none of them but by a chance under
/// one in a hundred thousand. The run without the setup is the same path but for
/// the delay_us() call, so the difference of the two is the delay as spent.
uint32_t setup_span(uint8_t setup_us) {
    static const uint8_t one = 0xA5;
    PairHost::Request r{};
    r.cs = {};
    r.tx = lend<Lease::reply>(&one);
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(nullptr));
    r.len = 1;
    r.clock = SpiClock::div2;
    r.mode = SpiMode::mode0;
    r.bits = SpiDataSize::bits8;
    r.engine = SpiEngine::polled;
    r.cs_setup_us = setup_us;
    uint32_t best = UINT32_MAX;
    for (uint8_t k = 0; k < 4u; ++k) {
        const uint32_t t0 = Ticker::cycles();
        (void)PairHost::start(r);
        const uint32_t t = Ticker::cycles() - t0;
        best = t < best ? t : best;
    }
    return best;
}

void to_rebase() {
    if (!need_peer()) {
        return;
    }
    bool books = true;
    bool wires = true;
    bool setups = true;
    // cs_setup_us = 40 at each rate: 40 x HCLK in MHz cycles, the factor read
    // from the clock's record as the setup begins (ch32vx03/spi.hpp). The bound
    // over it is the setup's own path, in the release listing: the judge asked
    // before the select moves and the wait after it run the same 53 instructions
    // up to the first count, the wait a turn of nine beyond the cycles asked and
    // both a return of 14, with the two calls under 160 instructions: at two
    // cycles each 320. A factor left at the rate before a switch would be off by
    // 48 cycles a microsecond at every step of 144, 96 and 48 MHz: 1920 cycles.
    constexpr uint8_t setup_asked_us = 40;
    constexpr uint32_t setup_path_most = 320;
    for (uint8_t i = 0; i < rebase_rates; ++i) {
        // The ceiling stands from an init() at the rate in force; then the
        // switch, whose switch is the commit() this letter is about.
        console_drain_ticks();
        (void)PairHost::init(Dyn{}, rebase_ceiling);
        const bool switched = brio::drained_switch<Ruler, Serial>([&] { return DynRounds::set_index(i); }) == RateChange::done;
        const uint32_t hz = Dyn::rate_hz(i);
        const uint32_t bus = Dyn::rate_pclk1_hz(i);
        // What commit() must have computed, from first principles.
        uint8_t want_code = 0;
        while (want_code < 7u && bus / (2UL << want_code) > rebase_ceiling) {
            ++want_code;
        }
        const auto ceiling = PairHost::ceiling_clock();
        const bool book = switched && PairHost::reference_hz() == bus && PairHost::hclk_hz() == hz && ceiling &&
                          static_cast<uint8_t>(*ceiling) == want_code &&
                          PairHost::sck_hz(SpiClock::div2) == bus / (2UL << want_code);
        books = books && book;
        const uint32_t engine_bus = PairHost::reference_hz();
        const uint32_t div2_hz = PairHost::sck_hz(SpiClock::div2);
        // THE SELECT'S SETUP, timed on the host the switch committed and nothing
        // else: before the exchange, whose command path initializes the host again.
        console_drain_ticks();
        PairNss::set();   // the far client deselected: the timed frames are nobody's
        const uint32_t bare = setup_span(0);
        const uint32_t with = setup_span(setup_asked_us);
        const uint32_t spent = with - bare;
        const uint32_t want_setup = static_cast<uint32_t>(setup_asked_us) * (hz / 1'000'000u);
        const bool setup_ok = with > bare && spent >= want_setup && spent <= want_setup + setup_path_most;
        setups = setups && setup_ok;
        pair_rate_hz = hz;
        pair_ceiling_hz = rebase_ceiling;
        // A request at /2 against the far client: clamped to the ceiling,
        // never faster than it on the core's counter (each of its 256
        // bits at least HCLK / 6 MHz cycles long), every frame exact both
        // ways.
        Exchange e{};
        e.rate = SpiClock::div2;
        e.count = 32;
        const Outcome o = run_exchange(e);
        const uint32_t floor_cycles = static_cast<uint32_t>(256ULL * hz / rebase_ceiling);
        const bool wire = exact(e, o) && o.cycles >= floor_cycles;
        wires = wires && wire;
        pair_rate_hz = 0;
        pair_ceiling_hz = 0;
        console_drain_ticks();
        print(serial, "  ", hz / 1'000'000u, " MHz (bus ", bus / 1'000'000u, "): the engine's bus ",
              engine_bus / 1'000'000u, " MHz, the ceiling /", ceiling ? spi_division(*ceiling) : 0u,
              " (code ", want_code, " asked), /2 runs at ", div2_hz / 1000u,
              " kHz; 32 frames at /2: ", o.cycles, " cycles (", floor_cycles,
              " at least), ", exact(e, o) ? "exact both ways" : "NOT EXACT", crlf);
        print(serial, "    cs_setup_us = ", setup_asked_us, ": the request ", spent, " cycles longer than without ",
              "(", want_setup, " asked at this rate)", crlf);
    }
    console_drain_ticks();
    (void)brio::drained_switch<Ruler, Serial>([&] { return DynRounds::set_index(0); });
    (void)link_command_mode();
    bench.verdict("REBASE() FOLLOWS THE CLOCK: at 144, 96 and 48 MHz the engine's bus rate, the declared ceiling's "
                  "code and the rate /2 really runs at are what the new bus makes them",
                  books);
    bench.verdict("... and at each rate a request at /2 runs clamped to the ceiling - never faster than it on the "
                  "core's counter - exact both ways against the far client",
                  wires);
    bench.verdict("THE SELECT'S SETUP FOLLOWS THE CLOCK: at each rate a request's cs_setup_us of 40 spends 40 us of "
                  "the HCLK in force, within 320 cycles over (the letter's arithmetic)",
                  setups);
    bench.verdict("the suite's own rate is in force again, the command channel answering", command(Op::ping));
    pair_done();
}

// ===========================================================================
// p - the ceiling across a clock round, SCK counted on its own pad (z, no wire)
// ===========================================================================
//
// SPI1's second column - the host letter a counts on PB3 with TIM2 - listed in
// letter o's DynamicClock (144, 96 and 48 MHz; this letter uses 144 and 48),
// brought up at 48 MHz with a 400 kHz ceiling. The ceiling's arithmetic, PCLK2 being HCLK (clock.hpp's
// pclk2_hz_at): at 48 MHz /128 gives 375 kHz and /64 750, so the clamp is /128;
// at 144 MHz /256 gives 562.5 kHz, so no division honours 400 kHz there.
//  - THE CLAMP: a request at /2 runs at /128 - BR read back out of CTLR1 after it,
//    eight rising edges a frame on the pad, the burst no shorter than its wire;
//  - THE ROUND TO 144 MHz IS REFUSED before the switch (the host's prepare()
//    answers cannot): the rate still 48 MHz, the clamp still /128, the next
//    request as before;
//  - THE COMMIT THE HOST COULD NOT REFUSE: commit(144 MHz) called with no
//    prepare(), as the forced commit of a user without fail_over() and the
//    landing after a failed switch call it - the clock left at 48 MHz, so the
//    division is measured on the bus really in force: the clamp the SLOWEST
//    division, /256, and the burst no shorter than 256 periods a bit of 48 MHz;
//    fail_over(144 MHz) answering false with the same clamp; commit(48 MHz)
//    putting /128 back;
//  - A RELEASED HOST DOES NOT VETO: released with its ceiling standing, the round
//    to 144 MHz done (asked again, twice, if it does not come back: then the
//    suite's own clock task puts 144 MHz back and the letter fails and stops,
//    so no later letter runs at 48 MHz); then brought up
//    once more with no ceiling and released, so that letter o's rounds, which
//    list it too, meet no ceiling of this letter's.
// THE BOUND on a burst, derived: the span opens before start() and closes after
// it returns, and every SCK period of the burst lies inside it (start() completes
// a polled request inside itself); SCK is HCLK over the division and the ruler
// counts HCLK at the rate in force (the ticker is the clock's user), one source,
// so a burst of 16 frames takes at least 16 x 8 x division cycles, exactly, with
// nothing to add for a clock error; a tick or a console entry inside it only
// lengthens it. Bit /128 against /256 at 48 MHz: 16384 against 32768 cycles, the
// clamp's register read beside it. The edge count is exact: TIM2 counts SCK's
// rising edges, eight a frame (letter a's instrument, every code judged there).
using CeilClock = Dyn;
using CeilRounds = DynRounds;
constexpr uint32_t ceiling_400k = 400'000;
constexpr uint8_t ceil_top = 0;   // 144 MHz, the suite's rate
constexpr uint8_t ceil_low = 2;   // 48 MHz
constexpr uint16_t ceiling_frames = 16;

/// After a return round that did not come back: the suite's own rate put
/// back by its static clock task - the console drained first, on the tick -
/// and the console's divisor and the tick restarted at it, so the letters
/// after this one run at 144 MHz. Defined after main(), so that main() stays
/// the first user of the clock task and the images without letter p keep
/// their layout.
void restore_suite_rate();

/// A clamped burst: the request asks /2; what the pad, the register and the
/// core's counter say it ran at.
struct ClampedBurst {
    uint32_t cycles;
    uint32_t edges;
    SpiClock applied;
};

ClampedBurst clamped_burst() {
    fill_pattern(tx_buf, ceiling_frames, 0x3C);
    SckCounter::set_count(0);
    console_drain_ticks();
    Moved::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.len = ceiling_frames;
    r.clock = SpiClock::div2;
    r.engine = SpiEngine::polled;
    const uint32_t t0 = Ruler::now();
    (void)Moved::start(r);
    const uint32_t cycles = Ruler::now() - t0;
    return {cycles, SckCounter::count(), S1::clock()};
}

/// The burst's wire at `division`, in cycles of the HCLK in force (PCLK2 = HCLK).
constexpr uint32_t ceil_wire(uint32_t division) { return 8UL * ceiling_frames * division; }

bool burst_at(const ClampedBurst& b, SpiClock want) {
    return b.applied == want && b.edges == 8UL * ceiling_frames && b.cycles >= ceil_wire(spi_division(want));
}

void print_burst(const char* what, const ClampedBurst& b) {
    print(serial, "  ", what, ": BR /", spi_division(b.applied), ", ", b.edges, " rising edges on PB3 (want ",
          8UL * ceiling_frames, "), ", b.cycles, " cycles (the wire at /128 ", ceil_wire(128), ", at /256 ",
          ceil_wire(256), ")", crlf);
}

void tp_ceiling() {
    if (!sck_counter_arm()) {
        bench.verdict("TIM2's channel 2 takes the partial remap onto PB3", false);
        return;
    }
    console_drain_ticks();
    const bool low = CeilRounds::set_index(ceil_low) == RateChange::done;
    const bool up = Moved::init(CeilClock{}, ceiling_400k);
    const auto at_low = Moved::ceiling_clock();
    const ClampedBurst first = clamped_burst();

    // The round the ceiling cannot follow.
    console_drain_ticks();
    const RateChange refused = CeilRounds::set_index(ceil_top);
    const uint32_t hz_after = CeilClock::hz();
    const auto after_refusal = Moved::ceiling_clock();
    const ClampedBurst second = clamped_burst();

    // The commit with no prepare(), the rate left where it is.
    Moved::commit(CeilClock::rate_hz(ceil_top));
    const auto forced = Moved::ceiling_clock();
    const ClampedBurst slowest = clamped_burst();
    Moved::commit(CeilClock::rate_hz(ceil_low));
    const auto restored = Moved::ceiling_clock();
    const bool failed_over = Moved::fail_over(CeilClock::rate_hz(ceil_top));
    const auto over = Moved::ceiling_clock();
    Moved::commit(CeilClock::rate_hz(ceil_low));
    const ClampedBurst back = clamped_burst();

    // Released with its ceiling standing: no veto.
    Moved::release();
    SckCounter::enable(false);
    SckCounter::release();
    (void)Afio::remap(Remap::spi1, 0);
    console_drain_ticks();
    RateChange released_round = CeilRounds::set_index(ceil_top);
    // A return that did not come back is asked twice more: no later letter
    // may run at a rate the suite's static clock type does not name.
    for (uint8_t k = 0; k < 2u && released_round != RateChange::done; ++k) {
        settle_ms(10);
        released_round = CeilRounds::set_index(ceil_top);
    }
    const uint32_t hz_end = CeilClock::hz();
    if (hz_end != SysClock::hz) {
        restore_suite_rate();
        bench.verdict("the suite's 144 MHz in force again after the return round - the letter stops here, the "
                      "suite's rate put back by its own clock task",
                      false);
        return;
    }
    // No ceiling left behind for letter o's rounds (the gate SPI1's other
    // hosts open would make this one answer from its figures again).
    (void)Moved::init(clock);
    Moved::release();
    (void)Afio::remap(Remap::spi1, 0);

    console_drain();
    print(serial, "  at 48 MHz with a 400 kHz ceiling: init ", up ? "true" : "FALSE", ", the clamp /",
          at_low ? spi_division(*at_low) : 0u, crlf);
    print_burst("a request at /2", first);
    print(serial, "  the round to 144 MHz answered ", static_cast<uint8_t>(refused), " (refused is ",
          static_cast<uint8_t>(RateChange::refused), "), the rate ", hz_after / 1'000'000u, " MHz, the clamp /",
          after_refusal ? spi_division(*after_refusal) : 0u, crlf);
    print_burst("the next request at /2", second);
    print(serial, "  commit(144 MHz) with no prepare(): the clamp /", forced ? spi_division(*forced) : 0u, crlf);
    print_burst("a request at /2 on the 48 MHz in force", slowest);
    print(serial, "  commit(48 MHz): the clamp /", restored ? spi_division(*restored) : 0u,
          "; fail_over(144 MHz) answered ", failed_over ? "TRUE" : "false", ", the clamp /",
          over ? spi_division(*over) : 0u, crlf);
    print_burst("after commit(48 MHz) again", back);
    print(serial, "  released, the round to 144 MHz answered ", static_cast<uint8_t>(released_round), ", the rate ",
          hz_end / 1'000'000u, " MHz", crlf);

    bench.verdict("at 48 MHz the host comes up through the dynamic clock with a 400 kHz ceiling, the clamp /128 "
                  "(375 kHz; /64 makes 750), and a request at /2 runs at it - BR /128, eight edges a frame on the "
                  "pad, the burst no shorter than its wire (the letter's arithmetic)",
                  low && up && at_low == SpiClock::div128 && burst_at(first, SpiClock::div128));
    bench.verdict("A ROUND TO A RATE THE CEILING CANNOT FOLLOW IS REFUSED BEFORE THE SWITCH: at 144 MHz no division "
                  "honours 400 kHz (/256 makes 562.5), the round answers refused, the rate stays 48 MHz and the clamp "
                  "/128, the next request as before",
                  refused == RateChange::refused && hz_after == CeilClock::rate_hz(ceil_low) &&
                      after_refusal == SpiClock::div128 && burst_at(second, SpiClock::div128));
    bench.verdict("A COMMIT THE HOST COULD NOT REFUSE KEEPS THE SLOWEST DIVISION: commit(144 MHz) with no prepare() "
                  "leaves the clamp /256 - never none, never the /128 of the rate left - and the next request at /2 "
                  "runs at /256 of the bus in force, eight edges a frame, no shorter than its wire",
                  forced == SpiClock::div256 && burst_at(slowest, SpiClock::div256));
    bench.verdict("fail_over(144 MHz) answers false with the same clamp, and commit(48 MHz) puts /128 back, the "
                  "request after it at /128",
                  restored == SpiClock::div128 && !failed_over && over == SpiClock::div256 &&
                      burst_at(back, SpiClock::div128));
    bench.verdict("A RELEASED HOST DOES NOT VETO: released with its 400 kHz ceiling standing, the round to 144 MHz "
                  "done, the suite's rate in force again",
                  released_round == RateChange::done && hz_end == SysClock::hz);
}

// ===========================================================================
// x - the slip statistics (by name): each mode against both far serves
// ===========================================================================

/// Each transfer mode four times on each far serve - its engines and its
/// polled run - behind the polled host and behind the engines, the count
/// of exchanges not exact printed per cell. No verdict: the instrument
/// behind letter d's matrix.
void tx_slips() {
    bench.figures_only("figures for a person to read: no bound judges them");
    if (!need_peer()) {
        return;
    }
    PairHost::pad_speed(pair_pad_class);
    constexpr SpiClock rates[] = {SpiClock::div256, SpiClock::div64, SpiClock::div8};
    for (uint8_t ri = 0; ri < 3u; ++ri)
    for (uint8_t m = 0; m < 4; ++m) {
        print(serial, "  /", spi_division(rates[ri]), " mode ", m, ":");
        for (uint8_t cell = 0; cell < 5u; ++cell) {
            uint8_t bad = 0;
            uint16_t worst_count = 0xFFFF;
            for (uint8_t k = 0; k < 4u; ++k) {
                Exchange e{};
                e.cfg.mode = m;
                e.host_mode = static_cast<SpiMode>(m);
                e.rate = rates[ri];
                e.shape = (cell & 1u) != 0u ? Shape::engines : Shape::polled;
                if ((cell & 2u) != 0u) {
                    e.spare = spilink::spare_polled_pump;
                }
                if (cell == 4u) {
                    // the far client LISTENING, its MISO dark
                    e.spare = spilink::spare_receive_only;
                    e.read = false;
                    e.shape = Shape::polled;
                }
                e.seed_a = static_cast<uint8_t>(0x21u + 16u * m + 4u * cell + k);
                e.seed_b = static_cast<uint8_t>(0x93u + 16u * m + 4u * cell + k);
                const Outcome o = run_exchange(e);
                if (!exact(e, o)) {
                    ++bad;
                    if (o.r.count < worst_count) {
                        worst_count = o.r.count;
                    }
                }
            }
            print(serial, "  ", cell == 4u ? "write/far listening " : ((cell & 1u) != 0u ? "engines" : "polled"),
                  cell == 4u ? "" : ((cell & 2u) != 0u ? "/far run " : "/far dma "), bad, " of 4 bad");
            if (bad != 0u) {
                print(serial, " (the far client heard as few as ", worst_count, ")");
            }
        }
        print(serial, crlf);
    }
    pair_done();
}

/// The pair's letters, the second set, registered where the part links.
// ===========================================================================
// q - a handler beside the polled loop is a gap on the bus, against the peer (y)
// ===========================================================================
//
// SpiHost's polled receive loop keeps one frame in flight at every rate: it
// writes frame k + 1 only after reading frame k, so the clock waits for the
// read and nothing can overrun (20.2.7). TIM3's vector holds the core for
// hog_cycles of its own, an STK spin, every 5 us, longer than a frame, and the
// polled loop runs at /8 of PB1 (W = 128 HCLK cycles a frame, a half bit of 8)
// against the peer's DMA serve. The verdict: ten windows of ten exact both
// ways, status spi_ok, OVR never standing, the peer's count right, and the
// window longer than without the handler by what the arithmetic below allows.
//
// THE BOUND, in core cycles at 144 MHz. The handler's period is P = 720. One
// run holds the core for
//   hold_min = 300 + 16 + 25                           = 341   (the spin, the
//              hardware prologue's entry and exit, docs/ch32vx03/platform.md)
//   hold_max = 341 + 10 (the STATR load over PB1 the interrupt waits out) + 14
//              (the five instructions before the spin, the TIM3 store over PB1
//              among them) + 9 (a spin turn's overshoot, four instructions) + 5
//              (the three after it)                    = 379
// counted in tim3_handler's body in the release listing, the same on the V4B
// and the V4F, a leaf saving no f-register on either.
// A run longer than a frame always stalls the loop. RXNE rises half a bit before
// a frame's end (the CPHA = 0 sampling edge), and the loop's write of the next
// frame may stand just before the run: that frame ends at most W + H = 136
// after the run starts, H the half bit, so the bus idles for at least
// hold_min - 136 where the frame after it would have turned at once. A run can
// add at most its whole length, when it lands on the turn. So over a window of T
// cycles without the handler (ten windows measured, T_min and T_max), the runs
// that start inside it number at least floor(T_min / P), and
//   lower = floor(T_min / P) x (hold_min - 136)
//   upper = (T_max + hold_max + tick) x P / (P - hold_max) - T_min
// the second from T' <= T_max + (T' / P + 1) x hold_max + tick, with tick the
// one STK run the window can meet (hog_tick, counted beside hog_hold_max). Both
// are worst cases of the phase; neither is a figure chosen by eye.
constexpr uint32_t hog_hold_min = hog_cycles + 16u + 25u;
constexpr uint32_t hog_hold_max = hog_hold_min + 10u + 14u + 9u + 5u;
/// The STK's handler: the entry and exit, twelve instructions and a store to the
/// STK, the interrupted load.
constexpr uint32_t hog_tick = 16u + 25u + 16u + 10u;
constexpr uint32_t hog_frame_end = 136;   ///< W + the half bit
static_assert(hog_hold_min > hog_frame_end && hog_hold_max < hog_period);

struct HogTally {
    uint8_t exact = 0;
    uint8_t not_ok = 0;
    uint8_t overrun = 0;
    uint32_t cycles_min = 0xFFFF'FFFFUL;
    uint32_t cycles_max = 0;
    uint32_t runs = 0;
};

HogTally hog_series(bool hog, uint8_t rounds) {
    HogTally t{};
    hog_count = 0;
    console_drain();
    for (uint8_t k = 0; k < rounds; ++k) {
        Exchange e{};
        e.rate = SpiClock::div8;
        e.count = 64;
        e.seed_a = static_cast<uint8_t>(0x21u + 13u * k);
        e.seed_b = static_cast<uint8_t>(0x84u + 13u * k);
        hog_armed = hog;
        hog_overrun = false;
        const Outcome o = run_exchange(e);
        hog_armed = false;
        if (exact(e, o)) {
            ++t.exact;
        }
        if (o.status != spi_ok) {
            ++t.not_ok;
        }
        if (hog_overrun) {
            ++t.overrun;
        }
        if (o.cycles < t.cycles_min) {
            t.cycles_min = o.cycles;
        }
        if (o.cycles > t.cycles_max) {
            t.cycles_max = o.cycles;
        }
    }
    t.runs = hog_count;
    return t;
}

void tq_handler_gap() {
    if (!need_peer()) {
        return;
    }
    HogTim::init();
    (void)HogTim::configure(TimConfig{.prescaler = 0, .period = hog_period - 1u});
    HogTim::clear_flags(HogTim::update_flag);
    HogTim::interrupts(HogTim::update_interrupt, true);
    Pfic::enable(HogTim::irq());
    constexpr uint8_t rounds = 10;
    const HogTally quiet = hog_series(false, rounds);
    const HogTally held = hog_series(true, rounds);
    Pfic::disable(HogTim::irq());
    HogTim::interrupts(HogTim::update_interrupt, false);
    HogTim::release();
    const uint32_t lower = (quiet.cycles_min / hog_period) * (hog_hold_min - hog_frame_end);
    const uint32_t upper = static_cast<uint32_t>((static_cast<uint64_t>(quiet.cycles_max) + hog_hold_max + hog_tick) *
                                                 hog_period / (hog_period - hog_hold_max)) -
                           quiet.cycles_min;
    const uint32_t longer_min = held.cycles_min > quiet.cycles_max ? held.cycles_min - quiet.cycles_max : 0u;
    const uint32_t longer_max = held.cycles_max > quiet.cycles_min ? held.cycles_max - quiet.cycles_min : 0u;
    print(serial, "  the polled loop at /8 of PB1 (128 cycles a frame), 64 frames:", crlf);
    print(serial, "  no handler: ", quiet.exact, " of ", rounds, " exact, a window ", quiet.cycles_min, "..",
          quiet.cycles_max, " cycles", crlf);
    print(serial, "  the handler every ", hog_period, " cycles, ", held.runs, " runs: ", held.exact, " of ", rounds,
          " exact, ", held.not_ok, " not spi_ok, OVR ", held.overrun, ", a window ", held.cycles_min, "..",
          held.cycles_max, " cycles", crlf);
    print(serial, "  longer by ", longer_min, "..", longer_max, " cycles; the arithmetic allows ", lower, "..", upper,
          crlf);
    bench.verdict("the control: with no handler bound, ten 64-frame windows exact both ways", quiet.exact == rounds);
    bench.verdict("A HANDLER LONGER THAN A FRAME, every 5 us, IS A GAP ON THE BUS: ten of ten windows exact both ways, "
                  "status spi_ok, the peer's count right, OVR never standing",
                  held.exact == rounds && held.not_ok == 0u && held.overrun == 0u);
    bench.verdict("the window is longer than without the handler by what the arithmetic allows, and the handler ran",
                  longer_min >= lower && longer_max <= upper && held.runs >= rounds * (quiet.cycles_min / hog_period));
    (void)link_command_mode();
    bench.verdict("the command channel is back", command(Op::ping));
    pair_done();
}

template <bool on = has_pair>
void register_pair_letters() {
    if constexpr (on) {
        if constexpr (brio::test_letters_carry_any("djklmnoqrt")) {
            bench.peer_proof(pair_answers, peer_wire);
        }
        bench.second_letter('d', "THE PEER: the command channel, the matrix, the dummy, the loss, the select, a "
                                 "stress",
                            td_peer);
        bench.second_letter('j', "THE LADDER: every code, every host shape, the far engines and the far run",
                            tj_ladder);
        bench.second_letter('k', "THE EXTENDED EXCHANGE: 16-bit frames, the CRC, the receive-only window",
                            tk_extended);
        bench.second_letter('l', "THE ROLES INVERT: this chip's client runs under the far host", tl_client);
        bench.second_letter('m', "THE HARDWARE SELECT: MODF from a second chip, SSOE framing the far client",
                            tm_select);
        bench.second_letter('n', "the demoted host: a mode fault mid-transaction ends the block, the next runs",
                            tn_recover);
        bench.second_letter('o', "REBASE(): the engine at three rates of a DynamicClock against the far client",
                            to_rebase);
        bench.second_letter('q', "A HANDLER BESIDE THE POLLED LOOP IS A GAP ON THE BUS: longer than a frame, every 5 us",
                            tq_handler_gap);
        bench.second_letter('r', "THE NEXT REQUEST WITH NOTHING CALLED: stalls and transfer errors, the far client's judgement",
                            tr_next_request);
        bench.second_letter('t', "THE ENGINE A REQUEST NAMES, the far client's judgement: one frame, a refusal, the command rule",
                            tt_engine_named);
        bench.letter('x', "the slip statistics against the peer: each mode, both far serves (no verdict)", tx_slips,
                     false);
    }
}

// ===========================================================================
// The menu
// ===========================================================================

void banner() {
    print(serial, crlf, "test_vx03_spi - the SPI of RM ch. 20", crlf,
          "  SPI1: the PA7-PA6 strap is the loopback (PA8 is the node's third pad and is never "
          "driven); PA4 is left an input, so SPI1 is software-selected only",
          crlf);
    if constexpr (has_pair) {
        print(serial, "  THE PAIR on SPI", pair_spi, " column ", pair_code, ": NSS P", pair_pins.nss.port,
              pair_pins.nss.pin, ", SCK P", pair_pins.sck.port, pair_pins.sck.pin, ", MISO P", pair_pins.miso.port,
              pair_pins.miso.pin, ", MOSI P", pair_pins.mosi.port, pair_pins.mosi.pin,
              " to the far board running `spi_peer` - the letters of `y`, which FAIL without it", crlf);
    }
    if constexpr (has_spi3) {
        print(serial, "  SPI3: PA15/PB3/PB4/PB5 wired to SPI2's PB12..PB15 for letters h and i, "
                      "each wire looked for first",
              crlf);
    }
    bench.menu();
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) {
    console_entries = console_entries + 1u;
    (void)Serial::isr();
}

/// Letter q's handler, longer than a frame: hog_cycles of its own, an STK
/// spin (the restart folded in), bound leaf: it calls nothing and touches no
/// f-register.
BRIO_CH32_LEAF_VECTOR(tim3_handler) {
    HogTim::clear_flags(HogTim::update_flag);
    const uint32_t period = SysClock::hz / brio::Ticker::ticks_per_second;
    const uint32_t t0 = brio::stk()->CNTL;
    for (;;) {
        const uint32_t t = brio::stk()->CNTL;
        const uint32_t d = t >= t0 ? t - t0 : t + period - t0;
        if (d >= hog_cycles) {
            break;
        }
    }
    hog_count = hog_count + 1u;
}




/// SPI1's engines: one vector per channel on this family, each servicing
/// its own - the receive channel's a block's one interrupt, the transmit
/// channel's armed for an error alone - for the waited host (letters a, c
/// and g) or for letter c's arbiter.
[[gnu::always_inline]] inline void spi1_engine_done(bool done) {
    if (!done) {
        return;
    }
    end_seen();
    if (bus_ao_live) {
        brio::post<kl::SpiArb>(brio::TransferDone{Dma1::status()});
    } else {
        host_done = true;
    }
}
BRIO_CH32_VECTOR(dma1_channel2_handler) {
    spi1_dma_entries = spi1_dma_entries + 1u;
    if (moved_dma_live) {
        spi1_engine_done(MovedDma::dma_rx_isr());
    } else if (dma_host_live || bus_ao_live) {
        spi1_engine_done(Dma1::dma_rx_isr());
    }
}
BRIO_CH32_VECTOR(dma1_channel3_handler) {
    spi1_dma_entries = spi1_dma_entries + 1u;
    if (moved_dma_live) {
        spi1_engine_done(MovedDma::dma_tx_isr());
    } else if (dma_host_live || bus_ao_live) {
        spi1_engine_done(Dma1::dma_tx_isr());
    }
}

BRIO_CH32_VECTOR(spi1_handler) {
    spi1_isr_entries = spi1_isr_entries + 1u;
    if (txe_mode) {
        // Letter f's transmit stream: the next frame on each TXE, the
        // interrupt silenced after the last.
        txe_entries = txe_entries + 1u;
        if ((S1::isr() & SpiFlag::txe) != 0u) {
            const uint16_t k = txe_next;
            if (k < txe_count) {
                S1::data8(tx_buf[k]);
                txe_next = static_cast<uint16_t>(k + 1u);
            } else {
                S1::txe_interrupt(false);
                txe_mode = false;
            }
        }
        return;
    }
    if (err_mode) {
        err_isr_entries = err_isr_entries + 1u;
        err_isr_flags = err_isr_flags | S1::isr();
        S1::error_interrupt(false);
        return;
    }
    // The engined hosts' error line: a frame a starved receive channel lost
    // ends the block here (SpiHost::error_isr(), letter u). The polled hosts
    // arm no interrupt of the block, and letter c's polled read asks that
    // this vector see no entry.
    if (moved_dma_live) {
        spi1_engine_done(MovedDma::error_isr());
    } else if (dma_host_live || bus_ao_live) {
        spi1_engine_done(Dma1::error_isr());
    }
}

/// SPI2's engines, the same way round: letters a and g's, and on the
/// CH32V203 the pair's (the same class there) - under letter n's timed
/// arbiter there.
[[gnu::always_inline]] inline void spi2_engine_done(bool done) {
    if (!done) {
        return;
    }
    end_seen();
    if constexpr (pair_spi == 2u) {
        if (pair_bus_live) {
            brio::post<kt::PairArb>(brio::TransferDone{PairDma::status()});
            return;
        }
    }
    host_done = true;
}
BRIO_CH32_VECTOR(dma1_channel4_handler) {
    if (dma_host_live || pair_dma_live || pair_bus_live) {
        spi2_engine_done(Spi2Dma::dma_rx_isr());
    }
}
BRIO_CH32_VECTOR(dma1_channel5_handler) {
    if (dma_host_live || pair_dma_live || pair_bus_live) {
        spi2_engine_done(Spi2Dma::dma_tx_isr());
    }
}

/// SPI2's vector: the pair's error source (letter m), and the engined host's
/// error line on SPI2 - letters a and g's, and on the CH32V203 the pair's,
/// whose frame a starved receive channel lost ends the block here.
BRIO_CH32_VECTOR(spi2_handler) {
    if constexpr (pair_spi == 2u) {
        if (pair_err_live) {
            pair_err_entries = pair_err_entries + 1u;
            pair_err_flags = pair_err_flags | PairS::isr();
            PairS::error_interrupt(false);
            return;
        }
    }
    if constexpr (has_two_spi) {
        if (dma_host_live || pair_dma_live || pair_bus_live) {
            spi2_engine_done(Spi2Dma::error_isr());
        }
    }
}

/// SPI3's engines on DMA2, the CH32V303's pair - under letter n's timed
/// arbiter too; nothing names them on the other series.
[[gnu::always_inline]] inline void spi3_engine_done(bool done) {
    if (!done) {
        return;
    }
    end_seen();
    if (pair_bus_live) {
        brio::post<kt::PairArb>(brio::TransferDone{PairDma::status()});
    } else {
        host_done = true;
    }
}
BRIO_CH32_VECTOR(dma2_channel1_handler) {
    if constexpr (pair_spi == 3u) {
        if (pair_dma_live || pair_bus_live) {
            spi3_engine_done(PairDma::dma_rx_isr());
        }
    }
}
BRIO_CH32_VECTOR(dma2_channel2_handler) {
    if constexpr (pair_spi == 3u) {
        if (pair_dma_live || pair_bus_live) {
            spi3_engine_done(PairDma::dma_tx_isr());
        }
    }
}

/// SPI3's vector, the CH32V303's: the pair's error source (letter m) and its
/// engined host's error line. On the other series the body is empty and
/// nothing in the vector table names it.
BRIO_CH32_VECTOR(spi3_handler) {
    if constexpr (pair_spi == 3u) {
        if (pair_err_live) {
            pair_err_entries = pair_err_entries + 1u;
            pair_err_flags = pair_err_flags | PairS::isr();
            PairS::error_interrupt(false);
            return;
        }
        if (pair_dma_live || pair_bus_live) {
            spi3_engine_done(PairDma::error_isr());
        }
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    third_pad_idle();
    // The pair's engines' controller: DMA1 for SPI2, DMA2 for SPI3.
    Dma<PairS::dma_tx_slot.controller>::open();

    bench.letter('a', "the rates: every BR code, and the clock counted on its own pad", ta_rates);
    bench.letter('b', "the host with its MISO held by its own port, no wire", tb_held);
    bench.letter('c', "THE LOOPBACK on SPI1: the polled loops, the ladder to 36 MHz, the engines, the arbiter",
                 tc_loop);
    bench.letter('e', "the flags, the vectors, the line modes, the disable rule", te_flags);
    bench.letter('f', "a polled wait that runs out, and the transmit interrupt", tf_stalled_txe);
    bench.letter('g', "the engine a request names: one frame, the refusals, the command rule, the costs",
                 tg_two_ways);
    bench.letter('s', "WHEN A REQUEST ENDS THE WIRE HAS ENDED: SCK read at the end, every mode, both engines", ts_select_rule);
    bench.letter('v', "OVR AND ITS CLEAR on the resource: what raises it, which reads clear it, the verbs", tv_overrun);
    bench.letter('u', "A STARVED RECEIVE CHANNEL: an engined block under a copy that outranks it ends", tu_starved);
    bench.letter('p', "THE CEILING ACROSS A CLOCK ROUND: the refusal, the slowest division, SCK counted on its pad",
                 tp_ceiling);
    register_spi3_letters();
    register_pair_letters();

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL144" : "FAILED",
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
    console_drain_ticks();
    (void)SysClock::init();
    Serial::commit(SysClock::hz);
    brio::Ticker::commit(SysClock::hz);
}
}  // namespace
