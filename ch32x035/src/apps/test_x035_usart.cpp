// test_x035_usart - the reference bench suite for the USARTs of the
// CH32X035 (RM ch. 14): the divisor in HCLK, the frame formats and the
// refusals, the modes and the exclusions the chapter states between them,
// a frame's own length on the wire timed by the transmitter, the break,
// the column the probe's pads forbid - and, across the desk's link to a
// CH32V006's usart_peer, the bytes, the rates as a foreign receiver times
// them, the HSI against a crystal where the far board fits one, and what
// only a second chip can drive.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// THE CONSOLE IS USART2 on PA2/PA3 over the probe's serial. The instance
// under test is USART4 on its default column, PB0 (TX) and PB1 (RX) -
// the desk's link (docs/boards/weact-ch32x035f8.md): PB0 wired to the
// CH32V006F8U6's PD3 (its USART2 RX on column 3), PB1 to its PD2 (TX).
// The suite has TWO SETS:
//
//  - `z`, THE SINGLE-BOARD LETTERS, runnable with the far board dark (its
//    console, or its usart_peer searching: either leaves both link pads
//    floating inputs, usart_link.hpp's dark discipline): letters d, e and
//    h transmit on PB0 into that input and judge nothing the far end does,
//    and letter i drives PB1 itself, as a GPIO output, into the far end's
//    floating TX pad.
//  - `y`, THE TWO-BOARD LETTERS, against the CH32V006 running usart_peer:
//    driven in band over the link itself (usart_link.hpp), its rendezvous
//    a letter, and every leg judged from what the far chip reports. A
//    peer that never answered in this boot declines each letter with the
//    reason (a skip); one that answered and falls silent FAILS it. A leg
//    the peer REFUSES (a
//    capability its silicon has not got) is SKIPPED with the reason and
//    judges nothing. THE FAR CLOCK: the WeAct board fits no crystal, so the
//    peer runs its HSI's PLL and its calibrate times this end against that
//    HSI (IDENT's xtal = 0). The rate error's onset (m) needs only the two
//    clocks' ratio, a figure good to a few tenths of a per cent there, and
//    is judged; the spans judged within 500 ppm of a reference leg taken
//    back to back - the rates (k), the odd stops (l), the transmit engine's
//    gaps (s) - are printed and skipped, because two RC oscillators
//    wander between two legs by more than that bound (judge_span() below
//    has the figures); the HSI's absolute error and its trim (j) need a
//    crystal and decline with the reason. Every byte-exact verdict of
//    those letters is judged on either peer.
//
// What is exercised, letter by letter:
//   a  the divisor: the console's BRR for 115200 at 48 MHz, the rate it
//      really gives, and the arithmetic at the chapter's 3 Mbaud edge
//   b  the frame, register by register on USART4 with the port disabled:
//      8N1, 8E1, 7O1, 9N1 and the stop codes as CTLR1 and CTLR2 hold them,
//      and the refusals - 7N1, a divisor below 16
//   c  the modes and their exclusions, register by register: LIN, half
//      duplex, IrDA, the smartcard and the synchronous clock, each refused
//      where 14.4 .. 14.7 say it must be and each read back where it is not
//   d  a frame's length: one byte of the console timed from the DATAR write
//      to TC on the STK counter, against ten bit times of the divisor; and
//      a run of frames timed against its wire at the rate asked, on the
//      console at 115200 and on USART4 (PB0) at 115200, 1 and 3 Mbaud
//   e  the break: USART4 opened on PB0/PB1, SBK set, and the time until the
//      hardware clears it on the break frame's stop bit
//   f  USART3's code 1 puts TX and RX on PC18/PC19, the debug port's pads:
//      init() answers false while the probe owns them, and touches nothing
//   i  THE RELEASE CONTRACT ON THE SAME OWNER: USART4's receive request left
//      standing across release() (DMAR set, a frame in DATAR - driven onto
//      PB1 as a GPIO output, the far board dark - the gate closed), then
//      init() again: the ring empty before any frame, the next burst whole;
//      the control, the reset left out, showing the held request as one item
//   h  half duplex on PB0 alone: the receiver does NOT hear the instance's
//      own frames (14.5's "the TX and RX pins connected internally" is the
//      receive path letter p proves with a second chip), measured
//   j  (y) the rendezvous - ping, IDENT (a CH32V006 peer, on a crystal or
//      not), a bad checksum, a desync, the refusals, a stand-off acked and
//      timed by the peer's silence - and, with a crystal peer only, THE HSI
//      AGAINST THE CRYSTAL: the
//      peer's span of a gapless run at 1 Mbaud (a divisor of 48, exact),
//      three times; then HSITRIM stepped a step at a time and each step
//      timed the same way, the trim back at its centre after
//   k  (y) the rates across the wire: 115200 to 3 Mbaud, echoed byte by
//      byte, then timed by the FOREIGN receiver against HSI / BRR; the
//      transport's bytes at 115200, 1 and 3 Mbaud; the interrupt
//      transport's sustained receive swept to its ceiling - its vector
//      placed in SRAM by this program, the binding below - and the SAME
//      SWEEP ON THE DMA ENGINES (USART4 transmits on channel 1, receives on
//      8): 8192 frames at each rate to 3 Mbaud, every byte judged in
//      sequence, the vectors counted; full duplex at 3 Mbaud on both
//   l  (y) the frame matrix across the wire: 8N1, 8E1, 8O1, 7E1, 7O1, 9N1,
//      8N2, and half and one-and-a-half stop bits - each echoed, and the
//      two odd stops timed as frames of 9.5 and 10.5 bits
//   m  (y) the receiver's errors from a foreign sender: PE, FE onset
//      against a uniform rate error (the chapter's "not less than 3 %",
//      14.3), glitches on the idle line, ORE from a run read late, a break
//   n  (y) the peer's engine shapes: a bit-banged frame, one stretched
//      cell - clean up to the stretch 14.3's 3 per cent covers on the
//      clocks' ratio, the onset printed - a LIN break ahead of a frame
//   o  (y) the modes on a wire: mute woken by an address mark and by an
//      idle line, IrDA between two WCH SIR codecs in normal mode and in
//      low-power mode at one prescaler, LIN's break detection at both
//      lengths
//   p  (y) half duplex on PB0 hearing a frame the peer drives onto that
//      wire from its RX pad (drive_rxd)
//   q  (y) the error flags' clear under a receive channel: a parity error
//      from the far chip stands in STATR though the channel read DATAR, and
//      still stands after a second read with no status read between; with
//      one between, whether the channel's read performs the clear is
//      printed; and a run of eight errored frames into a ring with no
//      transmit engine, every byte stored, the count of errors printed
//   r  (y) the priority rule: 8192 frames at 3 Mbaud into the engined ring
//      at very_high while 2 KB copies run back to back on a lower channel
//      at low - and the control, the ring told to rank low
//   s  (y) the transmit engine's blast: 4096 frames through the ring of
//      256, timed by the far chip against the polled blast, each rate to
//      3 Mbaud, the completion's body timed - IN BOTH PLACEMENTS: the
//      suite's port with its restart in SRAM, gapless at every rate, and
//      its flash twin, gapless to 1.5 Mbaud and idle above it for no more
//      than the restart outlasts the frame the shifter holds
//   t  (y) THE RECEIVE VECTOR'S GUARDS on the engined port: a block armed
//      above the ring (channel 5 at very_high) under the far chip's burst -
//      with the vector held off, the overrun with nothing to take cleared on
//      the probe's entry; with it running and the ring starved 8.2 ms, the
//      stall bound giving a live channel up once - and the next burst whole
//   u  (y) THE IDLE LINE UNDER THE CHANNEL'S CLEAR, frame by frame: groups of
//      one and of two frames into a one-shot channel 8, STATR read once
//      after each - the first group's IDLE judged, and whether one frame
//      after an idle that was read raises IDLE printed
//   v  (y) PE IN FULL DUPLEX: the peer's 1024 odd-parity frames into an even
//      receiver while this end transmits, the write held 40 us after a
//      status read that found no frame (a clearing write would lose some
//      four frames in ten), the transport counting every one; then 7E1
//      frames whose parity bit is a one, delivered as their seven data bits
//
// THE SUPPLY at boot: the voltage detector at 3.0 V (pwr.hpp); an image
// that drives a link pad from a sagging rail refuses every letter and
// says so.
//
// THE CH32X035's 62 KB HOLD THE SUITE AS TWO IMAGES (the build's group
// axis): -1 the single-board letters, -2 the two-board key.
//
// build: boards = x035f8
// build: groups = abcdefhi,jklmnopqrstuv
// build: monitor_speed = 115200

#include <stdint.h>
#include <span>

#include "ch32x035/afio.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/pwr.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/usart.hpp"
#include "util/placement.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "../../../avrxt/src/apps/usart_link.hpp"

using P = brio::Ch32x035Platform<>;
using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<2, P>;
constexpr Serial serial;

using Loop = Uart<4, P>;                 // PB0 TX, PB1 RX
// The same instance on both DMA engines: USART4 transmits on channel 1 and
// receives on channel 8 (ch32x035/dma_engine.hpp's table), the receive
// ring at very_high (the transport's default) - and the control of letter
// r, the ring told to rank LOW.
// THE SUITE OPTS INTO SRAM for the engined port (util/placement.hpp's
// InRam): letter s judges its block restart gapless at 3 Mbaud. Its FLASH
// TWIN, the default a program gets, is letter s's other leg; the control
// of letter r keeps the default too (its subject is the receive ring's
// rank, not the restart).
using Engined = Uart<4, P, 512, 256, UartFormat{}, DmaTxEngine<1>, DmaRxEngine<8>, 0, UartOptions{}, InRam>;
using EnginedFlash = Uart<4, P, 512, 256, UartFormat{}, DmaTxEngine<1>, DmaRxEngine<8>>;
using EnginedLow = Uart<4, P, 512, 256, UartFormat{}, DmaTxEngine<1>, DmaRxEngine<8>, 0,
                        UartOptions{.rx_priority = DmaPriority::low}>;
/// Letter q's ring with NO transmit engine: the receive channel's ring
/// beside the interrupt transmitter, which serves TXE from the same vector.
using RingOnly = Uart<4, P, 512, 256, UartFormat{}, NoDmaEngine, DmaRxEngine<8>>;
// USART4's receive request, the owner of channel 8 in this image (one owner
// a channel, util/dma_owner.hpp): the ports' receive engines claim it, and
// the letters that arm an engine or program the channel by hand there name it.
using U4Rx = DmaOwner<DmaPeriph::usart, 4, DmaSignal::rx>;
/// Which transport owns USART4 and its two channels: the vectors serve it.
enum class U4Owner : uint8_t { irq, engined, engined_flash, engined_low, ring_only, parity, seven };
volatile U4Owner u4_owner = U4Owner::irq;
volatile uint32_t u4_entries = 0;
volatile uint32_t dma_entries = 0;
volatile uint32_t dma_body_sum = 0;   ///< cycles inside Engined::dma_isr(), summed
volatile uint32_t dma_body_max = 0;
/// Letter r's load: memory-to-memory blocks on channel 5 - a LOWER number
/// than the ring's 8 - at the copy engine's default level, polled.
using CopyLoad = DmaCopyEngine<5>;
using Tx4 = Pin<'B', 0>;
using Rx4 = Pin<'B', 1>;
using U4 = Usart<4>;
using Debug3 = Uart<3, P, 16, 16, UartFormat{}, NoDmaEngine, NoDmaEngine, 1>;

constexpr char second_key = brio::second_key_for("jklmnopqrstuv", 'y');
TwoKeyTestBench<Serial, second_key> bench;

/// The suite's ruler (util/test_wait.hpp): the kernel ticker's composed
/// cycles(), the tick count and STK's position, for every wait with
/// interrupts enabled.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// The bare STK count, for the spans letters d and e take with interrupts
/// MASKED, where the tick count stops and the composed ruler cannot serve:
/// one load, a difference exact under one period of the counter (48000
/// cycles, the ticker's millisecond).
uint32_t cycles_now() { return stk()->CNTL; }
uint32_t cycles_between(uint32_t from, uint32_t to) {
    const uint32_t period = stk()->CMPLR + 1u;
    return to >= from ? to - from : to + period - from;
}
/// The longest masked wait on that count: half its period, so the fold
/// stays exact with the late read's margin.
constexpr uint32_t masked_bound = SysClock::hz / Ticker::ticks_per_second / 2u;

/// Every console byte off the wire, bounded (util/test_wait.hpp);
/// false when the console did not go idle within 200 ms.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

// ---------------------------------------------------------------------------
// a - the divisor
// ---------------------------------------------------------------------------
void ta_divisor() {
    const uint16_t brr = Usart<2>::brr();
    print(serial, "  USART2 BRR=", brr, " (", brr >> 4, " + ", brr & 0xFu, "/16) -> ",
          Serial::actual_baud(SysClock::hz), " baud", crlf);
    bench.verdict("the console's divisor is HCLK / baud, rounded: 417 at 48 MHz", brr == 417u);
    bench.verdict("the rate it gives is within 0.1 per cent of 115200",
                  Serial::actual_baud(SysClock::hz) > 115085u && Serial::actual_baud(SysClock::hz) < 115315u);
    bench.verdict("3 Mbaud is reachable at 48 MHz (a divisor of exactly 16) and 3.2 is not",
                  Serial::can_baud(SysClock::hz, 3'000'000) && !Serial::can_baud(SysClock::hz, 3'200'000));
}

// ---------------------------------------------------------------------------
// b - the frame, register by register
// ---------------------------------------------------------------------------
void tb_frames() {
    U4::bus_clock(true);
    U4::reset();
    struct Case {
        UartFormat f;
        uint16_t ctlr1;
        uint16_t ctlr2;
        const char* name;
    };
    const Case cases[] = {
        {{UartBits::eight, UartParity::none, UartStop::one}, 0, 0, "8N1"},
        {{UartBits::eight, UartParity::even, UartStop::one}, usart_m | usart_pce, 0, "8E1"},
        {{UartBits::seven, UartParity::odd, UartStop::two}, static_cast<uint16_t>(usart_pce | usart_ps),
         static_cast<uint16_t>(2u << usart_stop_shift), "7O2"},
        {{UartBits::nine, UartParity::none, UartStop::one_and_half}, usart_m,
         static_cast<uint16_t>(3u << usart_stop_shift), "9N1.5"},
    };
    bool all = true;
    for (const Case& c : cases) {
        const bool ok = U4::configure(c.f, 417);
        const uint16_t c1 = U4::regs().CTLR1;
        const uint16_t c2 = U4::regs().CTLR2;
        print(serial, "  ", c.name, ": CTLR1=", hex(c1), " CTLR2=", hex(c2), crlf);
        all = ok && c1 == c.ctlr1 && c2 == c.ctlr2 && U4::brr() == 417u && all;
    }
    bench.verdict("every frame lands in CTLR1 and CTLR2 as the chapter spells it, and BRR too", all);
    bench.verdict("seven data bits with no parity bit are refused",
                  !U4::configure(UartFormat{UartBits::seven, UartParity::none, UartStop::one}, 417));
    bench.verdict("a divisor below 16 is refused", !U4::set_brr(15) && U4::brr() == 417u);
    U4::reset();
    U4::bus_clock(false);
}

// ---------------------------------------------------------------------------
// c - the modes and their exclusions
// ---------------------------------------------------------------------------
void tc_modes() {
    U4::bus_clock(true);
    U4::reset();
    (void)U4::configure(UartFormat{}, 417);

    const bool lin = U4::lin(LinConfig{true, false}) && U4::lin_enabled() &&
                     (U4::regs().CTLR2 & usart_lbdl) != 0u;
    const bool hd_refused_under_lin = !U4::half_duplex(true);
    const bool irda_refused_under_lin = !U4::irda(IrdaConfig{});
    U4::lin_off();
    bench.verdict("LIN takes its bits, and half duplex and IrDA are refused under it",
                  lin && hd_refused_under_lin && irda_refused_under_lin);

    const bool hd = U4::half_duplex(true) && U4::half_duplex();
    const bool lin_refused_under_hd = !U4::lin(LinConfig{});
    const bool sc_refused_under_hd = !U4::smartcard(SmartcardConfig{});
    (void)U4::half_duplex(false);
    bench.verdict("half duplex takes HDSEL, and LIN and the smartcard are refused under it",
                  hd && lin_refused_under_hd && sc_refused_under_hd);

    (void)U4::stop_bits(UartStop::two);
    const bool irda_refused_two_stops = !U4::irda(IrdaConfig{});
    (void)U4::stop_bits(UartStop::one);
    const bool irda = U4::irda(IrdaConfig{true, 7}) && U4::irda_enabled() && U4::prescaler() == 7u &&
                      (U4::regs().CTLR3 & usart_irlp) != 0u;
    const bool stops_refused_under_irda = !U4::stop_bits(UartStop::two);
    const bool normal_psc_refused = !irda_valid(IrdaConfig{false, 2});
    U4::irda_off();
    bench.verdict("IrDA refuses two stop bits, takes the low-power prescaler, and holds "
                  "the stop bits at one while it is on",
                  irda_refused_two_stops && irda && stops_refused_under_irda && normal_psc_refused);

    const bool sc = U4::smartcard(SmartcardConfig{true, 12, 5}) && U4::smartcard_enabled() &&
                    U4::guard_time() == 12u && U4::prescaler() == 5u &&
                    (U4::regs().CTLR2 & usart_stop_mask) == (3u << usart_stop_shift) &&
                    (U4::regs().CTLR2 & usart_clken) != 0u &&
                    (U4::regs().CTLR3 & usart_nack) != 0u;
    U4::smartcard_off();
    const bool clock_left_running = (U4::regs().CTLR2 & usart_clken) != 0u;
    const bool sync_off = U4::synchronous_off();
    bench.verdict("the smartcard takes its guard time, prescaler, 1.5 stops, CLKEN and NACK",
                  sc);
    bench.verdict("and smartcard_off() leaves the card clock to synchronous_off()",
                  clock_left_running && sync_off && !U4::synchronous_enabled());

    U4::transmitter(true);
    const bool sync_refused_under_te = !U4::synchronous(UsartSyncConfig{});
    U4::transmitter(false);
    const bool sync = U4::synchronous(UsartSyncConfig{true, true, true}) && U4::synchronous_enabled() &&
                      (U4::regs().CTLR2 & (usart_cpol | usart_cpha | usart_lbcl)) ==
                          (usart_cpol | usart_cpha | usart_lbcl);
    (void)U4::synchronous_off();
    bench.verdict("the synchronous clock is refused while TE is set, and takes CPOL, CPHA "
                  "and LBCL with the port disabled",
                  sync_refused_under_te && sync);

    (void)U4::flow_control(true, true);
    const bool flow = U4::rts_enabled() && U4::cts_enabled();
    (void)U4::flow_control(false, false);
    bench.verdict("the flow-control pair takes RTSE and CTSE", flow);

    const bool mute_cfg = U4::mute_mode(MuteConfig{MuteWake::address_mark, 9}) &&
                          (U4::regs().CTLR2 & usart_add_mask) == 9u &&
                          (U4::regs().CTLR1 & usart_wake) != 0u;
    const bool muted = U4::mute() && U4::muted();
    U4::unmute();
    bench.verdict("mute mode takes the address-mark wake and the address, and RWU",
                  mute_cfg && muted && !U4::muted());
    U4::reset();
    U4::bus_clock(false);
}

// ---------------------------------------------------------------------------
// d - a frame's length, and the rate on the wire
// ---------------------------------------------------------------------------

/// THE RATE ON THE WIRE, which neither a frame against its own divisor nor
/// a loop can tell - both ends of a loop share one divisor, and a frame
/// measured against BRR is the divisor measuring itself: `n` 8N1 frames
/// polled into `U`'s DATAR on TXE - the data register one frame ahead of
/// the shifter, so the line never idles - timed on the ticker's cycle
/// count from the first store to TC, against `n` x 10 bit times at the
/// rate ASKED, HCLK / `baud`; in thousandths. The port must be idle, its
/// transport's ring empty (the transmit interrupt disarmed).
template <typename U>
uint32_t wire_permille(uint32_t baud, uint32_t n) {
    const uint64_t wire = 10ull * n * SysClock::hz / baud;
    U::clear_flags(usart_tc);
    const uint32_t t0 = Ticker::cycles();
    for (uint32_t i = 0; i < n; ++i) {
        while (!U::tx_empty() && Ticker::cycles() - t0 < 4u * wire) {
        }
        U::write_data(static_cast<uint8_t>('0' + (i % 64u)));
    }
    while (!U::tx_complete() && Ticker::cycles() - t0 < 4u * wire) {
    }
    return static_cast<uint32_t>(1000ull * (Ticker::cycles() - t0) / wire);
}

/// THE TICK'S COST TO A POLLED LOOP, measured in this image: the ruler read
/// back to back for three tick periods, the console drained by the caller;
/// the longest step between two reads is one read plus the tick's handler
/// with its entry and exit, nothing else being armed - what a tick landing
/// in a polled loop's turn adds to that turn.
uint32_t tick_step() {
    constexpr uint32_t period = SysClock::hz / Ticker::ticks_per_second;
    uint32_t last = Ticker::cycles();
    const uint32_t t0 = last;
    uint32_t worst = 0;
    while (last - t0 < 3u * period) {
        const uint32_t now = Ticker::cycles();
        worst = now - last > worst ? now - last : worst;
        last = now;
    }
    return worst;
}

/// THE BOUNDS OF A RUN, in thousandths of its wire time (wire_permille()).
/// The transmitter and the ruler run on one clock, HCLK, so no oscillator's
/// error enters: what moves a run off its wire is code arithmetic.
///  - Below: the frames themselves, `n` x 10 bit times of `brr` cycles each
///    (the divisor's own rounding, 0.8 thousandths slow for 417 at 115200),
///    since the run spans them from before the first store to TC.
///  - Above: those, plus one bit for the first frame's start (the
///    transmitter shifts on its own bit clock, HCLK / 16 / USARTDIV in
///    figure 14-1, so a frame waits for its next edge, a bit at most), plus a
///    tick step (tick_step()) for every tick the run can hold - its span in
///    tick periods and two more, the run lasting barely past its wire - and
///    two steps more for the loop's first store and TC seen a turn late
///    (each turn a ruler read and a flag load, under a step). The loop keeps
///    DATAR a frame ahead: its turn, a composed read (76 cycles,
///    docs/ch32x035/platform.md) and a flag load, is under the shortest
///    frame here, 160 cycles at 3 Mbaud, so only a tick idles the line.
struct WireBounds {
    uint32_t lo;
    uint32_t hi;
};
WireBounds wire_bounds(uint32_t baud, uint32_t n, uint32_t brr, uint32_t step) {
    constexpr uint32_t period = SysClock::hz / Ticker::ticks_per_second;
    const uint64_t wire = 10ull * n * SysClock::hz / baud;
    const uint64_t frames = 10ull * n * brr;
    const uint64_t ticks = wire / period + 2u;
    const uint64_t extra = brr + (ticks + 2u) * step;
    return {static_cast<uint32_t>(1000ull * frames / wire),
            static_cast<uint32_t>((1000ull * (frames + extra) + wire - 1u) / wire)};
}

bool on_the_wire(uint32_t permille, const WireBounds& b) { return permille >= b.lo && permille <= b.hi; }

void td_frame_time() {
    if (!console_drain()) {
        bench.skip("the console did not drain: the frame not timed");
        return;
    }
    uint32_t took = 0;
    {
        P::CriticalSection cs;   // nothing of ours lands inside the frame
        Usart<2>::clear_flags(usart_tc);
        const uint32_t c0 = cycles_now();
        Usart<2>::write_data('U');
        // Masked: bounded on the bare count at half its period (24000
        // cycles, nearly six frames of 4170); a frame that never ends
        // reads as that span and fails the verdict below.
        while (!Usart<2>::tx_complete() && cycles_between(c0, cycles_now()) < masked_bound) {
        }
        took = cycles_between(c0, cycles_now());
    }
    const uint32_t bit = Usart<2>::brr();
    const uint32_t expected = 10u * bit;   // ten bits of BRR cycles each
    print(serial, crlf, "  one 8N1 frame ('U' above) took ", took, " HCLK cycles, ten bit times of "
          "the divisor are ", expected, crlf);
    // THE BOUNDS, in bit times of the divisor. Below: the frame is ten bits -
    // start, eight data, stop - and TC rises when it has been transmitted
    // (14.10.1), after the stop bit; c0 is read before the DATAR store, so
    // the span is never shorter. Above: the first bit waits for the
    // transmitter's bit clock, HCLK / 16 / USARTDIV (figure 14-1), one bit at
    // most, and the masked poll sees TC one turn late - three peripheral
    // loads and a dozen instructions with nothing else running, far under a
    // bit's 417 cycles: so under twelve.
    bench.verdict("the frame lasts ten bit times of the divisor, and under twelve (one for the transmitter's "
                  "bit clock, less than one for the poll's turn)",
                  took >= expected && took < expected + 2u * bit);

    // The runs: the console's 128 frames at the 115200 its init() asked
    // (BRR 417 for 416.7, 0.8 thousandths slow by the divisor's own
    // rounding), and USART4 on PB0 - a wire into the far board's floating
    // input - at three rates of letter k's, 1024 frames each: 115200, 1
    // Mbaud (48, exact) and 3 Mbaud (16, exact).
    if (!console_drain()) {
        bench.skip("the console did not drain: the runs not timed");
        return;
    }
    const uint32_t step = tick_step();
    const uint32_t console_pm = wire_permille<Usart<2>>(115200, 128);
    const WireBounds console_b = wire_bounds(115200, 128, Usart<2>::brr(), step);
    print(serial, crlf, "  the console: 128 frames in ", console_pm, " thousandths of their wire time at 115200 (",
          console_b.lo, " to ", console_b.hi, ", a tick step ", step, " cycles)", crlf);
    bench.verdict("the console's line runs at the rate asked: 128 frames at 115200 within their divisor's figure "
                  "and its start bit and tick steps (wire_bounds())",
                  step != 0u && on_the_wire(console_pm, console_b));
    const bool opened = Loop::init(clock, 115200);
    // THE RX PAD PULLED UP: it is a wire to the far board's pad, which a
    // dark board leaves a floating input, and a floating receiver invents
    // frames whose interrupts take the core from the run (measured: the 3
    // Mbaud run at twice its wire time with the far board on its console).
    (void)Rx4::input(PinPull::up);
    (void)delay_us(clock, 200);   // TE's idle frame
    static constexpr uint32_t rates[] = {115200, 1'000'000, 3'000'000};
    uint32_t pm[3] = {};
    WireBounds wb[3] = {};
    bool moved = opened;
    for (uint8_t k = 0; k < 3u; ++k) {
        moved = moved && Loop::set_baud(SysClock::hz, rates[k]) == BaudChange::done;
        pm[k] = moved ? wire_permille<U4>(rates[k], 1024) : 0u;
        wb[k] = wire_bounds(rates[k], 1024, U4::brr(), step);
    }
    Loop::release();
    print(serial, "  USART4 on PB0, 1024 frames: ", pm[0], " thousandths of their wire time at 115200 (", wb[0].lo,
          " to ", wb[0].hi, "), ", pm[1], " at 1 Mbaud (", wb[1].lo, " to ", wb[1].hi, "), ", pm[2],
          " at 3 Mbaud (", wb[2].lo, " to ", wb[2].hi, ")", crlf);
    bench.verdict("and USART4's at each rate asked: 1024 frames at 115200, 1 Mbaud and 3 Mbaud, each within its "
                  "divisor's figure and its start bit and tick steps",
                  moved && step != 0u && on_the_wire(pm[0], wb[0]) && on_the_wire(pm[1], wb[1]) &&
                      on_the_wire(pm[2], wb[2]));
}

// ---------------------------------------------------------------------------
// e - the break
// ---------------------------------------------------------------------------
void te_break() {
    const bool opened = Loop::init(clock, 115200);
    (void)Rx4::input(PinPull::up);   // the wire to a dark board's floating pad (letter d)
    bench.verdict("USART4 opens on PB0/PB1", opened);
    (void)delay_us(clock, 200);   // TE's idle frame
    uint32_t took = 0;
    bool cleared = false;
    {
        P::CriticalSection cs;
        const uint32_t c0 = cycles_now();
        U4::send_break();
        // Masked: bounded on the bare count at half its period (24000
        // cycles, some 57 bit times of 417).
        while (U4::break_pending() && cycles_between(c0, cycles_now()) < masked_bound) {
        }
        took = cycles_between(c0, cycles_now());
        cleared = !U4::break_pending();
    }
    const uint32_t bit = U4::brr();
    print(serial, "  SBK cleared after ", took, " cycles = ", took / bit, " bit times", crlf);
    // THE LOWER BOUND: SBK is reset "on the stop bit of the break frame"
    // (14.10.4), and a frame of eight data bits reaches its stop bit after
    // its start bit and the eight: nine bit times after the break begins,
    // which is no earlier than the SBK write. c0 is read before that write
    // and the poll sees the clear after it happens, so the span read is
    // never shorter: took >= 9 x BRR. A bit that cleared at once, or on a
    // data bit, fails it. THE UPPER BOUND: the break frame is 10 bits low and
    // its stop bit (14.2), so SBK clears within 11 bit times of the break's
    // first bit; that bit waits for the transmitter's bit clock, HCLK / 16 /
    // USARTDIV (figure 14-1), one bit at most after the store; and the masked
    // poll sees the clear one turn late - three peripheral loads and a dozen
    // instructions with nothing else running, far under a bit's 417 cycles.
    // So under 13 bit times.
    bench.verdict("SBK clears itself on the break frame's stop bit: after at least 9 bit times (the start bit "
                  "and eight data bits), under 13 (the break and its stop bit, one bit for the transmitter's "
                  "bit clock, less than one for the poll's turn)",
                  cleared && took >= 9u * bit && took < 13u * bit);
    Loop::release();
}

// ---------------------------------------------------------------------------
// f - the column on the probe's pads
// ---------------------------------------------------------------------------
void tf_debug_column() {
    const bool gate_before = Rcc::enabled(Bus::pb1, rcc_pb1_usart3);
    const bool opened = Debug3::init(clock, 115200);
    print(serial, "  SW_CFG=", Afio::debug_config(), "; USART3 on PC18/PC19 init() answered ",
          opened, crlf);
    bench.verdict("USART3's code 1 is refused while the debug port is the probe's",
                  Afio::debug_port_enabled() && !opened);
    bench.verdict("and nothing was touched: the gate is as it was, the remap at its reset code",
                  Rcc::enabled(Bus::pb1, rcc_pb1_usart3) == gate_before &&
                      Afio::remap_code(Remap::usart3) == 0u);
}

// The link's helpers - USART4 opened and handed back, the command path to
// the far chip's usart_peer, the calibrate leg - reviewed once and shared
// with the link suite under Rubato (x035_link_dut.hpp, whose header says
// what each does).
#include "x035_link_dut.hpp"
using namespace x035link;

// ---------------------------------------------------------------------------
// i - the release contract on the same owner: released, then initialized
// ---------------------------------------------------------------------------
//
// docs/design/dma.md's release contract: release() gates the clock and pulses
// no reset; init() starts from the block's reset line, the gate just opened
// and no channel armed. The case that reset answers, staged on USART4's
// receive request with the far board dark - its PB0 a floating input, so this
// end's PB1, RX, is driven here as a GPIO output and the USART's receiver
// reads the pad (8.2.4: an output's input stage stays on): RingOnly up, its
// receive channel 8 stopped, one frame driven in at 9600, so RXNE stands
// under DMAR with no channel to take it; then RingOnly::release(), which
// leaves DMAR set and closes the gate over the raised request. Then the SAME
// owner: init() again - the ring must hold no byte before a frame (a stray
// would be the held frame, the ring's first item bogus) - and a burst of
// eight, which must arrive whole and in order; and THE CONTROL, the gate
// opened with no reset and channel 8 armed circular by hand for USART4's
// receive (the steps of init() around its reset line, the reset left out),
// whose count must show the held request: one item moved, nothing driven.
// Every count is exact: the driven pad is the only source, and a held request
// is taken within a few bus cycles of the enable, so 3 ms of settling (some
// 144 000 cycles at 48 MHz) leave nothing in flight.

/// One 8N1 frame at 9600 driven onto PB1 as a GPIO output, each edge on the
/// STK's cycle count: a bit of 5000 cycles at 48 MHz, the edge a store some
/// tens of cycles after its instant - well inside the receiver's sampling.
void drive4_frame(uint8_t v) {
    constexpr uint32_t bit = SysClock::hz / 9600u;
    const uint32_t t0 = Ticker::cycles();
    Rx4::clear();   // the start bit
    for (uint32_t i = 0; i < 9u; ++i) {
        while (Ticker::cycles() - t0 < (i + 1u) * bit) {
        }
        if (i == 8u || ((v >> i) & 1u) != 0u) {
            Rx4::set();   // a one, or the stop bit
        } else {
            Rx4::clear();
        }
    }
    while (Ticker::cycles() - t0 < 11u * bit) {   // the stop bit, and one idle bit
    }
}

using U4Rx8 = DmaRxEngine<8>;   ///< RingOnly's receive engine, by its type

/// The staging: RingOnly up with PB1 driven idle-high, its receive channel
/// stopped, a frame driven in with DMAR set, then release() - DMAR and RXNE
/// left standing under a gate closed with no reset.
void raise_and_release4() {
    u4_owner = U4Owner::ring_only;
    (void)RingOnly::init(clock, 9600);
    Rx4::output(true);
    brio::spin_us<Ruler>(2'000);
    U4Rx8::stop();
    Pfic::disable(usart_irq_for(4));   // the idle line's clear would read DATAR, and take the frame
    drive4_frame(0xA5);
    RingOnly::release();
    u4_owner = U4Owner::irq;
}

void ti_release_reinit() {
    constexpr uint8_t runs = 3;
    uint8_t clean = 0;
    uint8_t whole = 0;
    for (uint8_t run = 0; run < runs; ++run) {
        raise_and_release4();
        // THE SAME OWNER INITIALIZED AGAIN.
        u4_owner = U4Owner::ring_only;
        const bool up = RingOnly::init(clock, 9600);
        Rx4::output(true);
        brio::spin_us<Ruler>(3'000);
        uint8_t b = 0;
        uint32_t stray = 0;
        while (RingOnly::read_byte(b)) {
            ++stray;
        }
        for (uint32_t i = 0; i < 8u; ++i) {
            drive4_frame(static_cast<uint8_t>(0x31u + 7u * i));
        }
        brio::spin_us<Ruler>(3'000);
        uint32_t got = 0;
        bool in_order = true;
        while (RingOnly::read_byte(b)) {
            if (got < 8u && b != static_cast<uint8_t>(0x31u + 7u * got)) {
                in_order = false;
            }
            ++got;
        }
        RingOnly::release();
        u4_owner = U4Owner::irq;
        // Handed back as the line's idle: an input pulled up, as every
        // letter that opens USART4 leaves its receive pad.
        (void)Rx4::input(PinPull::up);
        print(serial, "  run ", run, ": init() again ", up ? "up" : "DOWN", ", ", stray,
              " byte(s) before any frame; a burst of 8: ", got, in_order ? " in order" : " NOT in order", crlf);
        if (up && stray == 0u) {
            ++clean;
        }
        if (got == 8u && in_order) {
            ++whole;
        }
    }

    // THE CONTROL: the same staging, then the gate opened with no reset and
    // channel 8 armed circular for USART4's receive by hand.
    static uint8_t ctl_ring[16];
    uint8_t held = 0;
    for (uint8_t run = 0; run < runs; ++run) {
        raise_and_release4();
        U4::bus_clock(true);
        (void)U4Rx8::arm_ring<U4Rx>(&U4::regs().DATAR, ctl_ring);
        brio::spin_us<Ruler>(3'000);
        const uint16_t moved = static_cast<uint16_t>(sizeof ctl_ring - U4Rx8::remaining());
        U4Rx8::stop();
        U4::reset();
        U4::bus_clock(false);
        (void)Rx4::input(PinPull::up);   // the line's idle, as above
        print(serial, "  control run ", run, ": the gate opened with no reset, channel 8 armed: ", moved,
              " item(s) moved with nothing driven", crlf);
        if (moved == 1u) {
            ++held;
        }
    }
    bench.verdict("RELEASED WITH DMAR SET AND A FRAME STANDING, THEN INITIALIZED AGAIN: the ring holds no byte "
                  "before a frame comes - init()'s reset line withdrew the held request",
                  clean == runs);
    bench.verdict("and the next burst of eight arrives whole and in order", whole == runs);
    bench.verdict("THE CONTROL: the same staging with the reset left out moves one item, the held request",
                  held == runs);
}

// ---------------------------------------------------------------------------
// h - half duplex on PB0 alone: its own frames
// ---------------------------------------------------------------------------
void th_half_duplex_self() {
    // 14.5 asks the TX pad as "output mode plus pull"; this series' one
    // output stage is push-pull, so the pad is the function's, driven.
    const bool opened = u4_open(UartFormat{}, 115200) && U4::half_duplex(true);
    Tx4::function();
    (void)delay_us(clock, 200);
    u4_flush();
    static constexpr uint8_t bytes[4] = {0x55, 0xA3, 0x0F, 0xF0};
    uint8_t heard = 0;
    uint8_t same = 0;
    uint8_t sent = 0;
    for (const uint8_t b : bytes) {
        U4::write_data(b);
        // One frame at 115200 is 87 us; 2 ms bounds TC, and a byte whose TC
        // never came is a frame that never left - counted, and judged below.
        if (brio::wait_until<Ruler>([] { return U4::tx_complete(); }, 2'000)) {
            ++sent;
        }
        const uint16_t st = U4::status();
        if ((st & usart_rxne) != 0u) {
            ++heard;
            same = static_cast<uint8_t>(same + ((U4::read_word() & 0xFFu) == b ? 1u : 0u));
        }
    }
    (void)U4::half_duplex(false);
    U4::enable(false);
    U4::bus_clock(false);
    // Handed back as the line's idle: an input pulled up, so the far
    // receiver this pad is wired to sees no edge.
    (void)Tx4::input(PinPull::up);
    print(serial, "  HDSEL on PB0: ", sent, " of 4 frames sent (TC), ", heard, " of them heard, ", same,
          " of those equal", crlf);
    bench.verdict("half duplex opens on PB0", opened);
    // MEASURED: none. 14.5's "the TX and RX pins connected internally"
    // is the single wire's receive path, which hears another node
    // (letter p) and not the instance's own frames - the CH32V006's
    // answer too (its usart.hpp) - so this die has no jumperless loop.
    // Every frame must have LEFT (TC for each) for the silence to mean
    // anything: a transmitter that sent nothing is heard by nobody.
    bench.verdict("its receiver does not hear its own frames: all four sent (TC each), none heard - no "
                  "jumperless self-loop on this die",
                  sent == 4u && heard == 0u);
}

// ===========================================================================
// THE TWO-BOARD SET: the link to the CH32V006's usart_peer
// ===========================================================================

/// A verdict, unless the peer refused the leg: then SKIP, counting nothing.
void judge(const char* name, bool ok) {
    if (leg_refused) {
        bench.skip(name, " (the peer refused the leg)");
        return;
    }
    bench.verdict(name, ok);
}
/// The same for a two-piece name; the refusal itself is printed by
/// peer_report() (x035_link_dut.hpp) when it comes.
void judge(const char* name, const char* suffix, bool ok) {
    if (leg_refused) {
        bench.skip(name, suffix);
        return;
    }
    bench.verdict(name, suffix, ok);
}

/// Whether the far chip's clock is an RC oscillator (IDENT's xtal = 0),
/// asked once a boot by the first letter that needs to know; unknown (no
/// IDENT) counts as a crystal, so the verdicts below are judged as before.
int8_t far_rc_state = -1;
bool far_clock_rc() {
    if (far_rc_state < 0) {
        link::Ident d{};
        if (!peer_ident(d) || d.sanity != link::ident_sanity) {
            return false;
        }
        far_rc_state = d.xtal == 0u ? 1 : 0;
    }
    return far_rc_state == 1;
}

/// A verdict on a span the far chip timed, judged within 500 ppm of a
/// reference leg taken back to back (or, for letter s's flash twin above
/// 1.5 Mbaud, the idle a block that difference gives, a cycle a block 73
/// ppm at 3 Mbaud). That bound is the instrument's spread
/// against a CRYSTAL peer: this end's wandering HSI against a steady clock
/// (two blasts back to back -454 to +314 ppm apart, letter s's comment).
/// Against an RC peer the instrument is two wandering oscillators, and on
/// the WeAct pair two legs back to back that should read alike read up to
/// 1051 ppm apart (twelve runs of `y`: letter k's legs against their 1
/// Mbaud reference, letter s's SRAM blasts against the polled one) - twice
/// the bound, and near the 1200 ppm of half the smallest divisor step a
/// wrong BRR would show. So against an RC peer the figure printed beside
/// the leg is a measurement and no verdict is claimed.
void judge_span(const char* name, const char* suffix, bool ok) {
    if (!leg_refused && far_rc_state == 1) {
        print(serial, "  an RC far clock wanders more than the bound:", crlf);
        bench.skip(name, suffix);
        return;
    }
    judge(name, suffix, ok);
}

/// What the DUT's receiver made of a run, polled: frames, the errors, the
/// last data word.
struct Drain {
    uint16_t frames = 0;
    uint8_t fe = 0, pe = 0, ne = 0, ore = 0;
    uint16_t last = 0;
    uint16_t first = 0;
    bool lbd = false;   ///< LIN's break flag, read before the link goes back to command mode
};

Drain collect(uint16_t ms) {
    Drain d{};
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < ms) {
        const uint16_t st = U4::status();
        if ((st & usart_rxne) == 0u) {
            continue;
        }
        const uint16_t w = U4::read_word();
        if (d.frames == 0u) d.first = w;
        d.last = w;
        ++d.frames;
        if ((st & usart_fe) != 0u) ++d.fe;
        if ((st & usart_pe) != 0u) ++d.pe;
        if ((st & usart_ne) != 0u) ++d.ne;
        if ((st & usart_ore) != 0u) ++d.ore;
    }
    return d;
}

/// ppm printed with its sign and as per cent.
void print_ppm(int32_t ppm) {
    const uint32_t m = static_cast<uint32_t>(ppm < 0 ? -ppm : ppm);
    print(serial, ppm < 0 ? "-" : "+", m, " ppm (", ppm < 0 ? "-" : "+", m / 10000u, ".",
          (m / 1000u) % 10u, (m / 100u) % 10u, " %)");
}

/// The rate a divisor gives against the rate asked, in ppm.
int32_t divisor_ppm(uint32_t rate) {
    const uint32_t brr = usart_divisor(SysClock::hz, rate);
    return static_cast<int32_t>((static_cast<int64_t>(SysClock::hz) * 1'000'000 / brr) / rate) - 1'000'000;
}

bool near(int32_t a, int32_t b, int32_t tol) { return a - b <= tol && b - a <= tol; }

/// Decimal for a verdict label (one call per expression).
char num_buf[12];
const char* num(uint32_t v) {
    uint8_t i = 11;
    num_buf[i] = 0;
    if (v == 0u) num_buf[--i] = '0';
    while (v != 0u && i != 0u) {
        num_buf[--i] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    return &num_buf[i];
}

int32_t hsi_ppm = 0;                         ///< letter j's figure, used by the later letters
bool hsi_known = false;

/// This end's rate against the peer's clock, measured once if letter j has
/// not: the HSI's absolute error against a crystal peer, the two clocks'
/// ratio against an RC one - what the later letters' relative legs use.
int32_t hsi_error() {
    if (!hsi_known) {
        link::Cfg c{};
        c.rate = calib_rate;
        const Calib k = calibrate(c, calib_frames);
        if (k.ok) {
            hsi_ppm = k.ppm;
            hsi_known = true;
        }
    }
    return hsi_ppm;
}

// ---------------------------------------------------------------------------
// j - the rendezvous, and the HSI against the crystal
// ---------------------------------------------------------------------------
void tj_link() {
    // Command mode on USART4 (8N1, 115200) and a ping answered: an absent
    // peer declines the letter, a silent one fails it (need_peer()).
    if (!need_peer()) {
        return;
    }
    link::Ident d{};
    const bool got = peer_ident(d);
    bench.verdict("IDENT answered", got);
    if (got) {
        char label[9] = {};
        for (uint8_t i = 0; i < 8u; ++i) label[i] = d.label[i];
        print(serial, "  peer '", label, "' kind ", hex(link::peer_kind(d.version)), " fw ", hex(d.version),
              " xtal=", d.xtal, " sanity=", hex(d.sanity), crlf);
    }
    bench.verdict("the peer is the CH32V006's usart_peer", got && d.sanity == link::ident_sanity &&
                                                                link::peer_kind(d.version) == link::peer_ch32v00x);
    // A PEER WITH NO CRYSTAL (its board fits none) offers no absolute time
    // base: its calibrate times this end against its own HSI, a ratio of
    // two RC clocks, so the HSI against the crystal and the trim walk
    // measured against it are skipped below, no verdict claimed.
    const bool peer_crystal = got && d.xtal == 1u;
    if (got && d.xtal == 0u) {
        bench.skip("the peer runs no crystal (its board fits none): this letter's HSI against a crystal and its "
                   "trim walk are not measured on this pair");
    } else {
        bench.verdict("its time base is crystal-referenced", peer_crystal);
    }

    u4_flush();
    put4(link::magic);
    put4(link::byte_of(link::Op::ping));
    put4(0);
    put4(0x00);   // not the checksum
    const bool bad_sent = wait_tc();
    link::Frame bad;
    bench.verdict("a bad checksum comes back as a NAK",
                  bad_sent && recv_frame(bad, 120) && bad.op == link::Op::nak);
    for (uint8_t i = 0; i < 12u; ++i) put4(static_cast<uint8_t>(0x11u * i));
    // The desync's bytes need only leave; the recovery's own verdict below
    // judges the link after them.
    (void)wait_tc();
    brio::spin_us<Ruler>(120'000);
    (void)link_command_mode();
    bench.verdict("the link recovers after a desync", command(link::Op::ping));

    // THE REFUSAL PATH, which a leg the peer cannot serve takes: onewire
    // (no USART TX of the CH32V006 reaches its own RX pad) and the
    // synchronous client (no synchronous mode on that part) are acked,
    // reported refused, and the peer is back in command mode at once.
    bool refused_both = true;
    for (const link::Op op : {link::Op::onewire, link::Op::set_link}) {
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.mode = op == link::Op::set_link ? link::Mode::sync_client : link::Mode::async;
        a.ms = 50;
        link::Report r{};
        refused_both = refused_both && peer_act(op, a) && peer_report(r, 0) && leg_refused &&
                       (r.flags & link::report_ran) == 0u;
    }
    leg_refused = false;
    bench.verdict("the peer refuses onewire and a synchronous client, and answers at once after", refused_both &&
                                                                                                  command(link::Op::ping));

    // THE STAND-OFF (usart_link.hpp's standby): acked while the line is
    // still the peer's, then deaf and mute for the time asked, its link
    // pads floating - and back by itself when it runs out, which this end
    // finds by pinging every few milliseconds (one ping and its ack are
    // under a millisecond at 115200, the wait for the ack 8 ms).
    //
    // THE BOUNDS, from the far chip's code (ch32v00x/src/apps/usart_peer.cpp)
    // and the two clocks' ratio. The peer acks, waits for its ack's last
    // stop bit, then sets its deadline 300 of ITS milliseconds on; this end
    // reads standby_at when the ack's last byte is decoded, a few
    // microseconds earlier at most - so no ack time is subtracted. The
    // peer's deadline falls 299 to 300 of its milliseconds after its start
    // (its millisecond count read anywhere inside a period), and no ping
    // whose frame completes before it is answered; in this end's
    // milliseconds that is 299 to 300 times (1 + e), e this end's rate
    // against the far clock (calibrate(), measured just before), held to e
    // less or more the 1100 ppm two oscillators wander between two legs
    // (judge_span()'s figure, 1051 measured, the larger case). This end's
    // two millisecond reads lose up to one more. After the deadline the
    // answer waits at most for the poll in flight: its 8 ms window, the
    // ping's four characters and the ack's six at 87 us each, 9 ms, plus
    // the peer's turn - 10 ms. So
    //   lower = 299 x (1 + (e - 1100) / 10^6) - 1 ms
    //   upper = 300 x (1 + (e + 1100) / 10^6) + 10 + 1 ms
    // (e = -2600, a crystal peer's: 296.9 and 310.5; e = +5400, the WeAct
    // pair's RC peer: 299.3 and 312.9).
    constexpr uint16_t standoff_ms = 300;
    link::Cfg ratio_cfg{};
    ratio_cfg.rate = calib_rate;
    const Calib ratio = calibrate(ratio_cfg, calib_frames);
    const bool ratio_known = ratio.ok;
    const int32_t e = ratio.ppm;
    // In microseconds: 299 ms x (e - 1100) ppm is 299 x (e - 1100) / 1000 us,
    // inside 32 bits for any e an HSI can show (|e| < 70 000).
    const int32_t lower_us = 299'000 + 299 * (e - 1100) / 1000 - 1000;
    const int32_t upper_us = 300'000 + 300 * (e + 1100) / 1000 + 11'000;
    (void)link_command_mode();
    link::Params so{};
    so.ms = standoff_ms;
    uint8_t sp[link::params_size] = {};
    link::put_params(sp, so);
    const bool standby_acked = command(link::Op::standby, sp, link::params_size);
    const uint32_t standby_at = Ticker::millis();
    bench.verdict("a standby is acked before the peer lets go of the line", standby_acked);
    brio::spin_us<Ruler>(20'000);
    const bool mute = !command_once(link::Op::ping, no_payload, 0, 40);
    bench.verdict("inside the stand-off a ping goes unanswered", mute);
    uint32_t back_after = 0;
    while (Ticker::millis() - standby_at < 2u * standoff_ms) {
        if (command_once(link::Op::ping, no_payload, 0, 8)) {
            back_after = Ticker::millis() - standby_at;
            break;
        }
    }
    print(serial, "  the stand-off of ", standoff_ms, " ms: the peer answers again ", back_after,
          " ms after its ack (0 = never); this end against the far clock ", e, " ppm, the window ",
          lower_us / 1000, ".", (lower_us % 1000) / 100, " to ", upper_us / 1000, ".", (upper_us % 1000) / 100,
          " ms", crlf);
    if (ratio_known) {
        const int32_t back_us = static_cast<int32_t>(back_after) * 1000;
        bench.verdict("the peer answers again when the stand-off runs out, and not before (its 300 ms on the two "
                      "clocks' ratio, the arithmetic beside it)",
                      standby_acked && back_after != 0u && back_us >= lower_us && back_us <= upper_us);
    } else {
        bench.skip("the calibrate leg did not come back: the two clocks' ratio, the stand-off's premise, is "
                   "unknown");
    }
    (void)link_command_mode();

    if (got && d.xtal == 0u) {
        (void)link_command_mode();
        return;
    }
    // THE HSI, three times at its factory calibration.
    link::Cfg c{};
    c.rate = calib_rate;
    Calib k[3];
    bool all = true;
    for (Calib& x : k) {
        x = calibrate(c, calib_frames);
        all = all && x.ok;
    }
    print(serial, "  the HSI at trim ", Rcc::hsi_trim(), " (HSICAL ", hex(Rcc::hsi_calibration()), "): ");
    print_ppm(k[0].ppm);
    print(serial, ", then ", k[1].ppm, " and ", k[2].ppm, " ppm; span ", k[0].span, " ticks for ",
          calib_frames - 1u, " frames", crlf);
    // The record for the document: the HSI's trim with the smallest error.
    bench.verdict("the peer timed three gapless runs of 4000 frames at 1 Mbaud", all);
    // The instrument resolves a trim step many times over (its stamps
    // jitter by a few ticks in a million); the HSI itself wanders between
    // runs a second apart, which is the oscillator's and the figure printed.
    bench.verdict("the three runs agree within one trim step (0.23 %), the HSI's wander printed",
                  all && near(k[0].ppm, k[1].ppm, 2300) && near(k[1].ppm, k[2].ppm, 2300) &&
                      near(k[0].ppm, k[2].ppm, 2300));
    bench.verdict("the HSI lies inside table 3-9's -1.7 % to +1.6 % (0 to 70 C)",
                  all && k[0].ppm >= -17'000 && k[0].ppm <= 16'000);
    if (all) {
        hsi_ppm = k[0].ppm;
        hsi_known = true;
    }

    if (!all) {
        bench.verdict("the trim walked, the HSI measured first", false);
        (void)link_command_mode();
        return;
    }
    // THE TRIM, a step at a time - kept where the command channel's own
    // 115200 stays inside both receivers' tolerance (2.5 % each way at
    // the manual's 110 kHz a step, 0.23 %).
    const uint8_t centre = Rcc::hsi_trim();
    int32_t ppm[32] = {};
    bool timed[32] = {};
    const int32_t step_guess = 2300;
    uint8_t lo = centre, hi = centre;
    while (lo > 0u && near(hsi_ppm + (static_cast<int32_t>(lo) - 1 - centre) * step_guess, 0, 25'000)) --lo;
    while (hi < 31u && near(hsi_ppm + (static_cast<int32_t>(hi) + 1 - centre) * step_guess, 0, 25'000)) ++hi;
    for (uint8_t t = lo; t <= hi; ++t) {
        Rcc::hsi_trim(t);
        brio::spin_us<Ruler>(1'000);
        const Calib x = calibrate(c, calib_frames);
        timed[t] = x.ok;
        ppm[t] = x.ppm;
    }
    Rcc::hsi_trim(centre);
    brio::spin_us<Ruler>(1'000);
    const Calib back = calibrate(c, calib_frames);
    print(serial, "  trim  ppm      Hz off 48 MHz   step Hz", crlf);
    bool monotonic = true;
    bool every = true;
    int32_t steps = 0;
    for (uint8_t t = lo; t <= hi; ++t) {
        every = every && timed[t];
        const int32_t hz = ppm[t] * 48;
        print(serial, "  ", t, "    ", ppm[t], "    ", hz);
        if (t > lo) {
            const int32_t step = (ppm[t] - ppm[t - 1u]) * 48;
            print(serial, "    ", step);
            monotonic = monotonic && step > 0;
        }
        print(serial, crlf);
    }
    if (hi > lo) {
        steps = ((ppm[hi] - ppm[lo]) * 48) / static_cast<int32_t>(hi - lo);
    }
    print(serial, "  trims ", lo, "..", hi, ": the mean step is ", steps, " Hz; back at ", centre, ": ",
          back.ppm, " ppm", crlf);
    bench.verdict("every trim step was timed", every && hi > lo);
    bench.verdict("each step moves the HSI up", every && monotonic);
    bench.verdict("the mean step lies within a factor of two of the manual's about 110 kHz",
                  every && steps >= 55'000 && steps <= 220'000);
    bench.verdict("back at the centre the HSI reads what it read before, within one step",
                  back.ok && near(back.ppm, hsi_ppm, 2300));
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// The engined transport across the wire (letters k and r)
// ---------------------------------------------------------------------------
/// What a gapless run into a transport left: the bytes in order before the
/// first wrong one, and the transport's and the vectors' counts.
struct Stream {
    bool up = false;
    uint16_t got = 0;
    uint8_t wrong = 0;
    uint16_t ore = 0;
    uint16_t overruns = 0;
    uint16_t faults = 0;
    uint16_t fe = 0;
    uint16_t torn = 0;     ///< consume() answering that a held run was written over
    uint32_t skips = 0;
    uint32_t u4 = 0;       ///< USART4 vector entries
    uint32_t dma = 0;      ///< channel 1 and 8 vector entries
    uint32_t copies = 0;   ///< letter r's blocks

    bool clean(uint16_t n) const {
        return up && got == n && ore == 0u && overruns == 0u && faults == 0u && torn == 0u && skips == 0u;
    }
};

/// The far chip blasts `n` counting frames at `rate` into transport `L`; the
/// consumer takes RUNS (read_span, consume) and judges every byte in
/// sequence. With `load`, memory-to-memory blocks of 2 KB run back to back
/// on CopyLoad all the while.
alignas(4) uint32_t load_a[512];
alignas(4) uint32_t load_b[512];

template <typename L, bool load>
Stream engined_stream(uint32_t rate, uint16_t n) {
    Stream st{};
    link::Cfg c{};
    c.rate = rate;
    link::Params a{};
    a.cfg = c;
    a.count = n;
    a.ms = bound_ms(rate, 2u * n);
    a.value = 0x30;
    a.pattern = link::pattern_counting;
    const bool acted = peer_act(link::Op::blast, a);
    u4_owner = L::options.rx_priority == DmaPriority::very_high ? U4Owner::engined : U4Owner::engined_low;
    st.up = acted && L::init(clock, rate);
    (void)Rx4::input(PinPull::up);
    L::clear_errors();
    const uint32_t skips0 = L::rx_skips();
    u4_entries = 0;
    dma_entries = 0;
    if constexpr (load) {
        CopyLoad::arm(DmaPriority::low, false);
    }
    bool broken = false;
    const uint32_t ms = static_cast<uint32_t>(10ull * n * 1000u / rate) * 2u + 60u;
    const uint32_t t1 = Ticker::ticks();
    while (st.got < n && !broken && Ticker::ticks() - t1 < ms) {
        if constexpr (load) {
            if (!CopyLoad::busy()) {
                (void)CopyLoad::copy(load_b, load_a, 512u);
                ++st.copies;
            }
        }
        const std::span<const uint8_t> run = L::read_span();
        uint32_t k = 0;
        for (const uint8_t b : run) {
            if (b != static_cast<uint8_t>(0x30u + st.got)) {
                st.wrong = b;
                broken = true;
                break;
            }
            ++st.got;
            ++k;
        }
        if (!L::consume(k)) {
            ++st.torn;
        }
    }
    if constexpr (load) {
        // The last copy of 2 KB: some 3000 cycles (letter r), 63 us; 1 ms
        // bounds it, and a copy that never ends marks the run not up.
        st.up = brio::wait_until<Ruler>([] { return !CopyLoad::busy(); }, 1'000) && st.up;
    }
    st.ore = L::hw_overruns();
    st.overruns = L::rx_overruns();
    st.faults = L::dma_faults();
    st.fe = L::frame_errors();
    st.skips = L::rx_skips() - skips0;
    st.u4 = u4_entries;
    st.dma = dma_entries;
    L::release();
    u4_owner = U4Owner::irq;
    link::Report r{};
    (void)peer_report(r, 5);
    print(serial, "  ", n, " frames at ", rate, " into the engined ring", load ? " beside the copies" : "", ": ", st.got,
          " in order");
    if (st.got != n) {
        print(serial, " (then ", hex(st.wrong), ")");
    }
    print(serial, ", ORE ", st.ore, ", laps lost ", st.overruns, ", torn ", st.torn, ", skips ", st.skips,
          ", given up ", st.faults, "; vectors: USART4 ", st.u4, ", DMA ", st.dma);
    if constexpr (load) {
        print(serial, "; ", st.copies, " copies of 2 KB");
    }
    print(serial, crlf);
    return st;
}

/// One calibrate leg with the DUT's frames from the TRANSMIT ENGINE: `n`
/// bytes poured through write_bulk() into the ring of 256, the engine
/// draining it block by block.
template <typename E = Engined>
Calib engined_calibrate(const link::Cfg& c, uint16_t n) {
    Calib k{};
    link::Params a{};
    a.cfg = c;
    a.count = n;
    a.ms = bound_ms(c.rate, n);
    if (!peer_act(link::Op::calibrate, a)) {
        return k;
    }
    u4_owner = std::is_same_v<E, Engined> ? U4Owner::engined : U4Owner::engined_flash;
    const bool up = E::init(clock, c.rate);
    (void)Rx4::input(PinPull::up);
    wait_for_peer_window();
    uint8_t chunk[64];
    for (uint8_t i = 0; i < 64u; ++i) {
        chunk[i] = static_cast<uint8_t>(0x55u + i);
    }
    uint32_t queued = 0;
    dma_entries = 0;
    dma_body_sum = 0;
    dma_body_max = 0;
    const uint32_t u4_before = u4_entries;
    const uint32_t t0 = Ticker::ticks();
    while (up && queued < n && Ticker::ticks() - t0 < 200u) {
        const uint32_t want = n - queued < 64u ? n - queued : 64u;
        queued += E::write_bulk(std::span<const uint8_t>(chunk, want));
    }
    // The ring's last 256 frames at the slowest rate letter s blasts at
    // (1 Mbaud) are 2.6 ms; 100 ms bounds the drain, and a ring that never
    // drained fails the leg.
    const bool drained = brio::wait_until<Ruler>([] { return E::tx_idle(); }, 100'000);
    const uint16_t faults = E::dma_faults();
    k.blocks = dma_entries;
    k.u4 = u4_entries - u4_before;
    E::release();
    u4_owner = U4Owner::irq;
    link::Report r{};
    if (!peer_report(r, 5) || leg_refused) {
        return k;
    }
    k.ok = up && drained && faults == 0u && r.count == n && r.span != 0u && r.ferr == 0u && r.ovf == 0u;
    if (!k.ok) {
        print(serial, "    engined calibrate at ", c.rate, ": the peer counted ", r.count, " of ", n, ", ferr ", r.ferr,
              " ovf ", r.ovf, " span ", r.span, ", faults ", faults, crlf);
    }
    k.ppm = static_cast<int16_t>(r.aux16);
    k.span = r.span;
    return k;
}

// ---------------------------------------------------------------------------
// k - the rates across the wire
// ---------------------------------------------------------------------------
uint16_t echo_mismatches(uint16_t n, uint16_t mask) {
    uint16_t bad = 0;
    wait_for_peer_window();
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t v = static_cast<uint16_t>((0x5Au + i * 37u) & mask);
        // DATAR's turn within a frame (1.25 ms at 9600 with parity and two
        // stops, the slowest frame echoed), 2 ms; a byte never sent is wrong.
        if (!brio::wait_until<Ruler>([] { return U4::tx_empty(); }, 2'000)) {
            ++bad;
            continue;
        }
        U4::write_word(v);
        // The echo within two frames and the peer's turn-around; 20 ms, the
        // old bound, many times over.
        uint16_t st = 0;
        const bool came = brio::wait_until<Ruler>(
            [&st] {
                st = U4::status();
                return (st & usart_rxne) != 0u;
            },
            20'000);
        const bool ok = came && (U4::read_word() & mask) == v && (st & (usart_fe | usart_pe | usart_ne)) == 0u;
        if (!ok) ++bad;
    }
    return bad;
}

void tk_rates() {
    if (!need_peer()) {
        return;
    }
    (void)far_clock_rc();
    const int32_t hsi = hsi_error();
    print(serial, "  the HSI against the peer's clock: ");
    print_ppm(hsi);
    print(serial, crlf);
    static constexpr uint32_t rates[] = {115'200, 921'600, 1'000'000, 1'500'000, 2'000'000, 2'400'000, 3'000'000};
    for (const uint32_t rate : rates) {
        link::Cfg c{};
        c.rate = rate;
        link::Params a{};
        a.cfg = c;
        a.count = 16;
        a.ms = bound_ms(rate, 32);
        const bool acted = peer_act(link::Op::echo, a);
        const bool up = acted && dut_link(c);
        const uint16_t bad = up ? echo_mismatches(16, 0xFFu) : 16u;
        link::Report r{};
        const bool have = peer_report(r, 5);
        judge(num(rate), " baud: 16 bytes echoed, every one equal", up && bad == 0u);
        judge(num(rate), " baud: the peer counted 16 clean frames",
              have && r.count == 16u && r.ferr == 0u && r.perr == 0u && r.ovf == 0u);
        // The reference first, back to back: the HSI wanders by a few
        // hundred ppm over seconds (letter j), so each rate is judged
        // against the 1 Mbaud figure taken just before it. Half the
        // smallest divisor step anywhere on this ladder (1/417, 2400 ppm)
        // is the bound: a wrong divisor cannot hide inside it.
        link::Cfg ref{};
        ref.rate = calib_rate;
        const Calib r0 = calibrate(ref, 2000);
        const Calib k = calibrate(c, 2000);
        const int32_t expect = r0.ppm + divisor_ppm(rate);
        print(serial, "  ", rate, ": BRR ", usart_divisor(SysClock::hz, rate), ", the foreign receiver times ");
        print_ppm(k.ppm);
        print(serial, " against HSI / BRR's ", expect, " ppm", crlf);
        judge_span(num(rate), " baud: the rate on the wire is HSI / BRR within 500 ppm, timed by the peer",
              r0.ok && k.ok && near(k.ppm, expect, 500));
    }

    // The transport's bytes, the old jumper letter's, now through the far
    // chip: an echo, full duplex, at 115200, 1 and 3 Mbaud - and at 3
    // Mbaud each direction alone as well, because the echo there is the
    // transport's measured ceiling and not its contract: the far chip's
    // echo lags its frame, so the vector is entered twice a frame, once
    // for TXE and once for RXNE, some 100 cycles each against a frame of
    // 160 (docs/ch32x035/usart.md).
    static constexpr uint32_t transport_rates[] = {115'200, 1'000'000, 3'000'000};
    static const uint8_t pattern[8] = {0x00, 0xFF, 0x55, 0xAA, 0x01, 0x80, 0x7E, 0x81};
    for (const uint32_t rate : transport_rates) {
        link::Cfg c{};
        c.rate = rate;
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.ms = bound_ms(rate, 16);
        const bool acted = peer_act(link::Op::echo, a);
        bool same = acted && Loop::init(clock, rate);
        (void)Rx4::input(PinPull::up);
        wait_for_peer_window();
        while (Loop::rx_pending() != 0u) {
            uint8_t discard = 0;
            (void)Loop::read_byte(discard);
        }
        Loop::clear_errors();
        // Whole: eight bytes into a 64-byte ring, empty after init().
        (void)Loop::write_bulk(pattern);
        // Eight frames out and back at 115200 are under 2 ms; 30 ms bounds
        // them, and a short count fails on the bytes judged next.
        (void)brio::wait_until<Ruler>([] { return Loop::rx_pending() >= 8u; }, 30'000);
        uint8_t got = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
            uint8_t b = 0;
            if (Loop::read_byte(b) && b == pattern[i]) ++got;
        }
        same = same && got == 8u;
        const uint16_t ore = Loop::hw_overruns();
        Loop::release();
        link::Report r{};
        (void)peer_report(r, 5);
        print(serial, "  the transport's echo at ", rate, ": ", got, " of 8 back equal, ORE ", ore,
              "; the far chip received ", r.count, crlf);
        if (rate != 3'000'000u) {
            judge(num(rate), " baud: eight bytes through the transport come back through the far chip", same);
        }
    }
    // 3 Mbaud the other way alone: the far chip sinks a run the
    // transport sends.
    {
        link::Cfg c{};
        c.rate = 3'000'000;
        link::Params a{};
        a.cfg = c;
        a.count = 64;
        a.ms = bound_ms(c.rate, 128);
        const bool acted = peer_act(link::Op::sink, a);
        bool up = acted && Loop::init(clock, c.rate);
        (void)Rx4::input(PinPull::up);
        wait_for_peer_window();
        uint8_t run[64];
        uint16_t sum = 0;
        for (uint8_t i = 0; i < 64u; ++i) {
            run[i] = static_cast<uint8_t>(0x30u + i);
            sum = static_cast<uint16_t>(sum + run[i]);
        }
        // Whole, waiting for room (util/print.hpp's write_blocking()): the
        // ring holds 63 of the 64, and one write_bulk() leaves the last to
        // the vector's pace during the copy.
        write_blocking(Loop{}, std::span<const uint8_t>(run));
        // 64 frames at 3 Mbaud are 213 us; 30 ms bounds them, and a run that
        // did not leave fails on the far chip's count.
        (void)brio::wait_until<Ruler>([] { return Loop::tx_idle(); }, 30'000);
        Loop::release();
        link::Report r{};
        const bool have = peer_report(r, 5);
        judge("3000000 baud: 64 bytes the transport sends, all received by the far chip",
              up && have && r.count == 64u && r.sum == sum && r.ferr == 0u && r.ovf == 0u);
    }
    // Gapless runs INTO the transport: one vector entry a frame, the
    // hardware prologue's round trip and the ring's push against the
    // frame's 160 cycles at 3 Mbaud - the sustained ceiling, swept.
    static constexpr uint32_t sweep[] = {1'000'000, 1'500'000, 2'000'000, 2'400'000, 3'000'000};
    uint32_t ceiling = 0;
    bool clean_so_far = true;
    for (const uint32_t rate : sweep) {
        link::Cfg c{};
        c.rate = rate;
        link::Params a{};
        a.cfg = c;
        a.count = 256;
        a.ms = bound_ms(rate, 512);
        a.value = 0x30;
        a.pattern = link::pattern_counting;
        const bool acted = peer_act(link::Op::blast, a);
        const bool up = acted && Loop::init(clock, rate);
        (void)Rx4::input(PinPull::up);
        Loop::clear_errors();
        // The consumer takes RUNS (read_span, consume): one look a run, so
        // the main loop's share stays a few cycles a byte beside the
        // vector's one entry a frame.
        uint16_t got = 0;
        uint8_t wrong = 0;
        bool broken = false;
        const uint32_t t1 = Ticker::ticks();
        while (got < 256u && !broken && Ticker::ticks() - t1 < 40u) {
            const std::span<const uint8_t> run = Loop::read_span();
            uint32_t n = 0;
            for (const uint8_t b : run) {
                if (b != static_cast<uint8_t>(0x30u + got)) {
                    wrong = b;
                    broken = true;
                    break;
                }
                ++got;
                ++n;
            }
            Loop::consume(n);
        }
        const uint16_t ore = Loop::hw_overruns();
        if (got != 256u) {
            print(serial, "    at ", rate, ": byte ", got, " read ", hex(wrong), " for ", hex(static_cast<uint8_t>(0x30u + got)),
                  "; fe ", Loop::frame_errors(), " ne ", Loop::noise_errors(), " pe ", Loop::parity_errors(),
                  " ring full ", Loop::rx_overruns(), " skips ", Loop::rx_skips(), crlf);
        }
        Loop::release();
        link::Report r{};
        (void)peer_report(r, 5);
        print(serial, "  a gapless run of 256 into the transport at ", rate, ": ", got, " in order, ORE ", ore, crlf);
        clean_so_far = clean_so_far && up && got == 256u;
        if (clean_so_far) {
            ceiling = rate;
        }
        if (rate == 2'000'000u || rate == 3'000'000u) {
            // 3 Mbaud with the vector in SRAM (the binding at the end of
            // this file): one entry a frame inside the frame's 160 cycles.
            judge(num(rate), " baud: a gapless run of 256 from the far chip, every byte received in order",
                  up && got == 256u);
        }
    }
    print(serial, "  the transport's sustained receive: clean up to ", ceiling, " baud", crlf);

    // ---- THE SAME LETTER ON THE ENGINES ------------------------------------
    // Sustained runs of 8192 frames into the engined transport, every byte
    // judged in sequence, at every rate the interrupt transport was swept
    // at - 3 Mbaud is a divisor of 16 at 48 MHz on both chips, the wire's
    // ceiling here.
    uint32_t engine_ceiling = 0;
    bool engine_clean = true;
    for (const uint32_t rate : sweep) {
        const Stream st = engined_stream<Engined, false>(rate, 8192);
        engine_clean = engine_clean && st.clean(8192);
        if (engine_clean) {
            engine_ceiling = rate;
        }
        if (rate == 3'000'000u) {
            judge("3000000 baud: a gapless run of 8192 into the transport ON ITS ENGINES, every byte in order, "
                  "no skip, no overrun",
                  st.clean(8192));
            judge("  and two USART interrupts a burst, the ring's two marks a lap: no interrupt a byte",
                  st.up && st.u4 <= 8u && st.dma <= 2u * (8192u / 512u) + 4u);
        }
    }
    print(serial, "  the engined transport's sustained receive: clean up to ", engine_ceiling, " baud", crlf);

    // Full duplex at 3 Mbaud through both engines: the far chip echoes 256
    // bytes the transmit engine sends, back into the receive ring.
    {
        link::Cfg c{};
        c.rate = 3'000'000;
        link::Params a{};
        a.cfg = c;
        a.count = 256;
        a.ms = bound_ms(c.rate, 512);
        const bool acted = peer_act(link::Op::echo, a);
        u4_owner = U4Owner::engined;
        const bool up = acted && Engined::init(clock, c.rate);
        (void)Rx4::input(PinPull::up);
        wait_for_peer_window();
        Engined::clear_errors();
        uint8_t out[256];
        for (uint16_t i = 0; i < 256u; ++i) {
            out[i] = static_cast<uint8_t>(0x5Au + i * 37u);
        }
        uint32_t queued = 0;
        uint16_t got = 0;
        uint16_t same = 0;
        const uint32_t t0 = Ticker::ticks();
        while (got < 256u && Ticker::ticks() - t0 < 50u) {
            if (queued < 256u) {
                queued += Engined::write_bulk(std::span<const uint8_t>(out + queued, 256u - queued));
            }
            const std::span<const uint8_t> run = Engined::read_span();
            for (const uint8_t b : run) {
                same = static_cast<uint16_t>(same + (b == out[got] ? 1u : 0u));
                ++got;
            }
            (void)Engined::consume(static_cast<uint32_t>(run.size()));
        }
        const uint16_t ore = Engined::hw_overruns();
        Engined::release();
        u4_owner = U4Owner::irq;
        link::Report r{};
        (void)peer_report(r, 5);
        print(serial, "  full duplex at 3 Mbaud on the engines: ", same, " of 256 back equal, ORE ", ore,
              "; the far chip received ", r.count, crlf);
        judge("3000000 baud: full duplex on both engines, 256 bytes sent and every one echoed back equal",
              up && same == 256u && ore == 0u);
    }

    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// l - the frame matrix across the wire
// ---------------------------------------------------------------------------
struct FmtCase {
    uint8_t bits;
    uint8_t parity;
    uint8_t stop;
    const char* name;
};

void tl_frames() {
    if (!need_peer()) {
        return;
    }
    (void)far_clock_rc();
    static constexpr FmtCase cases[] = {
        {8, 0, 1, "8N1"}, {8, 1, 1, "8E1"}, {8, 2, 1, "8O1"}, {7, 1, 1, "7E1"}, {7, 2, 1, "7O1"},
        {link::bits9_low, 0, 1, "9N1"}, {8, 0, 2, "8N2"}, {8, 0, link::stop_half, "8N0.5"},
        {8, 0, link::stop_one_half, "8N1.5"},
    };
    for (const FmtCase& fc : cases) {
        link::Cfg c{};
        c.rate = 115'200;
        c.bits = fc.bits;
        c.parity = fc.parity;
        c.stop = fc.stop;
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.ms = bound_ms(115'200, 24);
        const uint16_t mask = fc.bits >= link::bits9_low ? 0x1FFu : fc.bits == 7u ? 0x7Fu : 0xFFu;
        const bool acted = peer_act(link::Op::echo, a);
        const bool up = acted && dut_link(c);
        const uint16_t bad = up ? echo_mismatches(8, mask) : 8u;
        link::Report r{};
        const bool have = peer_report(r, 5);
        if (bad != 0u) {
            print(serial, "    ", fc.name, ": wrong=", bad, " peer count=", r.count, " ferr=", r.ferr,
                  " perr=", r.perr, crlf);
        }
        judge(fc.name, " across the wire, echoed",
              up && bad == 0u && have && r.count == 8u && r.ferr == 0u && r.perr == 0u);
    }
    // The two odd stops as LENGTHS: a gapless run timed by the peer is a
    // frame of 19 and of 21 half bits, the HSI's error and nothing else.
    for (const uint8_t stop : {link::stop_half, link::stop_one_half}) {
        // The 8N1 reference back to back (the HSI wanders, letter j); a
        // frame a half bit off would be 5 % off, the bound 500 ppm.
        link::Cfg ref{};
        ref.rate = calib_rate;
        const Calib r0 = calibrate(ref, 2000);
        const int32_t hsi = r0.ppm;
        link::Cfg c{};
        c.rate = calib_rate;
        c.stop = stop;
        const Calib k = calibrate(c, 2000);
        print(serial, "  ", stop == link::stop_half ? "8N0.5" : "8N1.5", " at 1 Mbaud: ");
        print_ppm(k.ppm);
        print(serial, " against frames of ", link::frame_half_bits(8, 0, stop), " half bits", crlf);
        judge_span(stop == link::stop_half ? "half a stop bit" : "one and a half stop bits",
              ": the frame on the wire is that long, within 500 ppm of an 8N1 run's",
              r0.ok && k.ok && near(k.ppm, hsi, 500));
    }
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// m - the receiver's errors, from a foreign sender
// ---------------------------------------------------------------------------
void tm_errors() {
    if (!need_peer()) {
        return;
    }
    const int32_t hsi = hsi_error();
    // 1. Odd parity into an even receiver.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.parity = 2;
        link::Cfg dc = pc;
        dc.parity = 1;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        const bool acted = peer_act(link::Op::send, a);
        const bool up = acted && dut_link(dc);
        const Drain d = collect(bound_ms(115'200, 12));
        print(serial, "  odd into even: frames=", d.frames, " pe=", d.pe, " fe=", d.fe, crlf);
        judge("every frame of the wrong parity raises PE", up && d.frames == 6u && d.pe == 6u && d.fe == 0u);
        (void)link_command_mode();
    }
    // 2. A uniform rate error from the peer's engine: 0x00 frames at 9600
    //    off by e per cent, into a receiver at 9600 whose own clock is off
    //    by the HSI's error.
    {
        static constexpr int8_t errs[] = {0, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8};
        int8_t onset_pos = 0, onset_neg = 0;
        bool inside_clean = true;
        link::Cfg dc{};
        dc.rate = 9600;
        for (const int8_t e : errs) {
            link::Params a{};
            a.cfg.rate = static_cast<uint32_t>(9600 + (9600 * e) / 100);
            a.count = 6;
            a.ms = 400;
            a.value = 0x00;
            const bool acted = peer_act(link::Op::bitbang, a);
            const bool up = acted && dut_link(dc);
            const Drain d = collect(60);
            link::Report r{};
            (void)peer_report(r, 0);
            const int32_t effective = static_cast<int32_t>(e) * 10'000 - hsi;
            print(serial, "  ", e, " % (", effective / 100, " per ten thousand against this receiver): frames=",
                  d.frames, " fe=", d.fe, "; the peer banged ", r.count, crlf);
            if (up && (d.fe != 0u || d.frames != 6u)) {
                if (e > 0 && onset_pos == 0) onset_pos = e;
                if (e < 0 && onset_neg == 0) onset_neg = e;
            }
            if (near(effective, 0, 30'000)) {
                inside_clean = inside_clean && up && d.frames == 6u && d.fe == 0u;
            }
            (void)link_command_mode();
        }
        print(serial, "  FE onset: +", onset_pos, " %, ", onset_neg, " %", crlf);
        // "Within 3 % of the receiver's own" needs the two clocks' ratio:
        // the peer bangs on its own clock, so its rates are off by e
        // against that clock, and hsi_error() is this end's rate against
        // the same clock - its crystal, or its HSI where its board fits
        // none, a ratio either way. A calibrate that did not come back
        // leaves the ratio unknown - two RC oscillators may differ by
        // their tolerances added - and the verdict has no premise.
        if (hsi_known) {
            judge("every rate within 3 % of the receiver's own is clean (14.3)", inside_clean);
        } else {
            bench.skip("the calibrate leg did not come back: the two clocks' ratio is unknown, and no rate is "
                       "known within 3 % of this receiver's");
        }
        judge("and a rate far enough off does raise FE", onset_pos != 0 || onset_neg != 0);
    }
    // 3. Low pulses on the idle line: where a start bit starts being believed.
    {
        static constexpr uint16_t widths[] = {6, 60, 300, 625, 1250, 1875, 2500};
        uint16_t first_taken = 0;
        link::Cfg dc{};
        dc.rate = 9600;
        bool tiny_ignored = false, whole_taken = false;
        for (const uint16_t w : widths) {
            link::Params a{};
            a.cfg.rate = 9600;
            a.count = 4;
            a.ms = 300;
            a.aux16 = w;
            a.aux8 = 200;
            const bool acted = peer_act(link::Op::glitch, a);
            const bool up = acted && dut_link(dc);
            const Drain d = collect(60);
            link::Report r{};
            (void)peer_report(r, 0);
            print(serial, "  a low pulse of ", w, " ticks (a bit is 2500): frames=", d.frames, " fe=", d.fe,
                  " ne=", d.ne, crlf);
            if (up && d.frames != 0u && first_taken == 0u) first_taken = w;
            if (w == 6u) tiny_ignored = up && d.frames == 0u;
            if (w == 2500u) whole_taken = up && d.frames != 0u;
            (void)link_command_mode();
        }
        print(serial, "  the narrowest pulse taken as a start bit: ", first_taken, " ticks", crlf);
        judge("a pulse of 6 ticks is not a start bit", tiny_ignored);
        judge("a whole bit low is one", whole_taken);
    }
    // 4. A run into a receiver that reads late: ORE.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 8;
        a.ms = bound_ms(115'200, 16);
        a.value = 0xB0;
        const bool acted = peer_act(link::Op::blast, a);
        const bool up = acted && dut_link(pc);
        brio::spin_us<Ruler>(8'000);   // the window (6 ms), and the run's 0.7 ms, unread
        const uint16_t st = U4::status();
        const uint16_t kept = U4::read_word();
        const Drain d = collect(5);
        print(serial, "  a run of 8 read late: STATR ", hex(st), ", DATAR ", hex(kept), ", then ", d.frames,
              " more", crlf);
        judge("a run read late raises ORE", up && (st & usart_ore) != 0u && (st & usart_rxne) != 0u);
        judge("and DATAR keeps the first frame of the run, the rest lost",
              up && kept == 0xB0u && d.frames == 0u);
        (void)link_command_mode();
    }
    // 5. A break: FE with data zero.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 20;
        a.ms = 200;
        const bool acted = peer_act(link::Op::brk, a);
        const bool up = acted && dut_link(pc);
        const Drain d = collect(30);
        print(serial, "  a break of 20 bit times: frames=", d.frames, " fe=", d.fe, " data ", hex(d.first), crlf);
        judge("a break arrives as one frame with FE and data 0x00",
              up && d.frames == 1u && d.fe == 1u && d.first == 0u);
        (void)link_command_mode();
    }
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// n - the peer's engine shapes
// ---------------------------------------------------------------------------
Drain bitbang_run(uint8_t value, uint16_t frames, int8_t cell, int8_t pct, uint16_t break_bits,
                  const link::Cfg& dut_cfg) {
    link::Params a{};
    a.cfg.rate = 9600;
    a.count = frames;
    a.ms = 600;
    a.value = value;
    a.cell = cell;
    a.pct = pct;
    a.aux16 = break_bits;
    if (!peer_act(link::Op::bitbang, a)) return Drain{};
    if (!dut_link(dut_cfg)) return Drain{};
    if (dut_cfg.mode == link::Mode::async && break_bits != 0u) {
        U4::enable(false);
        (void)U4::lin(LinConfig{});
        U4::enable(true);
        U4::clear_flags(usart_lbd);
    }
    Drain d = collect(static_cast<uint16_t>(30u + 15u * frames + break_bits / 4u));
    d.lbd = U4::flag(usart_lbd);
    link::Report r{};
    (void)peer_report(r, 0);
    return d;
}

void tn_shapes() {
    if (!need_peer()) {
        return;
    }
    link::Cfg base{};
    base.rate = 9600;
    const Drain clean = bitbang_run(0x55, 6, -1, 0, 0, base);
    print(serial, "  six banged 0x55 at 9600: frames=", clean.frames, " fe=", clean.fe, " last ", hex(clean.last), crlf);
    judge("a frame from the peer's edge list is a clean 0x55, six times",
          clean.frames == 6u && clean.fe == 0u && clean.ne == 0u && clean.last == 0x55u);
    (void)link_command_mode();

    // ONE STRETCHED CELL: data bit 4 of 0x00 (cell 5, usart_peer's
    // cell_ticks()) longer by p per cent of a bit, so every later edge - the
    // stop bit's rising one the first that matters, the data being all low -
    // comes p/100 of a bit late. THE BOUND, from 14.3: the receiver takes
    // clean any frame whose total deviation is under 3 per cent, so a 0x00
    // frame from a sender 3 per cent slow - its stop edge at 9 x 1.03 = 9.27
    // of this receiver's bits after the start edge - is clean, and so is any
    // frame whose stop edge comes no later. Here that edge is (9 + p/100)
    // peer bits, each (1 + e) of this receiver's, e this end's rate against
    // the far clock (hsi_error()), taken 1100 ppm worse for the two
    // oscillators' wander between legs (judge_span()'s figure). So every p
    // with (9 + p/100) x (1 + e + 1100 ppm) <= 9.27 must be clean:
    //   p_max = 927 x 10^6 / (10^6 + e + 1100) - 900 per cent, floored,
    // one per cent less for the far engine's edges, rounded to its count of
    // four cycles in a bit of 5000 (under a tenth of a per cent): 20 at the
    // WeAct pair's +5400 ppm, 27 at a crystal peer's -2600. Where the onset
    // lies past it (the receiver's real sampling point, which 14.3 does not
    // give) is printed.
    const int32_t e = hsi_error();
    const int32_t p_max = static_cast<int32_t>(927'000'000ll / (1'000'000ll + e + 1100)) - 900 - 1;
    int8_t onset = 0;
    bool inside_clean = true;
    for (const int8_t p : {10, 20, 30, 40, 50, 60, 70}) {
        const Drain d = bitbang_run(0x00, 4, 5, p, 0, base);
        print(serial, "  cell 5 stretched +", p, " %: frames=", d.frames, " fe=", d.fe, crlf);
        const bool clean = d.frames == 4u && d.fe == 0u;
        if (!clean && onset == 0) onset = p;
        if (p <= p_max) inside_clean = inside_clean && clean;
        (void)link_command_mode();
    }
    print(serial, "  one stretched cell breaks the frame from +", onset, " % (0 = never); 14.3's 3 % and the "
          "clocks' ratio (", e, " ppm) keep every stretch up to +", p_max, " % clean", crlf);
    if (hsi_known && p_max >= 10) {
        judge("one stretched cell is taken clean up to the stretch 14.3's 3 per cent covers on the two clocks' "
              "ratio (the arithmetic beside it)",
              inside_clean);
    } else {
        bench.skip("the clocks' ratio is unknown, or leaves no stretch inside 14.3's 3 per cent: no stretch is "
                   "known to be covered");
    }

    const Drain lin = bitbang_run(0x55, 1, -1, 0, 13, base);
    const bool lbd = lin.lbd;
    print(serial, "  a 13-bit break then 0x55: LBD ", lbd, ", frames=", lin.frames, " last ", hex(lin.last), crlf);
    judge("a LIN break ahead of a frame: the break detected and the frame after it received",
          lbd && lin.last == 0x55u);
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// o - the modes on a wire
// ---------------------------------------------------------------------------
void to_modes() {
    if (!need_peer()) {
        return;
    }
    // 1. Mute woken by an address mark: 9-bit words, this node 5.
    {
        link::Cfg c{};
        c.rate = 115'200;
        c.bits = link::bits9_low;
        link::Params a{};
        a.cfg = c;
        a.value = 0x10;
        a.groups = 3;
        const uint8_t pairs[6] = {3, 2, 5, 3, 3, 2};
        const bool acted = peer_act(link::Op::send_mpcm, a, pairs, 6);
        bool up = acted && dut_link(c);
        up = up && U4::mute_mode(MuteConfig{MuteWake::address_mark, 5}) && U4::mute();
        const Drain d = collect(40);
        print(serial, "  address mark: frames=", d.frames, " first ", hex(d.first), " last ", hex(d.last), crlf);
        link::Report r{};
        (void)peer_report(r, 0);
        judge("a muted receiver wakes on its address alone: the address frame and its three data",
              up && d.frames == 4u && d.first == 0x105u && d.last == 0x14u);
        U4::unmute();
        (void)link_command_mode();
    }
    // 2. Mute woken by an idle line: three runs of four, 3 ms apart; the
    //    receiver muted after the first frame wakes on the idle after the
    //    first run.
    {
        link::Cfg c{};
        c.rate = 9600;
        link::Params a{};
        a.cfg = c;
        a.count = 4;
        a.aux16 = 3;
        a.aux8 = 30;
        a.ms = 400;
        a.pattern = link::pattern_counting;
        a.value = 0;
        const bool acted = peer_act(link::Op::blast, a);
        bool up = acted && dut_link(c) && U4::mute_mode(MuteConfig{MuteWake::idle_line, 0});
        uint16_t seen[12] = {};
        uint8_t n = 0;
        const uint32_t t0 = Ticker::ticks();
        while (Ticker::ticks() - t0 < 60u) {
            if (!U4::rx_ready()) continue;
            const uint16_t w = U4::read_word();
            if (n < 12u) seen[n++] = w;
            if (n == 1u) up = up && U4::mute();
        }
        print(serial, "  idle line: ", n, " frames:");
        for (uint8_t i = 0; i < n; ++i) print(serial, " ", seen[i]);
        print(serial, crlf);
        bool expected = n == 9u && seen[0] == 0u;
        for (uint8_t i = 1; expected && i < 9u; ++i) expected = seen[i] == static_cast<uint16_t>(i + 3u);
        link::Report r{};
        (void)peer_report(r, 0);
        judge("muted after the first frame, the receiver drops the rest of the run and wakes on the idle line",
              up && expected);
        U4::unmute();
        (void)link_command_mode();
    }
    // 3. IrDA, normal mode, between two WCH SIR codecs.
    {
        link::Cfg c{};
        c.rate = 115'200;
        c.mode = link::Mode::ircom;
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.ms = bound_ms(115'200, 24);
        const bool acted = peer_act(link::Op::echo, a);
        const bool up = acted && dut_link(c);
        const uint16_t bad = up ? echo_mismatches(8, 0xFFu) : 8u;
        link::Report r{};
        const bool have = peer_report(r, 5);
        print(serial, "  IrDA at 115200: wrong=", bad, " peer count=", r.count, " ferr=", r.ferr, crlf);
        judge("IrDA's SIR frames echoed by a second WCH codec, every one equal",
              up && bad == 0u && have && r.count == 8u);
        U4::irda_off();
        (void)link_command_mode();
    }
    // 3b. IrDA's LOW-POWER mode, both codecs at the same prescaled clock:
    //     PSC 26 makes 48 MHz into 1.846 MHz, the SIR low-power clock's usual
    //     1.8432 MHz within 0.2 per cent, its pulse three of those periods
    //     (1.63 us) at any rate - echoed at 9600 and at 115200, where a bit
    //     is 104 and 8.7 us.
    {
        constexpr uint8_t lp_psc = 26;
        uint16_t bad_all = 0;
        bool all = true;
        for (const uint32_t rate : {9600u, 115'200u}) {
            link::Cfg c{};
            c.rate = rate;
            c.mode = link::Mode::ircom;
            c.txpl = lp_psc;
            link::Params a{};
            a.cfg = c;
            a.count = 8;
            a.ms = bound_ms(rate, 24);
            const bool acted = peer_act(link::Op::echo, a);
            const bool up = acted && dut_link(c);
            const bool lp_on = up && (U4::regs().CTLR3 & usart_irlp) != 0u && U4::prescaler() == lp_psc;
            const uint16_t bad = up ? echo_mismatches(8, 0xFFu) : 8u;
            link::Report r{};
            const bool have = peer_report(r, 5);
            print(serial, "  IrDA LOW POWER (PSC ", lp_psc, ") at ", rate, ": IRLP ", lp_on, ", wrong=", bad,
                  " peer count=", r.count, " ferr=", r.ferr, crlf);
            bad_all = static_cast<uint16_t>(bad_all + bad);
            all = all && up && lp_on && bad == 0u && have && r.count == 8u;
            U4::irda_off();
            (void)link_command_mode();
        }
        judge("IrDA's LOW-POWER mode, both codecs at PSC 26: SIR frames echoed at 9600 and 115200, every one equal",
              all && bad_all == 0u);
    }
    // 4. LIN's break detection at both lengths.
    {
        struct BreakCase {
            uint16_t bits;
            bool eleven;
            bool detect;
        };
        static constexpr BreakCase cases[] = {{9, false, false}, {13, false, true}, {10, true, false}, {13, true, true}};
        bool all = true;
        for (const BreakCase& bc : cases) {
            link::Cfg c{};
            c.rate = 9600;
            link::Params a{};
            a.cfg = c;
            a.count = bc.bits;
            a.ms = 200;
            const bool acted = peer_act(link::Op::brk, a);
            bool up = acted && dut_link(c);
            U4::enable(false);
            up = up && U4::lin(LinConfig{bc.eleven, false});
            U4::enable(true);
            U4::clear_flags(usart_lbd);
            const Drain d = collect(30);
            const bool lbd = U4::flag(usart_lbd);
            U4::lin_off();
            link::Report r{};
            (void)peer_report(r, 0);
            print(serial, "  a ", bc.bits, "-bit break, ", bc.eleven ? "11" : "10", "-bit detection: LBD ", lbd,
                  ", frames ", d.frames, crlf);
            all = all && up && lbd == bc.detect;
            (void)link_command_mode();
        }
        judge("LIN detects a 13-bit break at both lengths, a 9-bit low at neither, 10 bits not at 11", all);
    }
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// p - half duplex hearing a second chip
// ---------------------------------------------------------------------------
void tp_half_duplex_wire() {
    if (!need_peer()) {
        return;
    }
    // PB0 must not drive while the peer does: the TX pad is an INPUT here,
    // floating and then pulled up, the receiver listening under HDSEL.
    struct PadCase {
        PinPull pull;
        const char* name;
    };
    static constexpr PadCase pads[] = {{PinPull::none, "floating"}, {PinPull::up, "pulled up"}};
    uint16_t heard[2] = {};
    for (uint8_t k = 0; k < 2u; ++k) {
        link::Cfg c{};
        c.rate = 9600;
        link::Params a{};
        a.cfg = c;
        a.count = 4;
        a.value = 0x5A;
        a.ms = 400;
        const bool acted = peer_act(link::Op::drive_rxd, a);
        bool up = acted && u4_open(UartFormat{}, 9600);
        U4::transmitter(false);
        up = up && U4::half_duplex(true);
        (void)Tx4::input(pads[k].pull);
        u4_flush();
        const Drain d = collect(80);
        (void)U4::half_duplex(false);
        link::Report r{};
        (void)peer_report(r, 0);
        heard[k] = up && d.fe == 0u && d.last == 0x5Au ? d.frames : 0u;
        print(serial, "  HDSEL, PB0 an input ", pads[k].name, ": ", d.frames, " frames, last ", hex(d.last),
              ", fe ", d.fe, crlf);
        (void)link_command_mode();
    }
    judge("half duplex on PB0 as a floating input hears the four frames a second chip drives onto it",
          heard[0] == 4u);
    (void)link_command_mode();
}





// ---------------------------------------------------------------------------
// q - the error flags' clear under a receive channel
// ---------------------------------------------------------------------------
/// The far chip's two 8N2 frames 0x03 and 0x04 into a receiver set for 8E1:
/// the peer's first stop bit lands where the receiver samples parity, so a byte
/// with an even count of ones (0x03) is a parity error and one with an odd
/// count (0x04) is clean. Channel 8 takes both from DATAR; `status_between`
/// reads STATR once the first is taken. Answers STATR's PE after the first
/// (when asked) and after the second, and whether both bytes landed.
struct ClearCase {
    bool ran = false;
    bool pe_after_first = false;
    bool pe_after_second = false;
    bool data_ok = false;
};

ClearCase clear_case(bool status_between) {
    ClearCase cc{};
    using Rx8 = DmaRxEngine<8>;
    link::Cfg c{};
    c.rate = 115200;
    // Two stop bits from the peer: the first is the receiver's parity bit,
    // the second its stop bit - the peer's frames follow each other with
    // no idle between (its gap is counted from TXE, a frame early), and
    // with one stop bit the next start would land in the receiver's stop.
    c.stop = 2;
    link::Params a{};
    a.cfg = c;
    a.count = 2;
    a.value = 0x03;
    a.pattern = link::pattern_counting;
    a.ms = 200;
    if (!peer_act(link::Op::send, a)) {
        return cc;
    }
    if (!u4_open(UartFormat{UartBits::eight, UartParity::even, UartStop::one}, c.rate)) {
        return cc;
    }
    (void)Rx4::input(PinPull::up);
    u4_flush();
    static uint8_t got[2];
    got[0] = 0;
    got[1] = 0;
    Rx8::arm<U4Rx>(&U4::regs().DATAR, 0u);
    (void)Rx8::start(std::span<uint8_t>(got, 2));
    U4::dma_receive(true);
    // The peer's two frames (12 bit times each at 115200, 0.2 ms) after
    // its window opens settle_ms + 2 ms after the ack: 100 ms bounds each
    // wait, and data_ok judges a channel that took fewer.
    (void)brio::wait_until<Ruler>([] { return Rx8::remaining() <= 1u; }, 100'000);
    if (status_between) {
        cc.pe_after_first = (U4::status() & usart_pe) != 0u;
    }
    (void)brio::wait_until<Ruler>([] { return Rx8::remaining() == 0u; }, 100'000);
    (void)delay_us(clock, 50);
    cc.pe_after_second = (U4::status() & usart_pe) != 0u;
    __asm__ volatile("" ::: "memory");   // the channel wrote got[] behind the compiler's back
    cc.data_ok = Rx8::remaining() == 0u && got[0] == 0x03u && got[1] == 0x04u;
    if (!cc.data_ok) {
        print(serial, "    the channel's two bytes: ", hex(got[0]), " ", hex(got[1]), ", CNTR ", Rx8::remaining(), crlf);
    }
    cc.ran = true;
    U4::dma_receive(false);
    Rx8::stop();
    U4::reset();
    U4::bus_clock(false);
    link::Report r{};
    (void)peer_report(r, 5);
    return cc;
}

/// A RUN OF ERRORED FRAMES into a ring with no transmit engine: eight frames
/// of 0x35 from the far chip's edge engine at 115200, each with its last data
/// cell (a 0) stretched a whole bit over the stop bit's sample - a framing
/// error carrying its byte - four bit times apart, so no idle line between
/// them (IDLE wants a whole frame of it). What the ring stored, in order, and
/// what it counted.
struct ErroredRun {
    bool ran = false;
    uint16_t got = 0;
    bool all_0x35 = false;
    uint16_t fe = 0;
    uint16_t ore = 0;
    uint16_t faults = 0;
    uint32_t entries = 0;
};

ErroredRun errored_run() {
    ErroredRun e{};
    constexpr uint16_t train = 8;
    link::Params a{};
    a.cfg.rate = 115'200;
    a.count = train;
    a.ms = 200;
    a.value = 0x35;
    a.cell = 8;     // data bit 7, a 0 in 0x35
    a.pct = 100;    // two bits long: still low at the stop bit's sample
    const bool acted = peer_act(link::Op::bitbang, a);
    u4_owner = U4Owner::ring_only;
    const bool up = acted && RingOnly::init(clock, 115'200);
    (void)Rx4::input(PinPull::up);
    RingOnly::clear_errors();
    u4_entries = 0;
    brio::spin_us<Ruler>(20'000);   // eight frames of 15 bit times at 115200: 1.1 ms
    e.all_0x35 = true;
    uint8_t b = 0;
    while (RingOnly::read_byte(b)) {
        e.all_0x35 = e.all_0x35 && b == 0x35u;
        ++e.got;
    }
    e.fe = RingOnly::frame_errors();
    e.ore = RingOnly::hw_overruns();
    e.faults = RingOnly::dma_faults();
    e.entries = u4_entries;
    RingOnly::release();
    u4_owner = U4Owner::irq;
    link::Report r{};
    e.ran = up && peer_report(r, 0) && (r.flags & link::report_ran) != 0u && r.count == train;
    return e;
}

void tq_clear_under_dma() {
    if (!need_peer()) {
        return;
    }
    // THE COUNT A RUN OF ERRORED FRAMES GETS, the interrupt transmitter
    // idle: the frame after a counted one loses its error to the clear the
    // counting status read armed (the header's rule), so eight count four.
    // A status read on the wait for a frame - TXE's, with TXEIE down - arms
    // the clear for the NEXT frame too, and the run counts fewer. That rule
    // is this silicon's habit, which 14.10.1 does not state (it names the
    // CPU's two reads, not which frame's flags a channel's read clears):
    // the count is printed. The driver's contract is judged - every byte
    // stored, nothing overrun or given up, and the errors reported, at least
    // one and never more than the frames.
    const ErroredRun run = errored_run();
    print(serial, "  eight errored frames into the ring with no transmit engine: ", run.got, " stored",
          run.all_0x35 ? ", every one 0x35" : ", NOT ALL 0x35", "; FE counted ", run.fe, " (the header's rule "
          "gives 4 of 8), ORE ", run.ore, ", faults ", run.faults, ", ", run.entries, " USART entries", crlf);
    judge("A RUN OF ERRORED FRAMES under a ring beside the interrupt transmitter: eight stored, every one "
          "0x35, no overrun, no fault, the framing errors reported (1 to 8 counted)",
          run.ran && run.got == 8u && run.all_0x35 && run.fe >= 1u && run.fe <= 8u && run.ore == 0u &&
              run.faults == 0u);
    (void)link_command_mode();
    const ClearCase asked = clear_case(true);
    const ClearCase unasked = clear_case(false);
    print(serial, "  status read between: PE after the first ", asked.pe_after_first, ", after the second ",
          asked.pe_after_second, "; no status read between: PE after the second ", unasked.pe_after_second,
          "; data ", asked.data_ok, unasked.data_ok, crlf);
    judge("the channel took both frames, 0x03 and 0x04, each time", asked.ran && unasked.ran && asked.data_ok &&
                                                                         unasked.data_ok);
    // 14.10.1 clears PE by a status read and THEN a data read: with no status
    // read before it, the channel's read of DATAR cannot clear it - judged
    // twice below. Whether the channel's read, after a status read, performs
    // the clear - the habit the vector is written to - is the silicon's, the
    // chapter naming the CPU's reads only: printed.
    judge("the parity error stands in STATR after its frame, though the channel read DATAR (no status read "
          "before that read, 14.10.1)",
          asked.pe_after_first);
    print(serial, "  a STATR read between, then the channel's read of the clean second frame: PE ",
          asked.pe_after_second ? "STILL UP (the channel's read did not perform the clear)"
                                : "down (the status read armed the clear, the channel's read performed it)",
          crlf);
    judge("with no status read since, the channel's read clears nothing: PE still up after the second frame",
          unasked.pe_after_second);
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// r - the priority rule under load
// ---------------------------------------------------------------------------
void tr_priority_load() {
    if (!need_peer()) {
        return;
    }
    for (uint16_t i = 0; i < 512u; ++i) {
        load_a[i] = i * 0x01010101u;
    }
    // THE RULE: the ring at very_high on channel 8, the copies at low on
    // channel 5 - a lower number, which would win a tie.
    const Stream high = engined_stream<Engined, true>(3'000'000, 8192);
    // THE CONTROL: the ring told to rank low - the tie, the copy's lower
    // number winning it. A block of 512 words is some 3 000 cycles, nineteen
    // frames at 3 Mbaud, against DATAR's one.
    const Stream low = engined_stream<EnginedLow, true>(3'000'000, 8192);
    judge("the ring at very_high beside back-to-back copies on a lower channel: 8192 frames at 3 Mbaud, every "
          "byte in order, nothing lost",
          high.clean(8192) && high.copies > 10u);
    judge("THE CONTROL, the ring ranked low: the copies starve it - the run broken or bytes lost",
          low.up && (low.got != 8192u || low.ore != 0u || low.skips != 0u || low.faults != 0u));
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// t - the receive vector's guards
// ---------------------------------------------------------------------------
//
// The engined port's two guards in its receive vector (ch32x035/usart.hpp):
// THE OVERRUN WITH NOTHING TO TAKE (rx_overrun_probe) and THE STALL BOUND
// (rx_stall_entries), each staged by a block ARMED ABOVE THE RING - channel 5,
// a lower number than the ring's 8, at the ring's own very_high: the tie it
// wins (9.2.1; docs/ch32x035/dma.md) - copying one word cell onto another,
// six HCLK cycles an item, while the far chip's burst of eight frames at
// 115200 (86.8 us a frame, 4170 cycles) lands. The block starts once the
// ring holds four frames.

volatile uint32_t starve_src = 0x5A5A5A5Au;
volatile uint32_t starve_dst = 0;
// A copy by hand on channel 5, in the name of the copy engine that owns the
// channel in this image (CopyLoad; one owner a channel, util/dma_owner.hpp).
using Starve = DmaChannel<5, DmaCopyOwner<1, 5>>;

void starve_start(uint16_t items) {
    Starve::stop();
    (void)Starve::prepare(DmaTransfer{.peripheral = &starve_src, .memory = &starve_dst, .count = items,
                                      .config = {.memory_to_memory = true, .memory_increment = false,
                                                 .peripheral_width = DmaWidth::word,
                                                 .memory_width = DmaWidth::word,
                                                 .priority = DmaPriority::very_high}});
    Starve::enable(true);
}
bool starve_done() { return (Starve::flags() & (DmaFlag::complete | DmaFlag::error)) != 0u; }

/// A burst of eight from the far chip, `value` counting up, into the engined
/// ring; answers whether it acted and came up.
bool guard_burst(uint8_t value) {
    link::Cfg c{};
    c.rate = 115200;
    link::Params a{};
    a.cfg = c;
    a.count = 8;
    a.ms = bound_ms(115200, 16);
    a.value = value;
    a.pattern = link::pattern_counting;
    const bool acted = peer_act(link::Op::blast, a);
    u4_owner = U4Owner::engined;
    const bool up = acted && Engined::init(clock, 115200);
    (void)Rx4::input(PinPull::up);
    Engined::clear_errors();
    u4_entries = 0;
    return up;
}

/// The ring's frames so far: its storage less CNTR.
uint16_t ring_frames() { return static_cast<uint16_t>(512u - DmaChannel<8>::count()); }

/// Everything the ring holds, judged against `value` counting up for the
/// first `judged` bytes.
uint16_t drain_ring(uint8_t value, uint16_t judged, bool& in_order) {
    uint16_t got = 0;
    in_order = true;
    uint8_t b = 0;
    while (Engined::read_byte(b)) {
        if (got < judged && b != static_cast<uint8_t>(value + got)) {
            in_order = false;
        }
        ++got;
    }
    return got;
}

struct GuardCase {
    bool up = false;
    bool staged = false;     ///< the ring held four frames when the block started
    uint16_t got = 0;
    bool in_order = false;
    uint32_t entries = 0;
    uint16_t hw = 0;
    uint32_t skips = 0;
    uint16_t faults = 0;
    bool waiting_end = false;
    uint16_t next = 0;
    bool next_in_order = false;
};

/// `masked`: the vector held off from the block's start until the burst is
/// over and the line idle (the overrun with nothing to take); otherwise the
/// vector runs while a block of 65535 items - 8.2 ms - starves the ring
/// (the stall bound gives a LIVE channel up).
GuardCase guard_case(bool masked) {
    GuardCase g{};
    g.up = guard_burst(0x40);
    const uint32_t k0 = Engined::rx_skips();
    // Four frames at 115200 after the peer's window opens: some 5 ms;
    // 30 ms bounds them, and `staged` judges the count reached.
    (void)(g.up && brio::wait_until<Ruler>([] { return ring_frames() >= 4u; }, 30'000));
    g.staged = ring_frames() == 4u;
    if (masked) {
        P::CriticalSection cs;
        // 4096 items: some 24 600 cycles (512 us), the burst's other four
        // frames 350 us; then three frames of idle line for IDLE. These two
        // waits run MASKED, so they stay written out on Ticker::cycles():
        // under a mask the tick count stops and the composed count adds one
        // pending restart only (util/cycle_count.hpp), monotone for at
        // least one period (48 000 cycles) from the mask - past the 37 200
        // the two spend, and the 48 000 time-out still reached.
        starve_start(4096);
        const uint32_t c0 = Ticker::cycles();
        while (!starve_done() && Ticker::cycles() - c0 < 48'000u) {
        }
        const uint32_t c1 = Ticker::cycles();
        while (Ticker::cycles() - c1 < 12'600u) {
        }
    } else {
        starve_start(65535);
        // 65535 items at six cycles each are 8.2 ms; 30 ms bounds the block,
        // and the stall's own counts below judge what it did.
        (void)brio::wait_until<Ruler>([] { return starve_done(); }, 30'000);
        brio::spin_us<Ruler>(2'000);
    }
    brio::spin_us<Ruler>(3'000);
    g.entries = u4_entries;
    g.hw = Engined::hw_overruns();
    g.faults = Engined::dma_faults();
    const uint16_t c1 = U4::regs().CTLR1;
    g.waiting_end = (c1 & usart_idleie) != 0u && (c1 & usart_rxneie) == 0u;
    g.got = drain_ring(0x40, 4, g.in_order);
    g.skips = Engined::rx_skips() - k0;
    Engined::release();
    u4_owner = U4Owner::irq;
    link::Report r{};
    (void)peer_report(r, 5);
    // The next burst, whole.
    const bool up2 = guard_burst(0x60);
    brio::spin_us<Ruler>(5'000);
    g.next = up2 ? drain_ring(0x60, 8, g.next_in_order) : 0u;
    Engined::release();
    u4_owner = U4Owner::irq;
    (void)peer_report(r, 5);
    return g;
}

void tt_guards() {
    if (!need_peer()) {
        return;
    }
    const GuardCase probe = guard_case(true);
    print(serial, "  THE OVERRUN WITH NOTHING TO TAKE: staged ", probe.staged, ", ", probe.got,
          " delivered, the vector ", probe.entries, " entries, ", probe.hw, " overrun(s), ", probe.skips,
          " gap(s), ", probe.faults, " given up, ", probe.waiting_end ? "waiting for the end" : "NOT waiting for the end",
          "; the next burst ", probe.next, " of 8", probe.next_in_order ? " in order" : " NOT in order", crlf);
    // THE COUNTS, from the staging and the vector (ch32x035/usart.hpp).
    // The burst's frames 5 to 8 land inside the block - four frames, 347 us,
    // against its 512 - with the vector held off: DATAR keeps frame 5 and the
    // overrun overwrites the shift register with the rest (14.10.1, ORE's
    // note), and the channel takes frame 5 once the block is over. So five
    // bytes reach the ring, the four before and that one. ENTRIES, USART4's
    // own (u4_entries is this vector's, and nothing else enters it): at the
    // unmask, one for the wait for the end - ORE under EIE, the idle line
    // under IDLEIE, one entry for both - which arms RXNEIE; ORE raises
    // RXNEIE's interrupt by itself (14.10.1), so the wait for a frame is
    // entered with the count unmoved until its rx_overrun_probe-th entry,
    // the second, clears it; and one more if the far chip left an idle line
    // inside the burst before the block (its frames are back to back, but
    // the count allows it): 1 + 2 + 1 = 4. A storm, the wait re-entered
    // back to back, is hundreds.
    judge("THE OVERRUN WITH NOTHING TO TAKE: at most four entries (the arithmetic beside it), no channel given "
          "up, the overrun and the gap counted once each, five bytes delivered - the four before it in order "
          "and the one DATAR held - the vector back waiting for the end",
          probe.up && probe.staged && probe.entries <= 4u && probe.faults == 0u && probe.hw == 1u &&
              probe.skips == 1u && probe.got == 5u && probe.in_order && probe.waiting_end);
    judge("... and the next burst arrives whole", probe.next == 8u && probe.next_in_order);
    const GuardCase stall = guard_case(false);
    print(serial, "  THE STALL BOUND, the ring starved 8.2 ms: staged ", stall.staged, ", the vector ", stall.entries,
          " entries, ", stall.faults, " given up, ", stall.hw, " overrun(s), ", stall.got,
          " byte(s) after the restart; the next burst ", stall.next, " of 8",
          stall.next_in_order ? " in order" : " NOT in order", crlf);
    // THE COUNT, USART4's own entries, read before the consumer's look:
    // one for the wait for the end on the overrun (EIE), then the wait for a
    // frame re-entered on RXNE, which stands over a channel that cannot take
    // DATAR, until its rx_stall_entries-th entry (255) gives the channel up
    // and drops RXNEIE - nothing else armed after it, the idle line at the
    // burst's end finding IDLEIE down; and one more if the far chip left an
    // idle line inside the burst before the block: 256 to 257.
    judge("THE STALL BOUND gives a starved LIVE channel up once, after 256 or 257 entries (the arithmetic beside "
          "it) - no storm - and the consumer's look binds it again",
          stall.up && stall.staged && stall.faults == 1u && stall.entries >= 256u && stall.entries <= 257u);
    judge("... and the next burst arrives whole", stall.next == 8u && stall.next_in_order);
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// u - the idle line under the channel's clear
// ---------------------------------------------------------------------------
//
// THE CLEAR IS ARMED BY A STATUS READ AND PERFORMED BY THE NEXT DATAR READ -
// the channel's (letter q) - and on the CH32V006 that read also forgets the
// idle its own frame arms: one frame after an idle that was read raises no
// IDLE of its own, two frames do (docs/ch32v00x/usart.md). Asked here frame
// by frame: a one-shot channel 8 takes the far chip's groups of one, then of
// two, frames 5 ms apart; three frame times after each group lands - IDLE
// rises one frame time after the line goes idle - STATR is read ONCE. Five
// groups of one: a status read that found IDLE down follows every second
// group, so whether a read that SAW no IDLE arms the clear is asked too.

constexpr uint8_t idle_group_max = 5;

struct IdleGroups {
    bool up = false;
    uint8_t landed = 0;
    bool idle[idle_group_max] = {};
    bool data_ok = false;
};

IdleGroups idle_groups(uint8_t per_group, uint8_t groups) {
    IdleGroups ig{};
    using Rx8 = DmaChannel<8, U4Rx>;
    link::Cfg c{};
    c.rate = 115200;
    link::Params a{};
    a.cfg = c;
    a.count = per_group;
    a.aux16 = groups;
    a.aux8 = 50;    // 5 ms of idle line between them
    a.ms = 200;
    a.value = 0x21;
    a.pattern = link::pattern_counting;
    if (!peer_act(link::Op::blast, a) || !u4_open(UartFormat{}, c.rate)) {
        return ig;
    }
    (void)Rx4::input(PinPull::up);
    static uint8_t got[12];
    for (uint8_t& b : got) {
        b = 0;
    }
    Rx8::stop();
    (void)Rx8::prepare(DmaTransfer{.peripheral = &U4::regs().DATAR, .memory = got, .count = 12,
                                   .config = {.direction = DmaDirection::peripheral_to_memory,
                                              .memory_increment = true, .priority = DmaPriority::very_high}});
    // A clear armed by an earlier status read is performed here, by the
    // CPU, so the first group starts from none.
    (void)U4::status();
    (void)U4::read_word();
    U4::dma_receive(true);
    Rx8::enable(true);
    ig.up = true;
    for (uint8_t g = 0; g < groups; ++g) {
        const uint16_t want = static_cast<uint16_t>(12u - per_group * (g + 1u));
        // A group lands 5 ms after the last (the peer's gap) plus its frames:
        // 40 ms bounds it, and a group that did not land ends the walk.
        if (!brio::wait_until<Ruler>([want] { return Rx8::count() <= want; }, 40'000)) {
            break;
        }
        ++ig.landed;
        brio::spin_us<Ruler>(3u * 87u);   // three frames of idle line at 115200
        ig.idle[g] = (U4::status() & usart_idle) != 0u;   // the one status read: it arms the clear
    }
    __asm__ volatile("" ::: "memory");
    ig.data_ok = true;
    for (uint8_t i = 0; i < groups * per_group; ++i) {
        ig.data_ok = ig.data_ok && got[i] == static_cast<uint8_t>(0x21u + i);
    }
    U4::dma_receive(false);
    Rx8::stop();
    U4::reset();
    U4::bus_clock(false);
    link::Report r{};
    (void)peer_report(r, 5);
    return ig;
}

void tu_idle_under_clear() {
    if (!need_peer()) {
        return;
    }
    const IdleGroups one = idle_groups(1, 5);
    const IdleGroups two = idle_groups(2, 3);
    print(serial, "  groups of one frame: IDLE");
    for (uint8_t g = 0; g < 5u; ++g) {
        print(serial, " ", one.idle[g]);
    }
    print(serial, " (", one.landed, " landed); groups of two: IDLE ", two.idle[0], " ", two.idle[1], " ",
          two.idle[2], " (", two.landed, " landed); data ", one.data_ok, two.data_ok, crlf);
    judge("every group landed through the channel, the bytes in order",
          one.up && two.up && one.landed == 5u && two.landed == 3u && one.data_ok && two.data_ok);
    // The first group of each walk follows the CPU's own status-then-data
    // read, the clear 14.10.1 names: its frame sets RXNE, so the idle line
    // after it raises IDLE (14.10.1: IDLE is not set again until RXNE is) -
    // judged. What the later groups read hangs on the channel's read
    // performing a clear a status read armed, and on whether that clear also
    // forgets the idle its own frame armed: the silicon's habit, which the
    // chapter does not state, printed (ch32x035/usart.hpp's header has the
    // rule the vector is written to).
    judge("the first group of each walk, after the CPU's own clear, raises IDLE on the idle line behind it "
          "(14.10.1)",
          one.landed != 0u && two.landed != 0u && one.idle[0] && two.idle[0]);
    print(serial, "  the later groups: one frame after an idle that was read ",
          one.landed >= 4u && !one.idle[1] && !one.idle[3] ? "raised NO IDLE" : "RAISED IDLE (or did not land)",
          ", one after a status read that found IDLE down ",
          one.landed >= 5u && one.idle[2] && one.idle[4] ? "raised it" : "did NOT (or did not land)",
          ", two frames ", two.landed >= 3u && two.idle[1] && two.idle[2] ? "raised it every time" : "NOT every time",
          crlf);
    (void)link_command_mode();
}

// ---------------------------------------------------------------------------
// s - the transmit engine's blast
// ---------------------------------------------------------------------------
void ts_tx_engine() {
    if (!need_peer()) {
        return;
    }
    (void)far_clock_rc();
    // 4096 frames through the ring of 256, the engine draining it block by
    // block - each block started from the last one's completion - timed by
    // the far receiver against the polled blast taken back to back (a frame
    // ahead of the shifter, gapless by construction).
    static constexpr uint32_t rates[] = {1'000'000, 1'500'000, 2'000'000, 2'400'000, 3'000'000};
    for (const uint32_t rate : rates) {
        link::Cfg c{};
        c.rate = rate;
        const Calib ref = calibrate(c, 4096);
        const uint32_t frame = 10u * usart_divisor(SysClock::hz, rate);
        // The same blast twice: the port whose restart runs from SRAM, then
        // its flash twin, each block boundary's idle the span difference
        // in this chip's cycles - the peer counts ticks of 24 MHz, two
        // HCLK cycles of a 48 MHz clock.
        struct Leg {
            Calib eng;
            int32_t per_block;
            uint32_t body;
            uint32_t body_max;
        };
        auto leg = [&](const char* where, Calib eng) {
            const int32_t gap_ticks = static_cast<int32_t>(eng.span) - static_cast<int32_t>(ref.span);
            Leg l{eng, eng.blocks != 0u ? 2 * gap_ticks / static_cast<int32_t>(eng.blocks) : 0,
                  eng.blocks != 0u ? dma_body_sum / eng.blocks : 0u, dma_body_max};
            print(serial, "  ", rate, " ", where, ": the transmit engine's 4096 frames in ", eng.blocks,
                  " blocks span ", eng.span, " ticks against the polled blast's ", ref.span, " (");
            print_ppm(eng.ppm - ref.ppm);
            print(serial, "), ", l.per_block < 0 ? "-" : "",
                  static_cast<uint32_t>(l.per_block < 0 ? -l.per_block : l.per_block), " cycles a block, a frame being ",
                  frame, "; the completion's body ", l.body, " cycles (", l.body_max, " at most), USART4's vector ",
                  eng.u4, " times", crlf);
            return l;
        };
        const Leg ram = leg("SRAM ", engined_calibrate<Engined>(c, 4096));
        const Leg flash = leg("flash", engined_calibrate<EnginedFlash>(c, 4096));
        // The completion's whole round trip - the vector's entry, its owner
        // test, the stamps and the call, then the port's DMA body whole in
        // SRAM - inside what the shifter still holds when the block's last
        // item lands: the next block is in before the line runs dry, at
        // every rate, with some 15 to 20 cycles to spare at 3 Mbaud (16
        // cycles of delay added before the body idled nothing beyond the
        // instrument's spread, 24 idled 5 to 8 cycles a block;
        // docs/ch32x035/usart.md). THE BOUND is the instrument's: two blasts
        // back to back on the wandering HSI read -454 to +314 ppm apart over
        // 252 legs that idle nothing, and a
        // cycle a block at 3 Mbaud is 24 ticks in 328 000, 73 ppm - so 500
        // ppm admits the wander, and a gap of seven cycles a block alone
        // reaches it.
        judge_span(num(rate), " baud, the restart in SRAM: the transmit engine's blast is gapless - 4096 frames "
              "within 500 ppm of the polled blast's span",
              ref.ok && ram.eng.ok && near(ram.eng.ppm, ref.ppm, 500));
        if (rate <= 1'500'000u) {
            judge_span(num(rate), " baud, the restart in the flash: gapless too", ref.ok && flash.eng.ok &&
                  near(flash.eng.ppm, ref.ppm, 500));
        } else {
            // Above it, from the flash, each block boundary idles the line
            // for what the restart takes beyond the frame the shifter still
            // holds - the vector's entry and exit 104 cycles at most
            // (docs/ch32x035/platform.md) - and for no more.
            judge_span(num(rate), " baud, the restart in the flash: every frame through, the line idle at a block "
                  "boundary for no more than the restart less one frame",
                  ref.ok && flash.eng.ok && flash.per_block >= 0 &&
                      static_cast<uint32_t>(flash.per_block) <= flash.body + 104u - frame);
        }
    }
    (void)link_command_mode();
}

/// The supply as the voltage detector read it at boot (main()).
bool supply_ok = true;

void banner() {
    print(serial, crlf, "test_x035_usart on ", device::part_name, " - the USARTs", crlf, crlf);
    print(serial, "  supply at boot: ", supply_ok ? "above 3.0 V" : "UNDER 3.0 V, every letter refused",
          " (the voltage detector at PLS 10)", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

// ---------------------------------------------------------------------------
// v - PE in full duplex: whether the transmitter's write takes a parity
//     error from the receiver; and a seven-bit frame's byte
// ---------------------------------------------------------------------------
//
// RM 14.10.1 gives PE one clear - a status read, then a READ of DATAR -
// and says nothing of a WRITE after a status read, which is what decides a
// full-duplex receiver: the transport's vector reads STATR once, reads
// DATAR when RXNE stands and writes DATAR when TXE stands, and judges a
// frame's parity by that one status read's PE. The far chip asks it: 1024
// frames of 0x5A with ODD parity at 115200 into this end's EVEN receiver -
// every frame a parity error - while this end transmits back to back:
//   a write between the error and the receive's status read on every turn:
//      PE printed, the reads judged;
//   THE WINDOW WIDENED: the transport's order with a spin of 40 us between a
//      status read that found no frame and the write - a write that clears
//      PE loses some 40 / 95.5 of the frames (the spin over this end's
//      transmit period), every run; the verdict is that none is lost;
//   the transport's order with no spin over four sends, the misses printed;
//   the transport itself counting every one, none delivered.
// Then 7E1 frames of 0x5B, whose parity bit - the word's last bit (14.2)
// - is a one, through a 7E1 transport: every byte delivered as sent.

constexpr uint16_t pe_frames = 1024;
constexpr uint8_t pe_plain_sends = 4;
/// Under half this end's transmit period (eleven bits at 115200, 95.5 us)
/// and under the far frames' period (thirteen bits, 112.8 us).
constexpr uint32_t pe_window_us = 40;
static_assert(2u * pe_window_us * 115'200u < 11'000'000u, "the spin is under half a transmit period");

/// USART4 in 8E1 (eight data bits and the parity bit: M set) and in 7E1,
/// the interrupt receiver and transmitter.
using LinkParity = Uart<4, P, 64, 64, UartFormat{UartBits::eight, UartParity::even}>;
using LinkSeven = Uart<4, P, 64, 64, UartFormat{UartBits::seven, UartParity::even}>;
constexpr uint8_t seven_value = 0x5B;   ///< five ones in seven bits: the even parity bit is a one

/// The nine bits of an even-parity frame of eight data bits count even.
constexpr bool even_word_wrong(uint16_t w) { return (__builtin_popcount(static_cast<uint32_t>(w & 0x1FFu)) & 1) != 0; }
static_assert(even_word_wrong(0x15Au) && !even_word_wrong(0x05Au));

struct PeLeg {
    bool up = false;
    uint16_t frames = 0, pe = 0, by_word = 0, ore = 0;
    uint16_t last = 0;   ///< the last word DATAR held, unmasked
};

/// The far chip's 1024 odd frames, this end's even receiver polled while it
/// transmits 0x33: order 0 a write between two status reads, 1 the
/// transport's, 2 the transport's with the write held pe_window_us after a
/// status read that found no frame.
PeLeg pe_polled(uint8_t order) {
    PeLeg l{};
    link::Params a{};
    a.cfg.rate = 115'200;
    a.cfg.parity = 2;
    a.count = pe_frames;
    a.ms = bound_ms(115'200, pe_frames);
    a.value = 0x5A;
    a.pattern = link::pattern_fixed;
    link::Cfg ec = a.cfg;
    ec.parity = 1;
    const bool acted = peer_act(link::Op::send, a);
    l.up = acted && dut_link(ec);
    const uint32_t t0 = Ticker::millis();
    uint32_t last = t0;
    while (l.up && Ticker::millis() - t0 < a.ms) {
        uint16_t st = 0;
        if (order == 0u) {
            (void)U4::status();
            U4::write_word(0x33u);
            st = U4::status();
        } else {
            st = U4::status();
        }
        const bool rxne = (st & usart_rxne) != 0u;
        if (rxne) {
            const uint16_t w = U4::read_word();
            l.last = w;
            const bool flag = (st & usart_pe) != 0u;
            l.pe = static_cast<uint16_t>(l.pe + (flag ? 1u : 0u));
            l.by_word = static_cast<uint16_t>(l.by_word + (!flag && even_word_wrong(w) ? 1u : 0u));
            l.ore = static_cast<uint16_t>(l.ore + ((st & usart_ore) != 0u ? 1u : 0u));
            ++l.frames;
            last = Ticker::millis();
        }
        if (order != 0u && (st & usart_txe) != 0u) {
            if (order == 2u && !rxne) {
                brio::spin_us<Ruler>(pe_window_us);
            }
            U4::write_word(0x33u);
        }
        if (l.frames == pe_frames || (l.frames != 0u && Ticker::millis() - last > 5u)) {
            break;
        }
    }
    (void)wait_tc();
    link::Report r{};
    (void)peer_report(r, 0);
    return l;
}

void print_pe_leg(const char* name, const PeLeg& l) {
    print(serial, "  ", name, ": ", l.frames, " frames, PE on ", l.pe, ", the word's parity alone on ", l.by_word,
          ", ORE on ", l.ore, ", the last word ", hex(l.last), crlf);
}

void tv_parity_full_duplex() {
    if (!need_peer()) {
        return;
    }
    const PeLeg between = pe_polled(0);
    print_pe_leg("the write in between (status, write, status)", between);
    // 0x15A: 0x5A's four ones and the odd parity bit, a one, as the ninth
    // bit of DATAR - the received parity bit read back, measured.
    judge("the control: the write in between reads all 1024 frames, none overrun, and DATAR's ninth bit is the "
          "received parity bit (the last word 0x15A)",
          between.up && between.frames == pe_frames && between.ore == 0u && between.last == 0x15Au);
    const PeLeg wide = pe_polled(2);
    print_pe_leg("the transport's order, the write 40 us after the status read", wide);
    judge("A WRITE OF DATAR AFTER A STATUS READ LEAVES PE STANDING: with 40 us between a status read that found "
          "no frame and the write, every one of 1024 odd frames read with PE, none by the word's parity alone",
          wide.up && wide.frames == pe_frames && wide.pe == pe_frames && wide.by_word == 0u && wide.ore == 0u);
    PeLeg plain{};
    plain.up = true;
    for (uint8_t i = 0; i < pe_plain_sends; ++i) {
        const PeLeg one = pe_polled(1);
        plain.up = plain.up && one.up;
        plain.frames = static_cast<uint16_t>(plain.frames + one.frames);
        plain.pe = static_cast<uint16_t>(plain.pe + one.pe);
        plain.by_word = static_cast<uint16_t>(plain.by_word + one.by_word);
        plain.ore = static_cast<uint16_t>(plain.ore + one.ore);
    }
    print_pe_leg("the transport's order, four sends", plain);
    judge("the transport's order reads all 4096 frames with PE on every one - none found by the word's parity "
          "alone",
          plain.up && plain.frames == pe_plain_sends * pe_frames && plain.pe == plain.frames &&
              plain.by_word == 0u && plain.ore == 0u);
    {
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.parity = 2;
        a.count = pe_frames;
        a.ms = bound_ms(115'200, pe_frames);
        a.value = 0x5A;
        a.pattern = link::pattern_fixed;
        const bool acted = peer_act(link::Op::send, a);
        u4_owner = U4Owner::parity;
        const bool up = acted && LinkParity::init(clock, 115'200);
        (void)Rx4::input(PinPull::up);
        static const uint8_t fill[64] = {};
        // The far send's span, thirteen bits a frame at 115200 - 115.6 ms
        // for 1024 - with a margin: 150 ms, the ring topped up throughout.
        (void)brio::wait_until<Ruler>(
            [] {
                (void)LinkParity::write_bulk(std::span<const uint8_t>(fill, sizeof fill));
                return false;   // the span's end is the time-out
            },
            150'000u);
        const uint16_t pe = LinkParity::parity_errors();
        const uint32_t pending = LinkParity::rx_pending();
        LinkParity::release();
        u4_owner = U4Owner::irq;
        link::Report r{};
        const bool have = peer_report(r, 0);
        print(serial, "  through the transport, transmitting the whole time: ", pe, " parity errors counted of ",
              have ? r.count : 0u, " sent, ", pending, " bytes delivered", crlf);
        judge("the transport's one status read decides receive and transmit: every parity error counted while it "
              "transmits, none delivered",
              up && have && r.count == pe_frames && pe == pe_frames && pending == 0u);
    }
    {
        constexpr uint16_t n = 32;
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.bits = 7;
        a.cfg.parity = 1;
        a.count = n;
        a.ms = bound_ms(115'200, n);
        a.value = seven_value;
        a.pattern = link::pattern_fixed;
        // First the word as DATAR holds it, unmasked, polled through the
        // resource: 0xDB, the parity bit as bit 7 - the fact the
        // transport's mask and its receive engine's refusal stand on.
        const bool raw_acted = peer_act(link::Op::send, a);
        const bool raw_up = raw_acted && dut_link(a.cfg);
        const Drain raw = collect(bound_ms(115'200, n));
        link::Report rr{};
        (void)peer_report(rr, 0);
        print(serial, "  7E1 frames of ", hex(seven_value), " polled raw: ", raw.frames, " frames, the last word ",
              hex(raw.last), crlf);
        judge("a seven-bit frame's word holds its parity bit as bit 7: the raw word 0xDB",
              raw_up && raw.frames == n && raw.last == static_cast<uint16_t>(seven_value | 0x80u));
        const bool acted = peer_act(link::Op::send, a);
        u4_owner = U4Owner::seven;
        const bool up = acted && LinkSeven::init(clock, 115'200);
        (void)Rx4::input(PinPull::up);
        // 32 frames of twelve bits with the peer's two idle bits at 115200,
        // 3.3 ms, after the peer's settle: 20 ms.
        brio::spin_us<Ruler>(20'000);
        uint16_t got = 0;
        uint16_t right = 0;
        uint8_t last = 0;
        uint8_t b = 0;
        while (LinkSeven::read_byte(b)) {
            ++got;
            right = static_cast<uint16_t>(right + (b == seven_value ? 1u : 0u));
            last = b;
        }
        const uint16_t pe = LinkSeven::parity_errors();
        LinkSeven::release();
        u4_owner = U4Owner::irq;
        link::Report r{};
        const bool have = peer_report(r, 0);
        print(serial, "  7E1 frames of ", hex(seven_value), " (parity bit one) through the transport: ", got,
              " delivered, ", right, " as sent, the last ", hex(last), ", ", pe, " parity errors", crlf);
        judge("a seven-bit frame's byte is its seven data bits: every frame delivered as sent, the parity bit "
              "taken off",
              up && have && r.count == n && got == n && right == n && pe == 0u);
    }
    (void)link_command_mode();
}

}  // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }

/// USART3's, Debug3's: letter f expects its init() refused, so the line is
/// never enabled - but the transport states the line it would enable
/// (util/vector_need.hpp), and the image binds it as any user of it must.
BRIO_CH32_VECTOR(usart3_handler) { (void)Debug3::isr(); }

/// USART4's vector IN SRAM, placed by this program (`.fast_text`, a plain
/// function's name for it, util/placement.hpp): the interrupt transport's
/// isr() is inline and calls nothing, so the whole per-frame path moves
/// with the binding - what letter k's 3 Mbaud receive stands on
/// (docs/ch32x035/usart.md).
extern "C" [[gnu::section(".fast_text")]] void usart4_handler();
BRIO_CH32_VECTOR(usart4_handler) {
    u4_entries = u4_entries + 1u;
    switch (u4_owner) {
        case U4Owner::engined: (void)Engined::isr(); break;
        case U4Owner::engined_flash: (void)EnginedFlash::isr(); break;
        case U4Owner::engined_low: (void)EnginedLow::isr(); break;
        case U4Owner::ring_only: (void)RingOnly::isr(); break;
        case U4Owner::parity: (void)LinkParity::isr(); break;   // letter v
        case U4Owner::seven: (void)LinkSeven::isr(); break;     // letter v
        default: (void)Loop::isr(); break;
    }
}

/// One engined port's DMA body, timed on the STK's own counter (one load
/// each side): what a block boundary costs between the entry and the mret.
template <typename E>
[[gnu::always_inline]] inline void timed_dma() {
    const uint32_t t0 = brio::stk()->CNTL;
    (void)E::dma_isr();
    const uint32_t t1 = brio::stk()->CNTL;
    const uint32_t d = t1 >= t0 ? t1 - t0 : t1 + brio::stk()->CMPLR + 1u - t0;
    dma_body_sum = dma_body_sum + d;
    if (d > dma_body_max) {
        dma_body_max = d;
    }
}

/// USART4's two channels, 1 (transmit) and 8 (receive): the engined
/// transport's dma_isr() serves both from one INTFR read. The owner read
/// once, the port in SRAM tested first: its path is the one letter s
/// judges at 3 Mbaud.
[[gnu::always_inline]] inline void usart4_dma() {
    dma_entries = dma_entries + 1u;
    const U4Owner o = u4_owner;
    if (o == U4Owner::engined) {
        timed_dma<Engined>();
    } else if (o == U4Owner::engined_flash) {
        timed_dma<EnginedFlash>();
    } else if (o == U4Owner::engined_low) {
        (void)EnginedLow::dma_isr();
    } else if (o == U4Owner::ring_only) {
        (void)RingOnly::dma_isr();
    }
}
BRIO_CH32_VECTOR(dma1_channel1_handler) { usart4_dma(); }
BRIO_CH32_VECTOR(dma1_channel8_handler) { usart4_dma(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    // THE SUPPLY before any link pad is driven (the desk's rule).
    brio::Pwr::pvd(brio::PvdLevel::v3_0);
    (void)brio::delay_us(clock, 200);
    supply_ok = !brio::Pwr::supply_low();

    bench.peer_proof(ensure_link, peer_wire);

    bench.letter('a', "the divisor in HCLK", ta_divisor);
    bench.letter('b', "the frame, register by register", tb_frames);
    bench.letter('c', "the modes and their exclusions", tc_modes);
    bench.letter('d', "a frame's length on the console", td_frame_time);
    bench.letter('e', "the break, on USART4", te_break);
    bench.letter('f', "the column on the probe's pads", tf_debug_column);
    bench.letter('h', "half duplex on PB0: its own frames", th_half_duplex_self);
    bench.letter('i', "the release contract on the same owner: released with a request standing, then "
                      "initialized again", ti_release_reinit);
    bench.second_letter('j', "the rendezvous, and the HSI against the crystal", tj_link);
    bench.second_letter('k', "the rates across the wire, timed by the far chip", tk_rates);
    bench.second_letter('l', "the frame matrix across the wire", tl_frames);
    bench.second_letter('m', "the receiver's errors from a foreign sender", tm_errors);
    bench.second_letter('n', "the peer's engine shapes", tn_shapes);
    bench.second_letter('o', "mute, IrDA and LIN on a wire", to_modes);
    bench.second_letter('p', "half duplex hearing a second chip", tp_half_duplex_wire);
    bench.second_letter('q', "the error flags' clear under a receive channel; a run of errored frames",
                        tq_clear_under_dma);
    bench.second_letter('r', "the priority rule: the engined ring beside copies, at 3 Mbaud", tr_priority_load);
    bench.second_letter('s', "the transmit engine's blast, timed by the far chip", ts_tx_engine);
    bench.second_letter('t', "the receive vector's guards: the overrun with nothing to take, the stall bound",
                        tt_guards);
    bench.second_letter('u', "the idle line under the channel's clear, frame by frame", tu_idle_under_clear);
    bench.second_letter('v', "PE in full duplex, and a seven-bit frame's byte, against the peer",
                        tv_parity_full_duplex);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "HSI48" : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", " supply=", supply_ok ? "above 3.0 V" : "LOW", brio::crlf);
        if (!supply_ok) {
            brio::print(serial, "SUPPLY UNDER 3.0 V (the PVD at PLS 10): every letter refused, the link "
                                "pads left floating", brio::crlf);
        }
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
        } else if (!supply_ok) {
            brio::print(serial, "refused: the supply is under 3.0 V", brio::crlf);
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
