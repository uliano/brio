// test_rp2040_dma - the reference bench suite for the RP2040's DMA
// controller (rp2040/dma.hpp, datasheet 2.5): twelve channels with
// their trigger aliases, the two interrupt lines, chaining, address
// wrapping, the pacing timers, the checksum sniffer, the abort with
// erratum E13's workaround, a bus error - and the two engines in a
// UART's slots, this console's own transmit side among them.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// THE CONSOLE PRINTS THROUGH THE DMA: UART0's transport names a
// transmit engine on channel 0, so every character of every verdict
// below travelled by a block the engine started off the ring's run
// and released on the line-0 interrupt. Its receive side stays on the
// interrupt (a keystroke at a time wants no block). The INSTRUMENT is
// UART1 on GP4/GP5 under its loop-back (the serial suite's), with an
// engine in EACH slot, channels 2 and 3. NOTHING TO WIRE - but GP4 is
// a link wire to the desk partner (docs/boards/weact-rp2040.md), driven
// high by UART1's idle line, so the partner runs a dark image (its pads
// inputs) while this suite runs: one driver per wire.
//
// THE RULER IS THE SYSTEM TIMER (rp2040/timer.hpp).
//
// What is exercised, letter by letter:
//   a  the block as found and the refusals: twelve channels by the
//      silicon's own count, a channel idle at its reset word, a zero
//      count, a misaligned word, a chain to itself or to a thirteenth
//      channel refused; a channel STALLED on a pacing timer that never
//      requests (BUSY standing, every configuring verb refused), then
//      aborted E13's way - BUSY down, nothing raised, the routes back
//   b  memory to memory at byte, half-word and word width: the copy
//      exact, TRANS_COUNT at zero, the raw status raised and cleared by
//      writing one, BUSY down; four kilobytes of words timed - one
//      transfer a cycle
//   c  the two lines: a completion on channel 4 routed to line 0 counted
//      in its handler, the same routed to line 1 counted in the other,
//      IRQ_QUIET silencing a completion, and a null trigger under
//      IRQ_QUIET raising exactly one
//   d  chaining: channel 4 completes and triggers channel 5, prepared
//      and waiting - both copies exact, both raised
//   e  address wrapping: a sixteen-byte source read through a ring of
//      sixteen fills sixty-four bytes of destination four times over
//   f  a pacing timer: one transfer a microsecond at 125 MHz (X 1, Y
//      125), a thousand bytes timed against the ruler
//   g  the sniffer: the sum, the CRC-16-CCITT (util/crc.hpp's, the
//      same seed) and the CRC-32 of a buffer against their software
//      twins; the reversed and inverted result options
//   h  a bus error: a block reading a hole in the map - what the silicon
//      does is REPORTED (the error bits, the halt, the interrupt), the
//      verdict only that the channel ended and came back clean; then a
//      block WRITING into it (WRITE_ERROR, the line raised once) and the
//      read error on a channel bound IRQ_QUIET (the line still raised)
//   i  the instrument's engines: 4096 bytes through UART1's loop-back at
//      3 Mbaud with an engine in each slot, harvested by the loop,
//      byte-exact, the line's interrupts counted against the bytes; then
//      1024 frames through the transmit engine timed against their wire
//      time at the rate ASKED - a loop shares one divisor at both ends and
//      cannot tell a wrong one
//   j  this console's transmit engine under a burst longer than its
//      ring: every byte out in order (the host reads it), the blocks
//      counted, no fault
//   m  THE COPY ENGINE AND THE BEAT PER BLOCK: DmaCopyEngine<8> polled -
//      four kilobytes as words, an odd count of half-words, a byte run at
//      odd addresses, each exact with the bytes either side untouched; a
//      fill of 256 words from one cell; a misaligned half-word run, an
//      empty one and a second block over a running one refused - then a
//      transmit engine whose widest beat is a word poured into ONE word
//      cell, unpaced, a byte run, a half-word run and a word run in turn:
//      the cell's low byte, low half and whole word written, CTRL's
//      DATA_SIZE following the run, and a misaligned half-word run
//      refused with the claim given back
//   t  tx_idle() ON THE PAD under the transmit engine: eight frames on
//      GP4 with the loop-back off, the pad read through SIO, tx_idle()
//      turning true at the last stop bit's end, and the start bits seven
//      frames apart at the rate asked
//   v  K BREAKS IN N SLOTS on UART1's loop-back: 64 slots, four of them
//      a break, through the interrupt receiver (60 delivered, each break
//      an entry counted and dropped, the consumer looking once a slot as
//      the receive ring's skip wants) and through the receive engine
//      (every byte sent delivered in order, the breaks' zero bytes among
//      them, each break counted once by the error interrupt); each line
//      timed against the wire first
//   o  THE OVERRUN A STALLED RECEIVE ENGINE LEAVES: three episodes of a
//      ring nobody reads, the FIFO full behind the idle channel and four
//      thousand frames lost on it - each episode one UART1 entry and one
//      overrun counted, the vector quiet after it, the loss one gap to the
//      reader, and a numbered run of 4096 bytes after each episode back
//      whole
//   r  A RELEASED REQUESTER, THE SAME OWNER AGAIN (the release contract, no
//      wire): UART1 released with both DMA enables set and four frames
//      standing, initialized again, one block exact - and the control with no
//      reset anywhere, the stale frames its first items
//   p  (by name only, brio stress) THE CONSOLE'S RING BESIDE COPIES: the
//      host's stream into a receive engine at 115200, 1 Mbaud and
//      3 Mbaud, two 16 KB copies back to back beside it, the ring and the
//      copies at each level - every byte judged
//   (k and l are diagnostics, off the all-key: one engine at a time on
//      the instrument's loop-back)
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "rp2040/clock.hpp"
#include "rp2040/delay.hpp"
#include "rp2040/dma.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "util/crc.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using SysClock = Clock<ClockSource::pll, 125'000'000>;
constexpr SysClock clock;
using P = Rp2040Platform<>;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins, 128, 512, DmaTxEngine<0>>;
constexpr Serial serial;

constexpr UartPins instrument_pins{
    .tx = {4, PinFunction::uart},
    .rx = {5, PinFunction::uart},
};
using Instrument = Uart<1, instrument_pins, 1024, 1024, DmaTxEngine<2>, DmaRxEngine<3>>;


TestBench<Serial, 20> bench;

volatile uint32_t dma0_irqs = 0;
volatile uint32_t dma1_irqs = 0;
volatile uint32_t ch4_on_line0 = 0;
volatile uint32_t ch4_on_line1 = 0;
volatile uint32_t serial_blocks = 0;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);

/// The console's last byte off the wire, at most 500 ms: its 64-byte ring
/// and the engine's block leave in under 10 ms at 115200. The answer is
/// dropped: no window here is judged by a bound a console line would
/// break (letter j reads tx_idle() itself after the drain, sink_leg hands
/// the pads over after it and a wedged console shows as a cut line).
void console_drain() { (void)brio::console_drain<Ruler, Serial>(500'000u); }

/// THE RATE ON THE WIRE, which a loop alone cannot tell: both ends share
/// one divisor, so a wrong one is a slower or a faster loop and nothing
/// else. `frames` frames of `bits` bit periods queued back to back, timed
/// on the ruler from the first write to tx_idle() - the last stop bit's
/// end (docs/pl011/README.md) - against their time at the rate ASKED; the
/// answer in thousandths. What the loop brings back is taken and thrown
/// away meanwhile, and the error counters are cleared after it.
template <typename Port>
uint32_t wire_permille(uint32_t baud, uint32_t bits = 10u, uint32_t frames = 1024u) {
    static uint8_t out[256];
    for (uint32_t i = 0; i < sizeof out; ++i) {
        out[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    uint8_t sink[64];
    const uint64_t wire_us = static_cast<uint64_t>(frames) * bits * 1'000'000u / baud;
    const uint32_t budget = static_cast<uint32_t>(wire_us * 2u) + 20'000u;
    uint32_t queued = 0;
    const uint32_t t0 = Ruler::now();
    while (queued < frames && Ruler::now() - t0 < budget) {
        const uint32_t want = frames - queued;
        queued += Port::write_bulk(std::span<const uint8_t>(out, want < sizeof out ? want : sizeof out));
        (void)Port::harvest();
        while (Port::read_bulk(sink) != 0u) {
        }
    }
    while (!Port::tx_idle() && Ruler::now() - t0 < budget) {
        (void)Port::harvest();
        while (Port::read_bulk(sink) != 0u) {
        }
    }
    const uint32_t took = Ruler::now() - t0;
    brio::spin_us<Ruler>(static_cast<uint32_t>(64ull * bits * 1'000'000u / baud) + 1000u);
    (void)Port::harvest();
    while (Port::read_bulk(sink) != 0u) {
    }
    Port::clear_errors();
    return wire_us == 0u ? 0u : static_cast<uint32_t>(1000ull * took / wire_us);
}

/// The verdict on wire_permille's answer: never faster than the rate
/// asked by more than the divider's rounding and the ruler's tick, never
/// slower by more than three per cent.
bool wire_ok(uint32_t permille) { return permille >= 990u && permille <= 1030u; }

// The buffers every letter copies between: aligned for the word width
// and for the sixteen-byte ring of letter e.
alignas(16) uint8_t src[4096];
alignas(16) uint8_t dst[4096];

void fill(uint8_t* p, uint32_t n, uint32_t seed) {
    uint32_t s = seed;
    for (uint32_t i = 0; i < n; ++i) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        p[i] = static_cast<uint8_t>(s);
    }
}
bool same(const uint8_t* a, const uint8_t* b, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

// The channels this suite programs by hand: a tag of its own on each, one tag a
// slot (docs/design/dma.md, "The ownership rule").
template <uint8_t ch>
struct HandChannel {};
static_assert(dma_claim<DmaSlotId<0, 4>, HandChannel<4>>);
static_assert(dma_claim<DmaSlotId<0, 5>, HandChannel<5>>);
using C4 = DmaChannel<4>;
using C5 = DmaChannel<5>;

/// A block on channel 4 and its wait, bounded.
bool run_c4(const DmaTransfer& t, uint32_t budget_us = 100'000u) {
    if (!C4::load(t)) {
        return false;
    }
    return brio::wait_until<Ruler>([] { return !C4::busy(); }, budget_us);
}

// -----------------------------------------------------------------------------
void ta_as_found() {
    print(serial, "  N_CHANNELS=", Dma::channels(), ", block ", Dma::released() ? "released" : "IN RESET",
          ", channel 4: enabled=", C4::enabled(), " busy=", C4::busy(), " errors=", hex(C4::errors()),
          crlf);
    bench.verdict("the silicon counts twelve channels", Dma::channels() == 12u);
    bench.verdict("channel 4 idles clean after the block's reset",
                  !C4::busy() && C4::errors() == 0u && !C4::raised());

    bench.verdict("a zero count is refused", !C4::load({.read = src, .write = dst, .count = 0}));
    bench.verdict("a word transfer from an odd address is refused",
                  !C4::load({.read = src + 1, .write = dst, .count = 4, .config = {.size = DmaSize::word}}));
    bench.verdict("a chain to the channel itself and to a thirteenth channel are refused",
                  !C4::configure({.chain_to = 4}) && !C4::configure({.chain_to = 12}));

    // STALLED: timer 0 requests nothing, so the block never moves.
    DmaTimer<0>::set(0, 1);
    C4::route(0, true);
    const bool started = C4::load({.read = src, .write = dst, .count = 16, .config = {.treq = DmaTimer<0>::dreq()}});
    brio::spin_us<Ruler>(100);
    const bool stalled = C4::busy() && C4::count() == 16u;
    const bool refused = !C4::configure({}) && !C4::set_count(8) && !C4::load({.read = src, .write = dst, .count = 8});
    print(serial, "  stalled on a silent pacing timer: busy=", C4::busy(), " count=", C4::count(),
          ", credits ", C4::debug_credits(), crlf);
    bench.verdict("a channel waiting on a request that never comes stays BUSY at its full count, "
                  "and every configuring verb refuses it",
                  started && stalled && refused);
    const uint32_t irqs_before = ch4_on_line0;
    const bool aborted = C4::abort();
    brio::spin_us<Ruler>(100);
    print(serial, "  aborted: busy=", C4::busy(), " raised=", C4::raised(), " pending0=", C4::pending(0),
          " routed0=", C4::routed(0), " line-0 handler runs +", ch4_on_line0 - irqs_before, crlf);
    bench.verdict("abort() (E13's way) brings BUSY down, leaves nothing raised or pending, "
                  "runs no handler and puts the route back",
                  aborted && !C4::busy() && !C4::raised() && !C4::pending(0) && C4::routed(0) &&
                      ch4_on_line0 == irqs_before);
    C4::stop();
}

// -----------------------------------------------------------------------------
void tb_memory() {
    struct Leg { DmaSize size; uint32_t bytes; const char* name; };
    constexpr Leg legs[] = {{DmaSize::byte, 256, "256 bytes"}, {DmaSize::half, 256, "128 half-words"},
                            {DmaSize::word, 256, "64 words"}};
    for (const Leg& l : legs) {
        fill(src, l.bytes, 0x1234u + l.bytes + static_cast<uint32_t>(l.size));
        fill(dst, l.bytes, 0x9999u);
        const bool done = run_c4({.read = src, .write = dst, .count = l.bytes / dma_size_bytes(l.size),
                                  .config = {.size = l.size}});
        const bool raised = C4::raised();
        C4::clear_raised();
        print(serial, "  ", l.name, ": ", done ? "done" : "NOT DONE", ", count ", C4::count(), ", raw ",
              raised ? "raised" : "not raised", " then ", C4::raised() ? "STILL raised" : "cleared", crlf);
        bench.verdict(l.name, ": the copy is exact, TRANS_COUNT at zero, the raw status raised and "
                      "cleared by writing one",
                      done && same(src, dst, l.bytes) && C4::count() == 0u && raised && !C4::raised());
    }
    fill(src, 4096, 0x5A5Au);
    fill(dst, 4096, 0);
    const uint32_t t0 = Ruler::now();
    const bool done = run_c4({.read = src, .write = dst, .count = 1024, .config = {.size = DmaSize::word}});
    const uint32_t took = Ruler::now() - t0;
    C4::clear_raised();
    print(serial, "  4096 bytes as 1024 words in ", took, " us (8.2 us would be one transfer a cycle at "
          "125 MHz; the read and the write masters share the SRAM with this core's polling)", crlf);
    bench.verdict("four kilobytes of words move exact in under 40 us", done && same(src, dst, 4096) && took < 40u);
}

// -----------------------------------------------------------------------------
void tc_lines() {
    fill(src, 64, 0x77u);
    const uint32_t l0 = ch4_on_line0;
    const uint32_t l1 = ch4_on_line1;
    C4::route(0, true);
    // Each block's answer is dropped: a block that did not end raises no
    // completion, and the handler counts each verdict judges fail.
    (void)run_c4({.read = src, .write = dst, .count = 64});
    brio::spin_us<Ruler>(50);
    print(serial, "  routed to line 0: line-0 handler +", ch4_on_line0 - l0, ", line-1 handler +",
          ch4_on_line1 - l1, crlf);
    bench.verdict("a completion routed to line 0 is served on line 0 alone, once",
                  ch4_on_line0 == l0 + 1u && ch4_on_line1 == l1 && !C4::pending(0));
    C4::route(0, false);
    C4::route(1, true);
    (void)run_c4({.read = src, .write = dst, .count = 64});
    brio::spin_us<Ruler>(50);
    print(serial, "  routed to line 1: line-0 handler +", ch4_on_line0 - l0 - 1u, ", line-1 handler +",
          ch4_on_line1 - l1, crlf);
    bench.verdict("the same channel routed to line 1 is served on line 1 alone, once",
                  ch4_on_line0 == l0 + 1u && ch4_on_line1 == l1 + 1u && !C4::pending(1));
    C4::route(1, false);
    C4::route(0, true);
    const uint32_t q0 = ch4_on_line0;
    (void)run_c4({.read = src, .write = dst, .count = 64, .config = {.irq_quiet = true}});
    brio::spin_us<Ruler>(50);
    const bool quiet_silent = ch4_on_line0 == q0 && !C4::raised();
    C4::null_trigger();
    brio::spin_us<Ruler>(50);
    print(serial, "  IRQ_QUIET: the completion raised ", ch4_on_line0 - q0, " interrupt(s), the null trigger after it ",
          ch4_on_line0 - q0, " in all", crlf);
    bench.verdict("under IRQ_QUIET a completion is silent and a null trigger raises exactly one",
                  quiet_silent && ch4_on_line0 == q0 + 1u);
    C4::stop();
}

// -----------------------------------------------------------------------------
void td_chain() {
    fill(src, 512, 0xC4C5u);
    fill(dst, 512, 0);
    C5::stop();
    const bool prepared = C5::prepare({.read = src + 256, .write = dst + 256, .count = 256});
    const bool started = C4::load({.read = src, .write = dst, .count = 256, .config = {.chain_to = 5}});
    const bool ended =
        brio::wait_until<Ruler>([] { return !C4::busy() && !C5::busy() && C5::count() == 0u; }, 10'000u);
    print(serial, "  channel 4 chained to 5: ", ended ? "" : "NOT ENDED in 10 ms, ", "4 raised=", C4::raised(), " 5 raised=", C5::raised(),
          ", 5's count ", C5::count(), ", both halves ", same(src, dst, 512) ? "exact" : "WRONG", crlf);
    bench.verdict("the chained channel, prepared and waiting, ran at the first one's completion: both "
                  "halves exact, both raised",
                  prepared && started && ended && C4::raised() && C5::raised() && same(src, dst, 512));
    C4::stop();
    C5::stop();
}

// -----------------------------------------------------------------------------
void te_ring() {
    fill(src, 16, 0xABu);
    fill(dst, 64, 0);
    const bool done = run_c4({.read = src, .write = dst, .count = 64, .config = {.ring_bits = 4}});
    bool four_times = true;
    for (uint32_t i = 0; i < 64u; ++i) {
        four_times = four_times && dst[i] == src[i & 15u];
    }
    print(serial, "  a sixteen-byte ring read into sixty-four bytes: ", four_times ? "the pattern four times" : "WRONG",
          crlf);
    bench.verdict("RING_SIZE wraps the read address every sixteen bytes", done && four_times);
    C4::stop();
}

// -----------------------------------------------------------------------------
void tf_pacing() {
    fill(src, 1000, 0x11u);
    DmaTimer<0>::set(1, 125);   // clk_sys / 125 = 1 MHz
    const uint32_t t0 = Ruler::now();
    const bool done = run_c4({.read = src, .write = dst, .count = 1000, .config = {.treq = DmaTimer<0>::dreq()}});
    const uint32_t took = Ruler::now() - t0;
    DmaTimer<0>::stop();
    print(serial, "  a thousand bytes at one request a microsecond: ", took, " us", crlf);
    bench.verdict("the pacing timer at X/Y = 1/125 moves one byte a microsecond, within 10 %",
                  done && same(src, dst, 1000) && took >= 990u && took <= 1100u);
    C4::stop();
}

// -----------------------------------------------------------------------------
uint32_t crc32_msb(const uint8_t* p, uint32_t n, uint32_t crc) {
    for (uint32_t i = 0; i < n; ++i) {
        crc ^= static_cast<uint32_t>(p[i]) << 24;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80000000u) != 0u ? (crc << 1) ^ 0x04C11DB7u : crc << 1;
        }
    }
    return crc;
}
uint32_t reverse32(uint32_t v) {
    uint32_t r = 0;
    for (int i = 0; i < 32; ++i) {
        r = (r << 1) | (v & 1u);
        v >>= 1;
    }
    return r;
}

void tg_sniffer() {
    fill(src, 256, 0xCAFEu);
    uint32_t sum = 0;
    for (uint32_t i = 0; i < 256u; ++i) {
        sum += src[i];
    }
    DmaSniffer::start(4, {.calc = DmaSniffCalc::sum}, 0);
    // Each block's answer is dropped: a block that did not end leaves the
    // sniffer short of the bytes, and the result each verdict judges wrong.
    (void)run_c4({.read = src, .write = dst, .count = 256, .config = {.sniff = true}});
    const uint32_t got_sum = DmaSniffer::result();
    DmaSniffer::start(4, {.calc = DmaSniffCalc::crc16}, 0xFFFFu);
    (void)run_c4({.read = src, .write = dst, .count = 256, .config = {.sniff = true}});
    const uint32_t got_crc16 = DmaSniffer::result() & 0xFFFFu;
    const uint16_t want_crc16 = crc16(src, 256);
    DmaSniffer::start(4, {.calc = DmaSniffCalc::crc32}, 0xFFFFFFFFu);
    (void)run_c4({.read = src, .write = dst, .count = 256, .config = {.sniff = true}});
    const uint32_t got_crc32 = DmaSniffer::result();
    const uint32_t want_crc32 = crc32_msb(src, 256, 0xFFFFFFFFu);
    DmaSniffer::start(4, {.calc = DmaSniffCalc::crc32, .out_reverse = true, .out_invert = true}, 0xFFFFFFFFu);
    (void)run_c4({.read = src, .write = dst, .count = 256, .config = {.sniff = true}});
    const uint32_t got_rev_inv = DmaSniffer::result();
    DmaSniffer::stop();
    print(serial, "  sum ", got_sum, " (", sum, "), crc16 ", hex(got_crc16), " (", hex(want_crc16), "), crc32 ",
          hex(got_crc32), " (", hex(want_crc32), "), reversed+inverted ", hex(got_rev_inv), " (",
          hex(~reverse32(want_crc32)), ")", crlf);
    bench.verdict("the sniffer's sum is the bytes' sum", got_sum == sum);
    bench.verdict("its CRC-16 is util/crc.hpp's CRC-16-CCITT at the same seed", got_crc16 == want_crc16);
    bench.verdict("its CRC-32 is the MSB-first 0x04C11DB7 polynomial from the seed given",
                  got_crc32 == want_crc32);
    bench.verdict("OUT_REV and OUT_INV present the same result bit-reversed and inverted",
                  got_rev_inv == ~reverse32(want_crc32));
    C4::stop();
}

// -----------------------------------------------------------------------------
void th_bus_error() {
    fill(dst, 64, 0);
    C4::route(0, true);
    const uint32_t l0 = ch4_on_line0;
    const auto* hole = reinterpret_cast<const volatile void*>(0x40100000u);   // no peripheral answers here
    const bool started = C4::load({.read = hole, .write = dst, .count = 16, .config = {.size = DmaSize::word}});
    const bool ended = brio::wait_until<Ruler>([] { return !C4::busy(); }, 10'000u);
    brio::spin_us<Ruler>(50);
    const uint32_t errors = C4::errors();
    print(serial, "  a word block reading 0x40100000: busy=", C4::busy(), " count=", C4::count(),
          " errors=", hex(errors), " (AHB ", (errors & DmaError::ahb) != 0u, ", read ",
          (errors & DmaError::read) != 0u, ", write ", (errors & DmaError::write) != 0u,
          "), line-0 handler +", ch4_on_line0 - l0, ", dst[0]=", hex(dst[0]), crlf);
    bench.verdict("the block ended one way or the other and the channel came back", started && ended);
    C4::clear_errors();
    bench.verdict("the error bits clear by writing one", C4::errors() == 0u);
    fill(src, 64, 0x42u);
    const bool again = run_c4({.read = src, .write = dst, .count = 64});
    bench.verdict("and the channel copies again afterwards", again && same(src, dst, 64));

    // THE WRITE SIDE: a block WRITING into the same hole - WRITE_ERROR
    // where the read leg set READ_ERROR (2.5.6's error bits), the channel
    // halted, the line raised once.
    const uint32_t l1 = ch4_on_line0;
    auto* const hole_w = reinterpret_cast<volatile void*>(0x40100000u);
    const bool started_w = C4::load({.read = src, .write = hole_w, .count = 16, .config = {.size = DmaSize::word}});
    const bool ended_w = brio::wait_until<Ruler>([] { return !C4::busy(); }, 10'000u);
    brio::spin_us<Ruler>(50);
    const uint32_t werr = C4::errors();
    print(serial, "  a word block writing 0x40100000: busy=", C4::busy(), " count=", C4::count(), " errors=", hex(werr),
          " (AHB ", (werr & DmaError::ahb) != 0u, ", read ", (werr & DmaError::read) != 0u, ", write ",
          (werr & DmaError::write) != 0u, "), line-0 handler +", ch4_on_line0 - l1, crlf);
    bench.verdict("A WRITE INTO THE HOLE is a WRITE_ERROR: the channel halts with AHB_ERROR and WRITE_ERROR set, READ_ERROR "
                  "clear, and raises its line once",
                  started_w && ended_w && (werr & DmaError::ahb) != 0u && (werr & DmaError::write) != 0u &&
                      (werr & DmaError::read) == 0u && ch4_on_line0 == l1 + 1u);
    C4::clear_errors();

    // UNDER IRQ_QUIET (the SPI host's transmit engine binds its channel so,
    // its completion proven by the receive engine): a completion is silent
    // (letter c) but a bus error is not - CTRL.AHB_ERROR's note, the channel
    // "always raises its channel IRQ flag" on an error.
    const uint32_t l2 = ch4_on_line0;
    const bool started_q =
        C4::load({.read = hole, .write = dst, .count = 16, .config = {.size = DmaSize::word, .irq_quiet = true}});
    const bool ended_q = brio::wait_until<Ruler>([] { return !C4::busy(); }, 10'000u);
    brio::spin_us<Ruler>(50);
    const uint32_t qerr = C4::errors();
    print(serial, "  the same read error with IRQ_QUIET: errors=", hex(qerr), ", line-0 handler +", ch4_on_line0 - l2,
          crlf);
    bench.verdict("A BUS ERROR UNDER IRQ_QUIET STILL RAISES THE LINE: the read error halts the quiet channel and its "
                  "handler runs once",
                  started_q && ended_q && (qerr & DmaError::read) != 0u && ch4_on_line0 == l2 + 1u);
    C4::clear_errors();
    const bool again2 = run_c4({.read = src, .write = dst, .count = 64});
    bench.verdict("and the channel copies again after both", again2 && same(src, dst, 64) && C4::errors() == 0u);
    C4::stop();
}

// -----------------------------------------------------------------------------
void ti_instrument() {
    const bool up = Instrument::init(clock, 3'000'000, {}, UartRx::loopback);
    bench.verdict("the instrument comes up with an engine in each slot, on its loop-back", up);
    uint32_t tx_state = 0x12345678u;
    uint32_t rx_state = 0x12345678u;
    auto next = [](uint32_t& s) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<uint8_t>(s);
    };
    const uint32_t irqs0 = dma0_irqs;
    uint32_t sent = 0;
    uint32_t good = 0;
    bool wrong = false;
    const uint32_t t0 = Ruler::now();
    while (good < 4096u && !wrong && Ruler::now() - t0 < 500'000u) {
        while (sent < 4096u) {
            uint8_t chunk[128];
            uint32_t n = 0;
            uint32_t peek = tx_state;
            while (n < sizeof chunk && sent + n < 4096u) {
                chunk[n++] = next(peek);
            }
            const uint32_t queued = Instrument::write_bulk(std::span<const uint8_t>(chunk, n));
            for (uint32_t i = 0; i < queued; ++i) {
                (void)next(tx_state);
            }
            sent += queued;
            if (queued < n) {
                break;
            }
        }
        (void)Instrument::harvest();
        uint8_t got[128];
        const uint32_t n = Instrument::read_bulk(got);
        for (uint32_t i = 0; i < n && !wrong; ++i) {
            if (got[i] != next(rx_state)) {
                wrong = true;
            } else {
                ++good;
            }
        }
    }
    const uint32_t took = Ruler::now() - t0;
    const uint32_t irqs = dma0_irqs - irqs0;
    if (wrong) {
        uint8_t got[8] = {};
        (void)Instrument::read_bulk(got);
        print(serial, "  MISMATCH after ", good, " good bytes: sent ", sent, ", the next received ", hex(got[0]),
              " ", hex(got[1]), " ", hex(got[2]), " ", hex(got[3]), crlf);
    }
    print(serial, "  4096 bytes through UART1's loop-back on two engines at 3 Mbaud: ", good, " exact in ", took,
          " us, ", irqs, " line-0 interrupts (the console's blocks among them), faults ",
          Instrument::dma_faults(), ", errors FE ", Instrument::frame_errors(), " OE ",
          Instrument::hw_overruns(), " ring ", Instrument::rx_overruns(), crlf);
    bench.verdict("every byte the transmit engine poured, the receive engine harvested, in order",
                  good == 4096u && !wrong);
    bench.verdict("no fault, no error, no overrun", Instrument::dma_faults() == 0u &&
                                                        Instrument::frame_errors() == 0u &&
                                                        Instrument::hw_overruns() == 0u &&
                                                        Instrument::rx_overruns() == 0u);
    const uint32_t pm = wire_permille<Instrument>(3'000'000);
    print(serial, "  1024 frames out through the transmit engine in ", pm,
          " thousandths of their wire time at 3 Mbaud", crlf);
    bench.verdict("THE LINE RUNS AT THE RATE ASKED: 1024 frames through the transmit engine in their "
                  "wire time at 3 Mbaud, -1 % to +3 % (the loop alone shares the divisor at both ends)",
                  wire_ok(pm));
    Instrument::release();
}

// -----------------------------------------------------------------------------
void tj_console_engine() {
    const uint32_t blocks = serial_blocks;
    console_drain();
    const uint32_t b0 = serial_blocks;
    // A burst four times the ring: print() spins on the ring while the
    // engine drains it block by block.
    for (uint32_t line = 0; line < 8u; ++line) {
        print(serial, "  ");
        for (uint32_t i = 0; i < 25u; ++i) {
            print(serial, "0123456789");
        }
        print(serial, crlf);
    }
    const bool idle = brio::console_drain<Ruler, Serial>(500'000u);
    const uint32_t used = serial_blocks - b0;
    print(serial, "  2064 bytes of burst went out in ", used, " block(s) of the console's engine (", blocks,
          " before this letter), faults ", Serial::dma_faults(), ", idle after the drain: ", idle, crlf);
    bench.verdict("the burst left in more than one block and the transport was idle again after it",
                  used > 1u && idle);
    bench.verdict("no fault on the console's engine", Serial::dma_faults() == 0u);
}

// Diagnostic halves: one engine at a time on the same loop-back, each on the
// channel its request owns in this image (the instrument's two).
using TxOnly = Uart<1, instrument_pins, 1024, 1024, DmaTxEngine<2>, NoDmaEngine>;
using RxOnly = Uart<1, instrument_pins, 1024, 1024, NoDmaEngine, DmaRxEngine<3>>;

// UART1's vector goes to whichever transport owns the instance now.
using IsrFn = bool (*)();
volatile IsrFn uart1_isr = nullptr;

template <typename T>
void half_loop(const char* name) {
    uart1_isr = &T::isr;
    const bool up = T::init(clock, 3'000'000, {}, UartRx::loopback);
    uint8_t out[512];
    fill(out, 512, 0x3131u);
    uint8_t in[512] = {};
    uint32_t got = 0;
    const uint32_t t0 = Ruler::now();
    // Whole: 512 bytes into a 1024-byte ring, empty after init().
    (void)T::write_bulk(out);
    while (got < 512u && Ruler::now() - t0 < 100'000u) {
        (void)T::harvest();
        got += T::read_bulk(std::span<uint8_t>(in + got, 512u - got));
    }
    print(serial, "  ", name, ": up=", up, " got ", got, " in ", Ruler::now() - t0, " us, exact=", same(out, in, got),
          "; first ", hex(in[0]), " ", hex(in[1]), " ", hex(in[2]), " (", hex(out[0]), " ", hex(out[1]), " ",
          hex(out[2]), "); rx ch3 count ", DmaChannel<3>::count(), " busy ", DmaChannel<3>::busy(),
          " credits ", DmaChannel<3>::debug_credits(), " raw ", DmaChannel<3>::raised(), "; tx ch2 count ",
          DmaChannel<2>::count(), " busy ", DmaChannel<2>::busy(), "; UART FR ", hex(T::Resource::flags()),
          " DMACR ", hex(T::Resource::regs().UARTDMACR), crlf);
    bench.verdict(name, ": 512 bytes back exact", got == 512u && same(out, in, 512));
    const uint32_t pm = wire_permille<T>(3'000'000);
    print(serial, "  1024 frames out in ", pm, " thousandths of their wire time at 3 Mbaud", crlf);
    bench.verdict(name, ": 1024 frames in their wire time at 3 Mbaud, -1 % to +3 %", wire_ok(pm));
    T::release();
    uart1_isr = nullptr;
}
void tk_tx_only() { half_loop<TxOnly>("the transmit engine alone, the receiver on its interrupt"); }
void tl_rx_only() { half_loop<RxOnly>("the receive engine alone, the transmitter on its interrupt"); }

/// tx_idle() under the transmit engine, on the pad: eight frames of 0xFF
/// at 9600 baud on GP4 with the loop-back off, the pad read through SIO's
/// GPIO_IN - one falling edge a frame, its start bit - and tx_idle() (the
/// ring empty, no block in flight, UARTFR.BUSY clear) turning true at the
/// last stop bit's end, ten bit times after the last edge.
void tt_tx_idle_engine() {
    constexpr uint32_t bit_us = 1'000'000u / 9600u;
    uart1_isr = &TxOnly::isr;
    const bool up = TxOnly::init(clock, 9600);
    brio::spin_us<Ruler>(5000);
    static const uint8_t ones[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    bool level = Pin<4>::read();
    uint32_t falls = 0;
    uint32_t first_fall = 0;
    uint32_t last_fall = 0;
    uint32_t idle_at = 0;
    bool idle_seen = false;
    // Whole: eight bytes into a 1024-byte ring, empty after init().
    (void)TxOnly::write_bulk(ones);
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 12u * 10u * bit_us) {
        const uint32_t t = Ruler::now();
        const bool now_level = Pin<4>::read();
        if (level && !now_level) {
            if (falls == 0u) {
                first_fall = t;
            }
            last_fall = t;
            ++falls;
        }
        level = now_level;
        if (!idle_seen && TxOnly::tx_idle()) {
            idle_at = t;
            idle_seen = true;
        }
    }
    const int32_t after = static_cast<int32_t>(idle_at - (last_fall + 10u * 1'000'000u / 9600u));
    print(serial, "  8 frames of 0xFF at 9600 on GP4 through the transmit engine: ", falls,
          " start bits; tx_idle() ", idle_seen ? "" : "NEVER ", "true ", after,
          " us from the last stop bit's end (a bit is ", bit_us, " us)", crlf);
    bench.verdict("tx_idle() IS THE WIRE'S under the transmit engine: never before the last "
                  "stop bit's end, and within a bit time after it",
                  up && idle_seen && falls == 8u && after >= -2 &&
                      after <= static_cast<int32_t>(bit_us));
    // THE PAD'S OWN CLOCK: eight start bits back to back are seven frames
    // apart, ten bit periods each at the rate asked.
    const uint32_t span = last_fall - first_fall;
    const uint32_t frames_us = 7u * 10u * 1'000'000u / 9600u;
    print(serial, "  the first to the last start bit: ", span, " us (seven frames at 9600: ", frames_us,
          " us)", crlf);
    bench.verdict("THE PAD RUNS AT THE RATE ASKED: seven frames between the first and the last start "
                  "bit, within a per cent of 9600 baud",
                  falls == 8u && span * 100u >= frames_us * 99u && span * 100u <= frames_us * 101u);
    TxOnly::release();
    uart1_isr = nullptr;
}

// -----------------------------------------------------------------------------
using Copier = DmaCopyEngine<8>;
using Beat = DmaTxEngine<9, uint32_t>;
static_assert(dma_claim<DmaSlotId<0, 9>, HandChannel<9>>);   // poured unpaced, by hand
alignas(4) volatile uint32_t beat_cell = 0;
volatile uint32_t beat_blocks = 0;

/// The copy engine's block waited out, bounded.
bool copier_done() {
    return brio::wait_until<Ruler>([] { return !Copier::busy(); }, 10'000u) && Copier::errors() == 0u;
}
/// One block of the beat engine waited out on its completion count.
bool beat_done(uint32_t before) {
    return brio::wait_until<Ruler>([before] { return beat_blocks != before; }, 10'000u);
}
/// The beat engine's channel's DATA_SIZE field, read back.
uint32_t beat_size() {
    return (DmaChannel<Beat::channel>::ctrl() & DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS) >> DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB;
}

void tm_engines() {
    Copier::arm(DmaReport::errors);   // polled: the channel on no line
    auto* const s32 = reinterpret_cast<uint32_t*>(src);
    auto* const d32 = reinterpret_cast<uint32_t*>(dst);
    fill(src, 4096, 0xC0DEu);
    fill(dst, 4096, 0u);
    const bool w = Copier::copy(d32, s32, 1024u) && copier_done();
    bench.verdict("copy: 4096 bytes as 1024 words, exact", w && same(src, dst, 4096));

    fill(dst, 4096, 0u);
    const bool h = Copier::copy(reinterpret_cast<uint16_t*>(dst + 2), reinterpret_cast<const uint16_t*>(src + 2), 255u) &&
                   copier_done();
    bench.verdict("copy: 255 half-words, exact, the bytes either side untouched",
                  h && same(src + 2, dst + 2, 510) && dst[0] == 0u && dst[1] == 0u && dst[512] == 0u);

    fill(dst, 4096, 0u);
    const bool b = Copier::copy(dst + 1, src + 3, 1001u) && copier_done();
    bench.verdict("copy: 1001 bytes between odd addresses, exact, the bytes either side untouched",
                  b && same(src + 3, dst + 1, 1001) && dst[0] == 0u && dst[1002] == 0u);

    const uint32_t cell = 0xA5C30F96u;
    fill(dst, 4096, 0u);
    const bool f = Copier::fill(d32, &cell, 256u) && copier_done();
    bool filled = true;
    for (uint32_t i = 0; i < 256u; ++i) {
        filled = filled && d32[i] == cell;
    }
    bench.verdict("fill: 256 words from one cell, exact, the word after untouched", f && filled && d32[256] == 0u);

    const bool misaligned = !Copier::copy(reinterpret_cast<uint16_t*>(dst + 1), reinterpret_cast<const uint16_t*>(src), 4u);
    const bool empty = !Copier::copy(d32, s32, 0u);
    const bool first = Copier::copy(d32, s32, 1024u);
    const bool second = Copier::copy(d32, s32, 4u);
    (void)copier_done();
    bench.verdict("refused: a half-word run at an odd address, an empty run, a block over a running one",
                  misaligned && empty && first && !second);
    Copier::stop();

    // the beat per block, one engine
    Beat::arm(&beat_cell, Dreq::permanent);
    alignas(4) static const uint8_t bytes[4] = {0x11u, 0x22u, 0x33u, 0x44u};
    alignas(4) static const uint16_t halves[2] = {0x5566u, 0x7788u};
    alignas(4) static const uint32_t words[1] = {0x99AABBCCu};
    beat_cell = 0xEEEEEEEEu;
    uint32_t n0 = beat_blocks;
    const bool b8 = Beat::start(std::span<const uint8_t>(bytes)) && beat_done(n0);
    const uint32_t after8 = beat_cell;
    const uint32_t size8 = beat_size();
    n0 = beat_blocks;
    const bool b16 = Beat::start(std::span<const uint16_t>(halves)) && beat_done(n0);
    const uint32_t after16 = beat_cell;
    const uint32_t size16 = beat_size();
    n0 = beat_blocks;
    const bool b32 = Beat::start(std::span<const uint32_t>(words)) && beat_done(n0);
    const uint32_t after32 = beat_cell;
    const uint32_t size32 = beat_size();
    print(serial, "  one word cell, three runs: ", hex(after8), " (DATA_SIZE ", size8, "), ", hex(after16),
          " (", size16, "), ", hex(after32), " (", size32, ")", crlf);
    bench.verdict("the beat follows the run: a byte run writes the cell's low byte, a half-word run its "
                  "low half, a word run the whole word, DATA_SIZE 0, 1, 2",
                  b8 && b16 && b32 && after8 == 0xEEEEEE44u && after16 == 0xEEEE7788u && after32 == 0x99AABBCCu &&
                      size8 == 0u && size16 == 1u && size32 == 2u);
    const bool odd = !Beat::start(reinterpret_cast<const uint16_t*>(bytes + 1), 1u);
    bench.verdict("a half-word run at an odd address is refused and the claim given back", odd && !Beat::busy());
    Beat::stop();
}

/// What the last breaks_through() measured of its line before the slots
/// (wire_permille).
uint32_t breaks_wire = 0;

/// K BREAKS IN N SLOTS on UART1's loop-back at 115200: 64 slots, four of
/// them a break (UARTLCR_H.BRK held two frames) instead of their byte.
/// Sent through the transmit engine; received by the interrupt receiver
/// (TxOnly) and by the receive engine (Instrument), the stream judged
/// against the 60 bytes that were sent.
template <typename T>
uint32_t breaks_through(uint8_t* got, uint32_t room, uint32_t& kept) {
    constexpr uint32_t frame_us = 10u * 1'000'000u / 115200u + 1u;
    const bool up = T::init(clock, 115200, {}, UartRx::loopback);
    breaks_wire = wire_permille<T>(115200, 10u, 256u);
    brio::spin_us<Ruler>(20 * frame_us);
    uint8_t junk[32];
    (void)T::harvest();
    while (T::read_bulk(junk) != 0u) {
    }
    T::clear_errors();
    kept = 0;
    uint32_t n = 0;
    // A wait that runs out (a transmitter not idle, or a ring with no room,
    // after a hundred frame times) means the slots were not the ones
    // judged: the leg answers zero bytes and its verdicts fail.
    bool on_time = true;
    for (uint32_t i = 0; i < 64u; ++i) {
        if (i == 9u || i == 24u || i == 41u || i == 58u) {
            on_time = brio::wait_until<Ruler>([] { return T::tx_idle(); }, 100u * frame_us) && on_time;
            T::Resource::break_send(true);
            brio::spin_us<Ruler>(2u * frame_us);
            T::Resource::break_send(false);
            // The break's entry waited out and LOOKED AT before the next
            // byte lands: the look skips the drop with nothing clean queued
            // behind it.
            brio::spin_us<Ruler>(5u * frame_us);
            (void)T::harvest();
            n += T::read_bulk({got + n, room - n});
            continue;
        }
        const uint8_t b = static_cast<uint8_t>(0x40u + i);
        on_time = brio::wait_until<Ruler>([&b] { return T::write_bulk({&b, 1}) != 0u; }, 100u * frame_us) &&
                  on_time;
        ++kept;
        // THE CONSUMER KEEPS UP, a look a slot: the receive ring skips
        // what it holds at the look after a drop (util/ring.hpp's
        // SkipRing), so a stream read once at its end would lose every
        // clean byte queued before the last break - the slot is waited
        // out (its frame and the receive time-out) and taken.
        brio::spin_us<Ruler>(5u * frame_us);
        (void)T::harvest();
        n += T::read_bulk({got + n, room - n});
    }
    brio::spin_us<Ruler>(80u * frame_us);
    (void)T::harvest();
    while (n < room) {
        const uint32_t k = T::read_bulk({got + n, room - n});
        if (k == 0u) {
            break;
        }
        n += k;
    }
    return up && on_time ? n : 0u;
}

void tv_breaks() {
    static uint8_t got[128];
    uint32_t kept = 0;
    // The interrupt receiver: each break an entry flagged BE and FE, dropped.
    uart1_isr = &TxOnly::isr;
    const uint32_t n_irq = breaks_through<TxOnly>(got, sizeof got, kept);
    uint32_t wrong = 0;
    for (uint32_t i = 0, j = 0; i < 64u; ++i) {
        if (i == 9u || i == 24u || i == 41u || i == 58u) {
            continue;
        }
        if (j >= n_irq || got[j] != static_cast<uint8_t>(0x40u + i)) {
            ++wrong;
        }
        ++j;
    }
    const uint32_t be = TxOnly::break_errors();
    print(serial, "  64 slots, 4 breaks, the interrupt receiver: ", n_irq, " of ", kept,
          " bytes back, ", wrong, " wrong, BE ", be, " FE ", TxOnly::frame_errors(), crlf);
    bench.verdict("K BREAKS IN N SLOTS, the interrupt receiver: N - K bytes intact and in "
                  "order, each break its own entry, counted and dropped",
                  n_irq == kept && wrong == 0u && be == 4u);
    print(serial, "  its line before the slots: 256 frames in ", breaks_wire,
          " thousandths of their wire time at 115200", crlf);
    bench.verdict("and its line runs at the rate asked: 256 frames in their wire time at 115200, "
                  "-1 % to +3 %", wire_ok(breaks_wire));
    TxOnly::release();
    uart1_isr = nullptr;

    // The receive engine: the channel moves the BYTE of every entry - a
    // break's zero included, its flags living in bits the byte beat drops
    // - the error interrupt counts each, and no clear reads UARTDR, so
    // every byte sent is in the stream, in order.
    uart1_isr = &Instrument::isr;
    const uint32_t n_dma = breaks_through<Instrument>(got, sizeof got, kept);
    uint32_t matched = 0;
    uint32_t zeros = 0;
    for (uint32_t j = 0, i = 0; j < n_dma; ++j) {
        while (i < 64u && (i == 9u || i == 24u || i == 41u || i == 58u)) {
            ++i;
        }
        if (i < 64u && got[j] == static_cast<uint8_t>(0x40u + i)) {
            ++matched;
            ++i;
        } else if (got[j] == 0u) {
            ++zeros;
        }
    }
    const uint32_t be_dma = Instrument::break_errors();
    print(serial, "  the same under the receive engine: ", n_dma, " bytes back, the ", matched,
          " of ", kept, " sent among them in order, ", zeros, " break zeros, BE ", be_dma,
          " FE ", Instrument::frame_errors(), crlf);
    bench.verdict("AND UNDER THE ENGINE NO CLEAR TAKES A BYTE: every byte sent is in the "
                  "stream and in order, each break counted once by the error interrupt; "
                  "each break is also the zero byte of its entry, which a byte beat cannot "
                  "tell from data (docs/pl011/README.md)",
                  matched == kept && zeros == 4u && n_dma == kept + 4u && be_dma == 4u);
    print(serial, "  its line before the slots: 256 frames in ", breaks_wire,
          " thousandths of their wire time at 115200", crlf);
    bench.verdict("and its line runs at the rate asked through the transmit engine: 256 frames in "
                  "their wire time at 115200, -1 % to +3 %", wire_ok(breaks_wire));
    Instrument::release();
    uart1_isr = nullptr;
}

// -----------------------------------------------------------------------------
// o  THE OVERRUN A STALLED RECEIVE ENGINE LEAVES (the overrun-storm class)
//
// A handler that cannot serve a standing flag and never disarms it
// re-enters for ever; a flag that stands where the handler cannot see it
// hides every event after the first. Under a receive engine the PL011
// transport arms the four error interrupts and nothing else of the
// receiver. The overrun interrupt rises from UARTRSR's OE, which is
// STICKY (4.2.8: set "if data is received and the receive FIFO is already
// full", cleared by a write of the register), so the entry clears it - and
// masks the source until the next publish, because a FIFO that stays full
// under a consumer that does not read would raise it again with every
// frame that lands. The letter makes the worst case three times: a run
// that fills the ring whole and finds no room to re-arm (nobody consumes),
// the FIFO filling behind the idle channel, and four thousand frames more
// at 3 Mbaud landing on it; then the consumer comes back, and the next
// episode. Every UART1 entry is counted, during each and in the silence
// after it. AND THE RECEIVER AFTER EACH EPISODE IS JUDGED BY CONTENT: the
// consumer's return reads what the episode left (the ring's first lap and
// the FIFO's tail behind the one gap the overrun leaves), then a numbered
// run of 4096 bytes goes round the loop while it is read - a xorshift
// stream, whose period of 2^32 - 1 lets no loss, repeat or stale byte
// pass as the stream - and it must come back whole, in order, with
// nothing before it and nothing after it, the receiver's skips moved by
// exactly one over the episode and by none over the run.

volatile uint32_t uart1_entries = 0;

/// One overrun episode: 5120 frames at 3 Mbaud into the ring with nobody
/// reading it - the ring fills, its engine finds no room to re-arm, the
/// FIFO fills behind the idle channel and the rest lands on it. Returns
/// the UART1 entries the episode cost, and clears `episodes_whole` when the
/// 5120 frames were not all queued and sent within 100 ms (17 ms of wire).
bool episodes_whole = true;
uint32_t overrun_episode() {
    static uint8_t out[1024];
    fill(out, sizeof out, 0x5151u);
    const uint32_t e0 = uart1_entries;
    const uint32_t t0 = Ruler::now();
    uint32_t queued = 0;
    while (queued < 5120u && Ruler::now() - t0 < 100'000u) {
        const uint32_t want = 5120u - queued;
        queued += Instrument::write_bulk(std::span<const uint8_t>(out, want < sizeof out ? want : sizeof out));
    }
    const bool sent = brio::wait_until<Ruler>([] { return Instrument::tx_idle(); }, 100'000u);
    episodes_whole = episodes_whole && queued == 5120u && sent;
    brio::spin_us<Ruler>(200);
    return uart1_entries - e0;
}

/// What the receiver did after one episode (to_stalled_overrun()).
struct AfterEpisode {
    uint32_t skips_episode = 0;   ///< the ring's skips over the episode and the consumer's return
    uint32_t good = 0;            ///< bytes of the numbered run received in order before the first wrong one
    bool wrong = false;           ///< a received byte was not the run's next
    uint32_t sent = 0;            ///< bytes of the run the transmit ring took
    uint32_t skips_run = 0;       ///< the ring's skips over the run
    uint32_t after = 0;           ///< bytes received once the run was whole
    uint8_t first_wrong = 0;      ///< the byte that broke the run, when one did
    uint8_t wanted = 0;           ///< the byte the run wanted there
};

/// The consumer's return after an episode, then the numbered run. The
/// return reads the ring and the FIFO empty: four looks, each a harvest()
/// and read_bulk() until the ring is empty, 500 us apart - the first finds
/// the ring full and the engine idle, the second re-arms it over the room
/// the first freed and takes the FIFO's 32 frames, the last two find
/// nothing (32 frames at 3 Mbaud are 107 us). The run: 4096 bytes of the
/// xorshift stream from `seed`, queued as the transmit ring takes them and
/// read as they come, for at most 500 ms (4096 frames at 3 Mbaud are
/// 13.7 ms of wire); then 200 us of line time (60 frames) and one more
/// look, which must find nothing.
AfterEpisode after_episode(uint32_t seed, uint32_t skips0) {
    AfterEpisode a{};
    uint8_t sink[64];
    for (uint8_t pass = 0; pass < 4u; ++pass) {
        (void)Instrument::harvest();
        while (Instrument::read_bulk(sink) != 0u) {
        }
        brio::spin_us<Ruler>(500);
    }
    a.skips_episode = (Instrument::rx_skips() - skips0) & 0xFFu;
    const uint32_t skips1 = Instrument::rx_skips();
    uint32_t tx_state = seed;
    uint32_t rx_state = seed;
    auto next = [](uint32_t& s) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<uint8_t>(s);
    };
    const uint32_t t0 = Ruler::now();
    while (a.good < 4096u && !a.wrong && Ruler::now() - t0 < 500'000u) {
        while (a.sent < 4096u) {
            uint8_t chunk[128];
            uint32_t n = 0;
            uint32_t peek = tx_state;
            while (n < sizeof chunk && a.sent + n < 4096u) {
                chunk[n++] = next(peek);
            }
            const uint32_t queued = Instrument::write_bulk(std::span<const uint8_t>(chunk, n));
            for (uint32_t i = 0; i < queued; ++i) {
                (void)next(tx_state);
            }
            a.sent += queued;
            if (queued < n) {
                break;
            }
        }
        (void)Instrument::harvest();
        uint8_t got[128];
        const uint32_t n = Instrument::read_bulk(got);
        for (uint32_t i = 0; i < n && !a.wrong; ++i) {
            const uint8_t want = next(rx_state);
            if (got[i] != want) {
                a.wrong = true;
                a.first_wrong = got[i];
                a.wanted = want;
            } else {
                ++a.good;
            }
        }
    }
    brio::spin_us<Ruler>(200);
    (void)Instrument::harvest();
    while (true) {
        const uint32_t n = Instrument::read_bulk(sink);
        if (n == 0u) {
            break;
        }
        a.after += n;
    }
    a.skips_run = (Instrument::rx_skips() - skips1) & 0xFFu;
    return a;
}

void to_stalled_overrun() {
    uart1_isr = &Instrument::isr;
    const bool up = Instrument::init(clock, 3'000'000, {}, UartRx::loopback);
    Instrument::clear_errors();
    episodes_whole = true;
    uint32_t during[3] = {0, 0, 0};
    uint32_t after = 0;
    uint8_t oe[3] = {0, 0, 0};
    AfterEpisode runs[3]{};
    for (uint8_t k = 0; k < 3u; ++k) {
        const uint32_t skips0 = Instrument::rx_skips();
        during[k] = overrun_episode();
        const uint32_t e1 = uart1_entries;
        brio::spin_us<Ruler>(10'000);
        after += uart1_entries - e1;
        oe[k] = Instrument::hw_overruns();
        // The consumer comes back: the ring read empty and the engine
        // re-armed by harvest(), the FIFO taken - and the receiver it
        // leaves is judged by a numbered run before the next episode.
        runs[k] = after_episode(0x9E3779B9u + k, skips0);
    }
    const uint8_t ring = Instrument::rx_overruns();
    print(serial, "  three episodes of 5120 frames at 3 Mbaud into a 1024-byte ring nobody reads: ",
          during[0], ", ", during[1], " and ", during[2], " UART1 entries, ", after,
          " in the silences after them; OE counted ", oe[0], ", ", oe[1], ", ", oe[2],
          " after each; ring overruns ", ring, ", faults ", Instrument::dma_faults(),
          episodes_whole ? "" : "; AN EPISODE WAS NOT SENT WHOLE in 100 ms", crlf);
    bench.verdict("every episode's 5120 frames went out, the ring filled and the engine found no room "
                  "to re-arm: the ring overruns counted",
                  up && episodes_whole && ring >= 3u);
    bench.verdict("EVERY OVERRUN IS COUNTED AND REPORTED: one OE an episode, three in three - the "
                  "entry clears the sticky status (UARTRSR) the next onset rises from, and the "
                  "publish after it wakes the source",
                  oe[0] == 1u && oe[1] == 2u && oe[2] == 3u);
    bench.verdict("NO STORM: four thousand frames lost on a full FIFO cost the vector one entry or "
                  "two an episode - the source masked from the loss to the next publish - and the "
                  "vector is quiet once the line is",
                  during[0] >= 1u && during[0] <= 4u && during[1] <= 4u && during[2] <= 4u &&
                      after == 0u);
    bool runs_whole = true;
    bool one_skip = true;
    for (uint8_t k = 0; k < 3u; ++k) {
        const AfterEpisode& a = runs[k];
        print(serial, "  after episode ", k + 1u, ": skips over the episode ", a.skips_episode,
              "; the run of 4096 numbered bytes: ", a.sent, " queued, ", a.good, " back in order",
              a.wrong ? " then a WRONG byte " : "", crlf);
        if (a.wrong) {
            print(serial, "    ", hex(a.first_wrong), " where the run wanted ", hex(a.wanted), crlf);
        }
        print(serial, "    skips over the run ", a.skips_run, ", bytes after it ", a.after, crlf);
        runs_whole = runs_whole && a.sent == 4096u && a.good == 4096u && !a.wrong && a.after == 0u &&
                     a.skips_run == 0u;
        one_skip = one_skip && a.skips_episode == 1u;
    }
    bench.verdict("THE RECEIVER AFTER EACH EPISODE: the numbered run of 4096 bytes back whole and in "
                  "order, nothing stale before it and nothing after it, no skip over it",
                  runs_whole);
    bench.verdict("and each episode's loss is ONE gap to the reader: the ring's skips moved by exactly "
                  "one over the episode and the consumer's return",
                  one_skip);
    Instrument::release();
    uart1_isr = nullptr;
}

// -----------------------------------------------------------------------------
// p  THE CONSOLE'S RING BESIDE COPIES, host-fed (OUTSIDE z)
//
// docs/design/dma.md's priority rule on this controller's one bit: in each
// scheduling round every high channel and then ONE normal channel (2.5.7,
// HIGH_PRIORITY). The console UART0 takes a receive engine on channel 1
// over an 8 KB ring for the leg, the host pumps its pattern (brio stress,
// the sink op), and byte copies of 16 KB run back to back on channels 10
// and 11 the whole window: the ring armed at the transport's level (HIGH)
// and at NORMAL through an engine that ignores the level it is asked for,
// the copies at their own level and at HIGH_PRIORITY, one or two - two
// HIGH_PRIORITY copies beside a normal ring being the arbiter's worst
// case. Every byte the host sent is judged. MEASURED: nothing starves the
// ring here at any level - the level decides no correctness on this chip,
// and the Uart offers no level option.
//
//   brio stress --letters p --beyond-vcp --board <board>

/// Channel 1's receive engine armed at the NORMAL level whatever the
/// transport asks: the arrangement the rule replaced.
struct NormalRx : DmaRxEngine<1> {
    NormalRx() = delete;
    static void arm(volatile void* data, Dreq dreq, bool, DmaReport report = DmaReport::blocks) {
        DmaRxEngine<1>::arm(data, dreq, false, report);
    }
};
constexpr uint32_t stress_ring = 8192;
using SinkHigh = Uart<0, console_pins, stress_ring, 256, DmaTxEngine<0>, DmaRxEngine<1>>;
using SinkNormal = Uart<0, console_pins, stress_ring, 256, DmaTxEngine<0>, NormalRx>;

/// Who owns UART0: 0 the console, 1 SinkHigh, 2 SinkNormal.
volatile uint8_t uart0_owner = 0;

using LoadA = DmaCopyEngine<10>;
using LoadB = DmaCopyEngine<11>;
alignas(4) uint8_t load_src[2][16384];
alignas(4) uint8_t load_dst[2][16384];
uint32_t load_blocks = 0;

template <typename E>
void keep_loaded(uint8_t i) {
    if (!E::busy() && E::copy(load_dst[i], load_src[i], 16384u)) {
        ++load_blocks;
    }
}

uint32_t lfsr_state = 0x12345678u;
uint32_t lfsr_step(uint32_t s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

struct SinkLeg {
    bool up = false;
    uint32_t in = 0;         ///< bytes received
    uint32_t gaps = 0;       ///< places the stream skipped positions
    uint32_t lost = 0;       ///< positions skipped there, in all
    uint32_t bad = 0;        ///< bytes matching no position near the expected one
    uint32_t blocks = 0;     ///< copy blocks run beside the leg
    bool ended = false;      ///< the last copies ended within 10 ms of the window's end
    bool high = false;       ///< the ring channel's HIGH_PRIORITY bit, read back
    uint8_t rx_overruns = 0;
    uint8_t hw_overruns = 0;
    uint8_t line_errors = 0;
    uint16_t faults = 0;
    uint32_t skips = 0;      ///< the receive ring's skips over the leg, modulo 256 (rx_skips())
};

/// A run of received bytes against the host's stream: a byte that is not
/// the next position's is looked for among the next 255, confirmed by the
/// byte after it; the positions stepped over were LOST, one GAP. A byte
/// that fits nowhere near is BAD and stands in for the position.
void judge(SinkLeg& leg, const uint8_t* run, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) {
        ++leg.in;
        const uint32_t s = lfsr_step(lfsr_state);
        if (static_cast<uint8_t>(s) == run[i]) {
            lfsr_state = s;
            continue;
        }
        uint32_t t = s;
        bool found = false;
        for (uint32_t k = 1; k <= 255u; ++k) {
            t = lfsr_step(t);
            if (static_cast<uint8_t>(t) == run[i] &&
                (i + 1u == n || static_cast<uint8_t>(lfsr_step(t)) == run[i + 1u])) {
                leg.lost += k;
                ++leg.gaps;
                lfsr_state = t;
                found = true;
                break;
            }
        }
        if (!found) {
            ++leg.bad;
            lfsr_state = s;
        }
    }
}

template <typename Port>
SinkLeg sink_leg(uint8_t who, uint32_t baud, uint32_t window_ms, uint8_t copies, bool copies_high) {
    SinkLeg leg{};
    print(serial, "HOST sink 3 ", baud, " 8N1 ", window_ms, " 0", crlf);
    const uint32_t t_line = Ruler::now();
    console_drain();   // a line cut by a wedged console is the host's to notice
    Serial::release();
    uart0_owner = who;
    leg.up = Port::init(clock, baud);
    leg.high = (DmaChannel<1>::ctrl() & DMA_CH0_CTRL_TRIG_HIGH_PRIORITY_BITS) != 0u;
    LoadA::arm(DmaReport::errors, copies_high);
    LoadB::arm(DmaReport::errors, copies_high);
    load_blocks = 0;
    if (leg.up) {
        // The host settles 140 ms before it pumps: what comes before that
        // is the switch's, not the stream's. A deadline from the command
        // line, not a span from here, hence the loop on the ruler.
        while (Ruler::now() - t_line < 100'000u) {
        }
        uint8_t junk[64];
        (void)Port::harvest();
        while (Port::read_bulk(junk) != 0u) {
        }
        Port::clear_errors();
        const uint32_t skips0 = Port::rx_skips();
        lfsr_state = 0x12345678u;
        uint8_t chunk[64];
        while (Ruler::now() - t_line < window_ms * 1000u) {
            if (copies >= 1u) {
                keep_loaded<LoadA>(0);
            }
            if (copies >= 2u) {
                keep_loaded<LoadB>(1);
            }
            (void)Port::harvest();
            for (;;) {
                const uint32_t n = Port::read_bulk(std::span<uint8_t>(chunk, sizeof chunk));
                if (n == 0u) {
                    break;
                }
                judge(leg, chunk, n);
            }
        }
        leg.rx_overruns = Port::rx_overruns();
        leg.hw_overruns = Port::hw_overruns();
        leg.line_errors = static_cast<uint8_t>(Port::frame_errors() + Port::parity_errors() +
                                               Port::break_errors());
        leg.faults = Port::dma_faults();
        leg.skips = (Port::rx_skips() - skips0) & 0xFFu;   // the ring's skip count is a byte
    }
    // A 16 KB byte copy takes about 0.4 ms unpaced; 10 ms is the budget,
    // and a copy still running then fails the letter's "loaded" verdict.
    leg.ended = brio::wait_until<Ruler>([] { return !LoadA::busy() && !LoadB::busy(); }, 10'000u);
    leg.blocks = load_blocks;
    LoadA::stop();
    LoadB::stop();
    Port::release();
    uart0_owner = 0;
    (void)Serial::init(clock, 115200);
    // A SILENCE BEFORE THE REPORT, the script's contract: whatever it
    // still had in flight lands in the console's ring and is no letter.
    brio::spin_us<Ruler>(500'000);
    uint8_t c = 0;
    while (Serial::read_byte(c)) {
    }
    return leg;
}

/// The legs of letter p: the ring's level (1 the transport's, HIGH; 2
/// normal), how many copies run beside it and at which level.
struct LoadLeg {
    uint8_t who;
    uint8_t copies;
    bool copies_high;
};
constexpr LoadLeg load_legs[] = {
    {1, 2, false},   // the default arrangement: the ring HIGH, the copies at their normal
    {1, 2, true},    // the ring HIGH beside the worst the copies can be
    {2, 2, true},    // the arrangement the rule replaced, against the worst
    {2, 1, true},
    {2, 2, false},   // all three at normal: the round robin of equals
};
constexpr uint8_t load_leg_count = sizeof(load_legs) / sizeof(load_legs[0]);

void tp_ring_beside_copies() {
    print(serial, "  this letter needs brio stress on the other end of the console:", crlf,
          "  brio stress --letters p --beyond-vcp --board <board>", crlf);
    for (uint32_t k = 0; k < 2u; ++k) {
        fill(load_src[k], sizeof load_src[k], 0x7700u + k);
    }
    constexpr uint32_t rungs[] = {115200, 1'000'000, 3'000'000};
    constexpr uint32_t window_ms = 1500;
    bool fed = true;
    bool loaded = true;
    bool levels = true;
    bool reported = true;
    bool whole[load_leg_count];
    bool device_clean[load_leg_count];
    for (uint8_t l = 0; l < load_leg_count; ++l) {
        whole[l] = true;
        device_clean[l] = true;
    }
    for (const uint32_t baud : rungs) {
        for (uint8_t l = 0; l < load_leg_count; ++l) {
            const LoadLeg& g = load_legs[l];
            const SinkLeg leg = g.who == 1u ? sink_leg<SinkHigh>(g.who, baud, window_ms, g.copies, g.copies_high)
                                            : sink_leg<SinkNormal>(g.who, baud, window_ms, g.copies, g.copies_high);
            print(serial, "  sink at ", baud, ", the ring ", leg.high ? "HIGH" : "normal", " beside ", g.copies,
                  g.copies_high ? " HIGH_PRIORITY" : " normal", " 16 KB copies (", leg.blocks, " blocks",
                  leg.ended ? "" : ", NOT ENDED", "): ",
                  leg.in, " byte(s) in, ", leg.gaps, " gap(s) of ", leg.lost, " lost, ", leg.bad,
                  " bad; ring overruns ", leg.rx_overruns, ", OE ", leg.hw_overruns, ", skips ",
                  leg.skips, ", line errors ", leg.line_errors, ", faults ", leg.faults, crlf);
            if (!leg.up || leg.in + leg.lost < baud / 10u / 2u) {
                fed = false;
            }
            if (leg.blocks < 10u || !leg.ended) {
                loaded = false;
            }
            if (leg.high != (g.who == 1u)) {
                levels = false;
            }
            whole[l] = whole[l] && leg.gaps == 0u && leg.bad == 0u;
            if (leg.gaps != 0u && (leg.hw_overruns == 0u || leg.skips == 0u)) {
                reported = false;
            }
            device_clean[l] = device_clean[l] && leg.rx_overruns == 0u && leg.hw_overruns == 0u &&
                              leg.line_errors == 0u && leg.faults == 0u;
        }
    }
    bench.verdict("the host fed every leg (brio stress on the other end)", fed);
    bench.verdict("the copies ran the whole window, block after block, and ended after it", loaded);
    bench.verdict("the ring's channel carried the level asked: HIGH from the transport, normal "
                  "through the engine that ignores it", levels);
    bench.verdict("THE RING AT ITS DEFAULT LEVEL LOSES NOTHING, every byte in order at 115200, 1 Mbaud "
                  "and 3 Mbaud: beside two copies at their own level and beside two HIGH_PRIORITY ones",
                  whole[0] && whole[1] && device_clean[0] && device_clean[1]);
    bench.verdict("WHEREVER BYTES WERE LOST THE TRANSPORT SAID SO: every leg with a gap in the stream "
                  "counted an overrun and moved the ring's skips", reported);
    // The round's text (2.5.7, CTRL.HIGH_PRIORITY) is no reason for this: the RP2350's chapter has
    // the same text, and there this arrangement loses bytes (docs/rp2040/dma.md, "THE LEVEL").
    bench.verdict("AND A RING AT NORMAL LOST NOTHING EITHER, at these three rates - beside two or one "
                  "HIGH_PRIORITY copies of 16 KB and beside two normal ones",
                  whole[2] && whole[3] && whole[4] && device_clean[2] && device_clean[3] &&
                      device_clean[4]);
}

// -----------------------------------------------------------------------------
// r  A RELEASED REQUESTER, THE SAME OWNER AGAIN (the release contract,
//    docs/design/dma.md; no wire)
//
// UART1 owns channels 2 and 3 for the whole image (docs/design/dma.md, "The
// ownership rule"), so what its block holds across a release can reach only
// UART1, initialized again. The staging is the worst release: the block up on
// its loop-back with both DMA enables set, its two channels stopped, four
// frames sent so that they stand in the receive FIFO with its request raised,
// the transmit FIFO's room raising the other - and then the block taken down
// with both enables still set.
//
//   contract  the block held in reset, which is this chip's gate and takes the
//             enables and the FIFOs with it,
//             then the transport's own init() and one block of sixteen frames
//             through its engines: exactly sixteen frames back, in order, none
//             of the four, no fault, inside the wire's time and a margin;
//   control   the same with the reset removed: the block disabled, the enables
//             left set and nothing held, then the bring-up by hand with the two
//             channels bound as init() binds them and no reset anywhere, and the
//             same block. With the block disabled the bound channel moves nothing:
//             a disable withdraws the request (4.2.5, "all request signals are
//             deasserted"). With the block enabled again the receive channel's
//             first items are what stood in the FIFO: 4 of a run of 16, the block's
//             last four frames still on their way. That is the request a reset at
//             init() withdraws: the PL011 keeps its FIFOs across a disable.
//
// Bounds: at 1 Mbaud a frame is 10 us, the four stale frames are out of the
// transmitter in 40 us and 60 are waited; the block of sixteen takes 160 us on
// the wire, and 2000 us is the budget, a wire's time twelve times over, which only
// a stalled channel spends. Four rounds of each, one line a round.
using U1 = Pl011<1>;
using InstrumentTxEngine = DmaTxEngine<2>;
using InstrumentRxEngine = DmaRxEngine<3>;

constexpr uint8_t stale_frames = 4;
constexpr uint8_t held_block = 16;

void hold_a_request() {
    (void)U1::reset();
    (void)U1::divisor(*uart_divisor(SysClock::pclk_hz, 1'000'000));
    (void)U1::line_control({}, true);
    (void)U1::loopback(true);
    U1::enable(true);
    InstrumentTxEngine::stop();
    InstrumentRxEngine::stop();
    U1::dma_requests(true, true);   // no channel bound: both requests stand
    for (uint8_t i = 0; i < stale_frames; ++i) {
        U1::regs().UARTDR = static_cast<uint32_t>(0xE0u + i);
    }
    brio::spin_us<Ruler>(60);
}

/// The contract: released with the enables left set, the gate closed, init().
/// True when the block moved exactly its frames.
bool reinit_exact() {
    uint8_t out[held_block];
    uint8_t in[held_block + 1u] = {};
    fill(out, held_block, 0x5151u);
    hold_a_request();
    U1::hold();
    uart1_isr = &Instrument::isr;
    const bool up = Instrument::init(clock, 1'000'000, {}, UartRx::loopback);
    const uint32_t t0 = Ruler::now();
    // Whole: 16 bytes into a 1024-byte ring, empty after init().
    (void)Instrument::write_bulk(std::span<const uint8_t>(out, held_block));
    uint32_t got = 0;
    while (got < held_block && Ruler::now() - t0 < 2000u) {
        (void)Instrument::harvest();
        got += Instrument::read_bulk(std::span<uint8_t>(in + got, held_block + 1u - got));
    }
    const uint32_t took = Ruler::now() - t0;
    brio::spin_us<Ruler>(100);   // ten frame times: a seventeenth would have landed by now
    (void)Instrument::harvest();
    got += Instrument::read_bulk(std::span<uint8_t>(in + got, held_block + 1u - got));
    const bool exact = up && got == held_block && same(out, in, held_block) && Instrument::dma_faults() == 0u;
    print(serial, "  the contract: ", got, " of ", held_block, " frames in ", took, " us, first ", hex(in[0]), " (sent ",
          hex(out[0]), "), faults ", Instrument::dma_faults(), exact ? ", exact" : ", NOT EXACT", crlf);
    Instrument::release();
    uart1_isr = nullptr;
    return exact;
}

/// The control: no gate and no reset. How many of the run's first items are
/// the frames that stood in the FIFO; `disabled_moved`, what the channel moved
/// with the block still disabled.
uint32_t disabled_moved = 0;
uint8_t reinit_without_reset() {
    uint8_t out[held_block];
    uint8_t in[held_block] = {};
    fill(out, held_block, 0x5151u);
    hold_a_request();
    U1::enable(false);   // the enables left set, the FIFOs kept, nothing held
    InstrumentRxEngine::arm(&U1::regs().UARTDR, Dreq::uart1_rx, true, DmaReport::errors);
    (void)InstrumentRxEngine::start(in, held_block);
    InstrumentTxEngine::arm(&U1::regs().UARTDR, Dreq::uart1_tx, false, DmaReport::errors);
    brio::spin_us<Ruler>(20);
    disabled_moved = held_block - DmaChannel<3>::count();
    U1::enable(true);
    (void)InstrumentTxEngine::start(out, held_block);
    // The bound of the letter's comment: 2000 us, the block's wire time
    // twelve times over. A channel still running then is a stall, and the
    // round does not count as the control's.
    const bool idle = brio::wait_until<Ruler>([] { return InstrumentRxEngine::idle(); }, 2000u);
    uint8_t stale = 0;
    while (stale < stale_frames && in[stale] == static_cast<uint8_t>(0xE0u + stale)) {
        ++stale;
    }
    const uint32_t moved = held_block - DmaChannel<3>::count();
    print(serial, "  the control: disabled, the receive channel moved ", disabled_moved, "; enabled, ", moved, " of ", held_block, ", its first ", hex(in[0]), " ",
          hex(in[1]), " ", hex(in[2]), " ", hex(in[3]), " (the stale frames are E0 E1 E2 E3, the block starts ",
          hex(out[0]), "): ", stale, " stale", idle ? "" : ", THE CHANNEL STALLED", crlf);
    (void)InstrumentTxEngine::complete();
    InstrumentTxEngine::stop();
    InstrumentRxEngine::stop();
    U1::dma_requests(false, false);
    U1::enable(false);
    U1::hold();
    return idle ? stale : 0u;
}

void tr_released_requester() {
    uint8_t contract = 0;
    uint8_t held = 0;
    uint8_t withdrawn = 0;
    for (uint8_t i = 0; i < 4u; ++i) {
        contract = static_cast<uint8_t>(contract + (reinit_exact() ? 1u : 0u));
        held = static_cast<uint8_t>(held + (reinit_without_reset() == stale_frames ? 1u : 0u));
        withdrawn = static_cast<uint8_t>(withdrawn + (disabled_moved == 0u ? 1u : 0u));
    }
    bench.verdict("THE RESET AT init(): UART1 released with both DMA enables set and frames standing, the gate closed, "
                  "initialized again - its block moves exactly its frames, none of the old ones, no stall, four of four",
                  contract == 4u);
    bench.verdict("THE CONTROL, no reset anywhere: the frames that stood are the channel's first four items, four of four "
                  "- the held request the reset withdraws",
                  held == 4u);
    bench.verdict("a disabled PL011 raises nothing: with the enables left set the bound channel moves nothing until the "
                  "block is enabled, four of four",
                  withdrawn == 4u);
}


void banner() {
    print(serial, crlf, "test_rp2040_dma - the RP2040 DMA (datasheet 2.5), this console on a transmit engine, "
          "clk=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() {
    if (uart0_owner == 0u) {
        (void)Serial::isr();
    } else if (uart0_owner == 1u) {
        (void)SinkHigh::isr();
    } else {
        (void)SinkNormal::isr();
    }
}
extern "C" void isr_uart1() {
    uart1_entries = uart1_entries + 1u;
    if (uart1_isr != nullptr) {
        (void)uart1_isr();
    }
}
extern "C" void isr_systick() { brio::Ticker::tick(); }
extern "C" void isr_dma_0() {
    dma0_irqs = dma0_irqs + 1u;
    if (C4::pending(0)) {
        C4::clear_pending(0);
        ch4_on_line0 = ch4_on_line0 + 1u;
    }
    if (brio::DmaChannel<0>::pending(0)) {
        serial_blocks = serial_blocks + 1u;   // counted before the transport clears it
    }
    if (uart0_owner == 0u) {
        (void)Serial::dma_isr();
    } else if (uart0_owner == 1u) {
        (void)SinkHigh::dma_isr();
    } else {
        (void)SinkNormal::dma_isr();
    }
    // UART1's channels have three transport types over them, one at a time:
    // the one that owns the instance now serves them.
    const IsrFn uart1_now = uart1_isr;
    if (uart1_now == &TxOnly::isr) {
        (void)TxOnly::dma_isr();
    } else if (uart1_now == &RxOnly::isr) {
        (void)RxOnly::dma_isr();
    } else {
        (void)Instrument::dma_isr();
    }
    if ((Beat::service() & Beat::flag_complete) != 0u) {
        (void)Beat::complete();
        beat_blocks = beat_blocks + 1u;
    }
}
extern "C" void isr_dma_1() {
    dma1_irqs = dma1_irqs + 1u;
    if (C4::pending(1)) {
        C4::clear_pending(1);
        ch4_on_line1 = ch4_on_line1 + 1u;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool dma_ok = brio::Dma::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::DmaLine<0>::enable();
    brio::DmaLine<1>::enable();
    brio::enable_interrupts();

    bench.letter('a', "the block as found, the refusals, a stalled channel aborted", ta_as_found);
    bench.letter('b', "memory to memory at three widths, and timed", tb_memory);
    bench.letter('c', "the two lines, IRQ_QUIET, the null trigger", tc_lines);
    bench.letter('d', "chaining", td_chain);
    bench.letter('e', "address wrapping", te_ring);
    bench.letter('f', "a pacing timer", tf_pacing);
    bench.letter('g', "the sniffer: sum, CRC-16, CRC-32", tg_sniffer);
    bench.letter('h', "a bus error", th_bus_error);
    bench.letter('i', "the instrument's two engines on the loop-back", ti_instrument);
    bench.letter('j', "this console's transmit engine under a burst", tj_console_engine);
    bench.letter('k', "diagnostic: the transmit engine alone", tk_tx_only, false);
    bench.letter('l', "diagnostic: the receive engine alone", tl_rx_only, false);
    bench.letter('m', "the copy engine, and the beat per block", tm_engines);
    bench.letter('t', "tx_idle() on the pad under the transmit engine", tt_tx_idle_engine);
    bench.letter('v', "K breaks in N slots: the interrupt receiver and the engine", tv_breaks);
    bench.letter('o', "the overrun a stalled receive engine leaves: no storm", to_stalled_overrun);
    bench.letter('r', "a released requester: the same owner initialized again", tr_released_requester);
    bench.letter('p', "HOST: the console's ring beside copies at each level (brio stress)",
                 tp_ring_beside_copies, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED",
                    " timer=", timer_ok ? "1us" : "FAILED", " dma=", dma_ok ? "released" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", brio::crlf);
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
