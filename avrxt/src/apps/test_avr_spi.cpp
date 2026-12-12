// test_avr_spi - the SPI test SUITE for the AVR DA/DB/EA target.
//
// SINGLE BOARD (a..j, t, C, D, K and x, `z`): route handling and teardown (including
// the pinless NONE route and the two refusals the package and the errata
// impose), an ELECTRICAL measurement of all seven bit rates (the SPI's
// own SCK event through a TCB frequency meter), the data path with the
// MISO pin driven by this board's own PORT, the four transfer modes'
// idle levels, the write-collision flag and its documented clear
// sequence, the buffer mode's four flags and their clear disciplines,
// the host demotion an SS pin can force, the two ISR bodies, the clock
// commit with an SCK ceiling, the transfer engine (SpiHost) - its polled
// requests, and its refusal of an asynchronous one (no DMA on these
// parts: spi_rejected, nothing on the wire) -, and the read the silicon
// does not take - its own sweep and the sweep of the repair read a cure
// by RXCIF would make, then the engine through it under a handler that
// holds the core at every phase (TCB2), and the engine's init() and
// recover() emptying the FIFO it leaves; and (C) an SCK ceiling the board
// rate cannot honour - a clock round it refuses, a released engine vetoing
// nothing while the bare resource is the host, then the clamp at the
// slowest division after a commit no prepare() preceded, SCK measured; and
// (D) the client's CLK_PER/6 readback, from init() under the static clock
// and through a clock round; and (K) the engine's refusal of an
// asynchronous request through the arbiter, in a kernel turned by hand.
//
// THE RATE ON THE WIRE, which a board answering itself cannot tell by
// its data: a frame inside a polled block of the engine timed on the
// ruler (TCB3 + TCB2 cascaded at CLK_PER) by the difference of a 2048-
// and a 256-frame block, against eight SCK periods at the division asked
// plus the block's two-cycle gap, +-1 % - b at all seven divisions
// (and the gap printed and judged the same at every one), d in all four
// modes at CLK_PER/64, i under the 1.5 MHz ceiling at 24, 12 and 24 MHz
// again, j under the 400 kHz ceiling. The divisions letters c, e, f, g, h
// and t set are b's, on the same generator.
//
// TWO BOARDS (k..s, u and v, `y`): the same four pins with a second board
// running `spi_peer` as a real client, driven IN BAND over the bus
// under test
// (src/apps/spi_link.hpp) - the client matrix (four transfer modes, both
// bit orders, all three buffering regimes), the rates against the
// client's CLK_PER/6 ceiling and above it, deliberate CPOL/CPHA/DORD
// mismatches, the select wire raised mid-byte, a client that never
// drains, a REAL host demotion driven by the other board, the USART's
// own Host SPI mode against this peripheral, a clock commit under
// two-board traffic, and (u) the client's answers BACK TO BACK - one
// engine request per exchange, beside a gapped control, from 1.5 to
// 12 MHz with this board's own source switched to 16 and 20 MHz for the
// rungs between the crystal's divisions; judged against a SAM C21 peer
// to 8 MHz (its document's boundary) and printed otherwise - and (v)
// THIS board as the CLIENT of the peer's host_burst, its runs in both
// modes and their rare ends staged: a burst shorter than the run, a run
// nobody selects and one whose select is held with no clock, a handler
// timed into the run (TCA1, started by the select's fall) - and (w) the
// peer's burst as a pin edge out of STANDBY: PE2, a fully asynchronous
// pin, on either edge, against PE3, a partially asynchronous one, on both
// edges only.
//
// THE PEER IS AN AVR128DB48 OR A SAM C21, and the half asks which
// (ident's version, its high byte: spi_link.hpp). Some of its verdicts
// are facts about an AVR CLIENT - the alignment of its three buffering
// regimes (l), its CLK_PER/6 ceiling (m), what it keeps undrained and
// its write collision (p) - and against a SAM C21 those are PRINTED,
// what is portable judged: l MEASURES which alignment arrived, m judges
// the rates up to CLK_PER/8, p judges that the reports came and the
// bursts were received. r is SKIPPED there: Host SPI frames no select,
// and only the avrxt peer's client selects itself. The AVR client's
// facts are judged in test_samc_spi h, where the AVR is the peer. k, n,
// o, q and s are the same against either.
//
// Reference test of avrxt/spi.hpp (docs/avrxt/spi.md): keep it passing.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console on
// USART2 ALT1 (PF4/PF5) at 460800 - USART2 is never reconfigured here.
//
// Wires: NONE of its own. Everything runs on SPI0 ALT1 (MOSI PE0, MISO
// PE1, SCK PE2, SS PE3), which is also the board-to-board link (each
// PEn to the same PEn on an AVR peer, n = 0..3, straight across; on a
// SAM C21 peer PE0 to PA16, PE1 to PA18, PE2 to PA19, PE3 to PA17). In the
// SINGLE-board half
// the board answers itself: MISO and SS are driven by its own PORT while
// the SPI reads them (and the SS pin's INVEN fakes the external driver
// that would demote the host), and MOSI is observed through a pin event
// and an edge counter. That half needs the other board to keep off all
// four wires, and `spi_peer` does: it is a DARK listener that drives
// MISO only for one answer window, after a frame that checked out. So
// both halves run with the peer attached: `z` behaves the same with the
// far board inert (`family_probe`) and with `spi_peer` on it.
// SPI0's DEFAULT route (PA4-PA7) is NEVER used here: on this bench
// those pins are cabled to a 3.3 V display module and an MCP3550, while
// the boards run at 5 V. SPI1 is exercised on route NONE only - its pin
// positions (PC0-PC3 / PC4-PC7) are the traffic LEDs of this bench.
//
// Commands: ? for the menu, z = the single-board half, y = the two-board
// half.
//
// THE AVR EA (DS40002443A ch. 26, the DB's SPI word for word; SPI0 alone,
// its route field three bits wide, 17.3.5): the same four pins, PE0..PE3
// on SPI0 ALT1 - the AVR64EA48 board's PC4..PC7 are jumpered onto them and
// stay inputs. Letter a reads NONE back as code 7 and takes ALT4 and ALT5
// as a client (MISO alone: a host's SCK would drive PD6, the board's analog
// net, and PC2, the I2C bus), and drives a pinless host with SSD cleared
// by hand; letter r's Host SPI is USART1 on ALT1 (PC4..PC6, the same
// nets); letter u's ladder is the 20 MHz crystal's four divisions (OSCHF
// runs at the fuse's rate alone); letter w's PE3 is fully asynchronous,
// as every EA pin is.

// Its groups (the line below; docs/avrxt/README.md, "The group axis")
// are the images a board type of the split tier builds it as, held to
// the ATmega4809's 48 KB: the single-board letters but t in one, t with
// k..p in the second, q..w in the third. The 128 KB DA and DB build one
// image.
//
// build: boards = db48,db64,da48,ea48
// build: groups = abcdefghijCDK,tklmnopx,qrsuvw
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/ccl.hpp"
#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/rtc.hpp"
#include "avrxt/sleep.hpp"
#include "avrxt/spi.hpp"
#include "avrxt/tca.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "kernel/active_object.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

#include "spi_link.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;

/// The clock in MHz - every tick count below derives from it - and
/// whether it is the DA/DB boards' 24 MHz (the AVR EA board runs 20).
constexpr unsigned mhz = SysClock::hz / 1'000'000u;
constexpr bool at24 = SysClock::hz == 24'000'000u;
static_assert(at24 || SysClock::hz == 20'000'000u, "the strings below name 24 or 20 MHz");

using S0 = Spi<0>;
#if defined(SPI1)   // the AVR EA carries SPI0 alone
using S1 = Spi<1>;
#endif

using Mosi = Pin<'E', 0>;
using Miso = Pin<'E', 1>;
using Sck = Pin<'E', 2>;
using Ss = Pin<'E', 3>;

// The SCK meter: the SPI's own SCK event (a level generator, legal on
// every channel) into a TCB measuring the period between rising edges.
using ChSck = EventChannel<0>;
using T0 = Tcb<0>;
using SckMeter = FrequencyMeter<T0>;
// The MOSI edge counter: a PORTE pin event (channels 4-5) counted by a
// second TCB.
using ChMosi = EventChannel<4>;
using T1 = Tcb<1>;
using MosiCount = PulseCounter<T1>;
// The same TCB counting the SCK event instead: letter j's witness that a
// refused request clocks nothing.
using SckCount = PulseCounter<T1>;
/// Letter x's falling edges: SCK's event inverted by CCL LUT0, onto a
/// channel of its own.
using ChFall = EventChannel<5>;

// THE RULER of the wire-time verdicts (docs/design/benchmark.md, the
// family's row): TCB3 and TCB2 cascaded into one 32-bit count of CLK_PER
// cycles, the carry on event channel 2 and the snapshot on channel 3.
// TCB2 is also letter t's one-shot, which configures it afresh; the ruler
// runs only inside frame_mc() below.
using RulerLo = Tcb<3>;
using RulerHi = Tcb<2>;
using Ruler = CascadedCounter<RulerLo, RulerHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<3>;

// The transfer engine and the arbiter that rides it (util/spi_bus.hpp).
using Host = SpiHost<0, SpiRoute::alt1>;
using Bus = SpiBus<Host, AvrPlatform>;
static_assert(ActiveObject<Bus>,
              "the SpiBus/BusMaster stratum must still fit over this engine");
/// The client on the same pins (letters D and v): this board answering a
/// host, the engine released first.
using Client = SpiClient<0, SpiRoute::alt1>;

/// The clock letters i, C, D and s switch, by a round. The engine and the
/// client share SPI0 and never run at once: the engine tells a client's
/// configuration from its own by CTRLA and CTRLB (SpiHost::prepare()), and
/// the client keeps a figure alone, always ready.
using DynClock = DynamicClock<SysClock, Serial, Host, SckMeter, Client>;

/// The bound of a clock round's wait (this suite runs no kernel tick): the
/// cascade, started at boot and counting CLK_PER, its rate taken as the
/// boot rate's - after a switch down the bound lasts longer in wall time,
/// which a time-out may.
struct RoundRuler {
    static uint32_t now() { return Ruler::read(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
using DynClockRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, DynClock>, RoundRuler>;   // its one switch: a clock round

// ---- ISR state ---------------------------------------------------------------

volatile uint16_t captures = 0;
volatile uint16_t min_ticks = 0xFFFF;
volatile uint16_t last_ticks = 0;

volatile bool buffer_isr = false;       // which INTFLAGS layout the ISR must use
volatile uint16_t isr_count = 0;
volatile uint8_t isr_flags = 0;
volatile uint8_t isr_data = 0;
volatile uint8_t isr_bytes[12];
volatile uint8_t isr_flag_log[12];
volatile uint8_t isr_idx = 0;

/// z runs the single-board letters, y the two-board ones.
/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("klmnopqrsuvw", 'y');
/// Every key register_tests() registers: the table is sized from it where
/// the image carries the whole suite (a group's own count where it carries
/// one group), and every registration names its key through key<>(), which
/// fails the build for a key missing here - so the table cannot be too
/// small for the suite.
constexpr char suite_keys[] = "abcdefghijCDKtx" "klmnopqrsuvw";
constexpr bool suite_lists(char k) {
    for (const char c : suite_keys) {
        if (c == k) {
            return true;
        }
    }
    return false;
}
template <char K>
constexpr char key() {
    static_assert(suite_lists(K), "test_avr_spi: a registered key missing from suite_keys");
    return K;
}
constexpr uint8_t letters_max = brio::test_letters == nullptr ? static_cast<uint8_t>(sizeof suite_keys - 1u)
                                                              : brio::test_letters_default_max();
TwoKeyTestBench<Serial, second_key, letters_max> bench;
/// The wire the peer proof and every letter's own check name.
constexpr char peer_wire[] = "the SPI link (spi_peer's ping)";

// ---- the held core: a handler timed into a run --------------------------------
//
// TCA1 is the one-shot that lands a handler INSIDE a run of this board's
// client (letter v): the select's falling edge (PE3's own pin interrupt,
// ISC falling - the pad's input stage works under the SPI's override)
// starts it, and its overflow enters the handler, which holds the core
// for `hold_spin` four-cycle turns and then, by `hold_shape`, returns at
// once, or lets `hold_skip` whole transfers pass on the SCK pad and
// returns inside the next one (a write then meets a transfer) or in the
// gap after it (a write then meets none). Every wait on the pad is
// bounded; a wait that ran out counts in `hold_lost`. Mode 0 throughout:
// SCK idles low.

using Hold = Tca<1>;

enum class HoldShape : uint8_t { off, plain, into_transfer, into_gap };
volatile HoldShape hold_shape = HoldShape::off;
volatile uint16_t hold_offset = 0;    ///< TCA1 ticks at CLK_PER from the select's fall
volatile uint16_t hold_spin = 0;      ///< the handler's length, four-cycle turns
volatile uint8_t hold_skip = 0;       ///< whole transfers let pass after the spin
volatile uint8_t hold_fired = 0;
volatile uint8_t hold_lost = 0;

/// The handler's own pad waits, bounded by one shared budget: SCK at
/// `high`, or SCK low for 16 reads in a row (at seven cycles a read 4.7 us
/// at 24 MHz, 5.6 at 20 - over three times a half period at 375 kHz, at
/// most a quarter of the host's 20 us gap: a gap between characters and
/// never a low phase inside one).
[[gnu::always_inline]] inline bool sck_level(bool high, uint16_t& budget) {
    while (Sck::read() != high) {
        if (--budget == 0) return false;
    }
    return true;
}
[[gnu::always_inline]] inline bool sck_gap(uint16_t& budget) {
    uint8_t low = 0;
    while (low < 16u) {
        low = Sck::read() ? 0u : static_cast<uint8_t>(low + 1u);
        if (--budget == 0) return false;
    }
    return true;
}

/// Arm the hold for the next select edge (or disarm it: HoldShape::off).
void hold_arm(HoldShape shape, uint16_t offset_us, uint16_t spin_us, uint8_t skip) {
    Hold::enable_ovf_interrupt(false);
    Hold::disable();
    hold_shape = shape;
    hold_offset = static_cast<uint16_t>(offset_us * mhz);   // TCA1 at CLK_PER
    // SBIW and a taken BRNE: four cycles a turn, mhz / 4 turns a microsecond.
    hold_spin = static_cast<uint16_t>(spin_us * mhz / 4u);
    hold_skip = skip;
    hold_fired = 0;
    hold_lost = 0;
    Ss::sense(PinSense::none);
    Ss::clear_flag();
    if (shape != HoldShape::off) Ss::sense(PinSense::falling);
}

void verdict(const char* name, bool ok) { bench.verdict(name, ok); }
void verdict(const char* a, const char* b, bool ok) { bench.verdict(a, b, ok); }

// ---- waits -------------------------------------------------------------------
// A time-out here is a time on the delay verb, not on the kernel tick or a
// TCB ruler (util/test_wait.hpp's verbs need one or the other): the tick
// is not started in this suite, because the RTC's PIT it lives on is
// letter w's standby backstop and its handler would land inside the
// spans of b, i, j and u and the cycle-exact sweeps of t; and the TCB
// ruler runs only around a timed run - TCB2 is letter t's one-shot as
// well. So a wait polls its condition between turns of delay_us(clock,
// 1): each turn at least a microsecond at the board clock's rate (two at
// the half clock letters i and s switch to), the budget a floor on the
// wait's length, the condition seen at most a turn late. It masks
// nothing, so it also runs where a letter has masked interrupts.

/// Wait until done() holds or `budget_us` turns of at least a microsecond
/// have passed; true when it held (asked once more after the budget).
template <typename F>
[[nodiscard]] bool wait_us(F done, uint32_t budget_us) {
    for (uint32_t us = 0; us < budget_us; ++us) {
        if (done()) return true;
        delay_us(clock, 1);
    }
    return done();
}

/// Every queued console byte off the wire (a 256-byte ring at 460800 is
/// 6 ms; a fifth of a second): false on a wedged console.
bool console_drain() {
    return wait_us([] { return Serial::tx_idle(); }, 200'000u);
}

/// A switch of the dynamic clock from a letter: the console - one of the
/// clock's users, kept busy by the letter's own prints - drained first,
/// then the switch once, its answer judged (docs/design/clock.md: a user
/// with a byte in flight answers busy and nothing moves).
bool switched(uint32_t hz) {
    (void)console_drain();
    return DynClockRounds::set(hz) == brio::RateChange::done;
}
bool near(int32_t a, int32_t b, int32_t tol) {
    const int32_t d = a > b ? a - b : b - a;
    return d <= tol;
}

/// Everything back to a known quiet state: both instances released
/// (pins handed to PORT), the meters and their channels off, PE1/PE3
/// back to plain inputs, the SPI vector back to the counting body.
void quiesce() {
    S0::release();
#if defined(SPI1)
    S1::release();
#endif
    T0::enable_capt_interrupt(false);
    T0::disable();
    T1::disable();
    ChSck::off();
    ChMosi::off();
    Miso::input();
    Miso::clear();
    Ss::input();
    Ss::set();
    Ss::pull(PinPull::none);
    Ss::invert(false);
    hold_arm(HoldShape::off, 0, 0, 0);
    buffer_isr = false;
    isr_count = 0;
    captures = 0;
    min_ticks = 0xFFFF;
}

/// SPI0 as a host on ALT1, with the knobs this suite varies.
bool host(SpiClock c, SpiMode m = SpiMode::mode0, bool buffered = false, bool ssd = true) {
    return S0::init({.route = SpiRoute::alt1,
                     .role = SpiRole::host,
                     .mode = m,
                     .clock = c,
                     .client_select_disable = ssd,
                     .buffer_mode = buffered});
}

/// Drive the MISO pin from this board's own PORT: what the SPI shifts
/// in is then a level this suite chose. The peripheral only READS the
/// pin in host mode (28.2.2) - but the direction OVERRIDE that makes
/// MISO an input is latched when the SPI is ENABLED: a PORT.DIRSET
/// while it is running has no effect on the pad (measured). So the level
/// is set with the instance briefly disabled, and it sticks.
void miso_level(bool high) {
    const bool was_enabled = S0::enabled();
    S0::enable(false);
    if (high) Miso::set(); else Miso::clear();
    Miso::output();
    if (was_enabled) S0::enable(true);
}

/// One polled host byte at the resource level, bounded.
std::optional<uint8_t> xfer(uint8_t out) { return S0::transfer(out, 200'000u); }

/// The receiver emptied and its write-one flags cleared after a run that
/// read nothing.
void raw_flush() {
    for (uint8_t k = 0; k < 4; ++k) (void)S0::read();
    S0::clear_txc();
    S0::clear_overflow();
}

// ---- the rate on the wire ------------------------------------------------------
// A single board answers itself here, so nothing in the single-board half
// can tell a wrong division by the data: a clock eight times too slow
// carries the same bytes. Every letter that sets a rate therefore also
// times A FRAME INSIDE A BLOCK on the ruler - the engine's polled path
// with neither buffer named (it clocks 0xFF out and drops what comes
// in), a block of 2048 frames less one of 256, the best of three each, so
// the request's fixed cost cancels - and judges it against eight SCK
// periods at the division ASKED (named here, not read from the driver's
// table) plus the block's inter-frame gap: buffer mode puts two CLK_PER
// cycles between frames that leave back to back (docs/avrxt/spi.md, the
// engine's cost: the data sheet's own buffer-mode sequence measures the
// same), and letter b prints the gap it measures at every division.
// The division is exact (no rounding, the ruler on the same crystal) and
// the reading truncates to a thousandth: 999..1001 when the gap is the
// two cycles; the window is +-1 %, which a wrong division - a factor of
// two - cannot enter.

constexpr uint32_t block_gap = 2;     ///< CLK_PER cycles between two frames of a block

/// One frame inside a polled block of the engine, in thousandths of a
/// CLK_PER cycle; 0 when a block did not complete, or the console did not
/// drain before it. The engine must be initialised; the ruler is set up
/// and put away here.
/// No interrupt inside a run: the console's transmit vector, some hundred
/// cycles an entry while a printed line drains, outlasts the three cycles
/// a frame leaves the engine's loop at CLK_PER/2 (measured: 19.2 to 20.6
/// cycles a frame with the line before still draining, 18.0 without), and
/// the SCK meter's capture vector would enter on every SCK period - off
/// for the run, a caller that meters again turns it back on. False, with
/// a failed verdict, when the console did not drain: the window is then
/// not opened.
bool quiet() {
    T0::enable_capt_interrupt(false);
    if (console_drain()) return true;
    verdict("the console drained before the timed window", false);
    return false;
}

uint32_t frame_mc(SpiClock c, SpiMode m = SpiMode::mode0) {
    if (!quiet()) return 0;
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Ruler::reset();
    auto best = [&](uint16_t n) {
        uint32_t least = 0xFFFFFFFFu;
        for (uint8_t k = 0; k < 3u; ++k) {
            const uint32_t t0 = Ruler::read();
            const bool ok = Host::start({{}, {}, {}, 0, {}, {}, n, {}, c, m, SpiEngine::polled, 0});
            const uint32_t took = Ruler::read() - t0;
            if (ok && took < least) least = took;
        }
        return least;
    };
    const uint32_t big = best(2048);
    const uint32_t small = best(256);
    RulerLo::disable();
    RulerHi::disable();
    ChCarry::off();
    ChSnap::off();
    if (big == 0xFFFFFFFFu || small == 0xFFFFFFFFu || big <= small) return 0;
    return static_cast<uint32_t>((static_cast<uint64_t>(big - small) * 1000u) / 1792u);
}

/// The same frame through the data sheet's own buffer-mode sequence
/// (28.3.2.1.2) as a bare loop: DREIF waited for, DATA written, nothing
/// read - the receive FIFO's overflow is the receiver's and this host's
/// clock does not wait for it. The instance must be a buffered host at
/// `c`. It shows what the silicon does at a division where the engine's
/// loop is the limit.
/// One run of the bare sequence, everything it calls inlined (flatten):
/// a poll of DREIF is the flag's load, a test and a branch, five cycles.
/// Its polls are the one unbounded wait of the suite, on purpose: a frame
/// at CLK_PER/2 is 18 cycles, and any bound read in the poll - a turn of
/// the delay verb, a ruler read - is longer than the slack it leaves,
/// which is what the run measures. The caller enters it only with the
/// instance an enabled buffered host whose select is ignored (SSD set),
/// where DREIF rises every frame by 28.3.2.1.2 and TXCIF at the last.
[[gnu::flatten]] uint32_t bare_run(uint16_t n) {
    const uint32_t t0 = Ruler::read();
    for (uint16_t i = 1; i < n; ++i) {
        while (!S0::dre_flag()) {
        }
        S0::write(0xFF);
    }
    while (!S0::dre_flag()) {
    }
    cli();
    S0::write(0xFF);
    S0::clear_txc();
    sei();
    while (!S0::txc_flag()) {
    }
    return Ruler::read() - t0;
}

uint32_t bare_frame_mc() {
    // bare_run()'s premise, checked: nothing else ends its polls.
    if (!S0::enabled() || !S0::is_host() || !S0::buffer_mode() || !S0::client_select_disabled()) {
        return 0;
    }
    if (!quiet()) return 0;
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Ruler::reset();
    auto best = [&](uint16_t n) {
        uint32_t least = 0xFFFFFFFFu;
        for (uint8_t k = 0; k < 3u; ++k) {
            const uint32_t took = bare_run(n);
            least = took < least ? took : least;
            raw_flush();
        }
        return least;
    };
    const uint32_t big = best(2048);
    const uint32_t small = best(256);
    RulerLo::disable();
    RulerHi::disable();
    ChCarry::off();
    ChSnap::off();
    if (big <= small) return 0;
    return static_cast<uint32_t>((static_cast<uint64_t>(big - small) * 1000u) / 1792u);
}

/// That frame in thousandths of its wire time: eight periods of SCK at
/// CLK_PER / `division` plus the block's gap.
uint32_t frame_permille(uint32_t mc, uint32_t division) {
    return static_cast<uint32_t>(static_cast<uint64_t>(mc) / (8u * division + block_gap));
}

bool wire_ok(uint32_t pm) { return pm >= 990u && pm <= 1010u; }

/// Thousandths of a cycle as "c.ddd", a sign in front when negative.
void print_milli(int32_t m) {
    if (m < 0) {
        print(serial, "-");
        m = -m;
    }
    const uint32_t f = static_cast<uint32_t>(m) % 1000u;
    print(serial, static_cast<uint32_t>(m) / 1000u, ".", f < 100u ? "0" : "", f < 10u ? "0" : "", f);
}

/// The gap a frame shows beyond its eight SCK periods, in thousandths of
/// a cycle.
int32_t gap_mc(uint32_t mc, uint32_t division) {
    return static_cast<int32_t>(mc) - static_cast<int32_t>(8000u * division);
}

/// The reading printed and judged.
void frame_verdict(const char* what, uint32_t division, uint32_t mc) {
    const uint32_t pm = frame_permille(mc, division);
    print(serial, "  ", what, ": a frame inside a block ");
    print_milli(static_cast<int32_t>(mc));
    print(serial, " CLK_PER, eight SCK at CLK_PER/", division, " and a gap of ");
    print_milli(gap_mc(mc, division));
    print(serial, " -> ", pm, " thousandths of its wire time", crlf);
    verdict("SCK runs at the division asked: a frame inside a block, +-1 % - ", what,
            wire_ok(pm));
}

// ---- a: routes, pins and the refusals ----------------------------------------

/// The instances and routes this part has beyond SPI0's ALT1 and NONE.
/// The AVR DA/DB: SPI1 pinless, and the two ALT2 refusals. The AVR EA
/// (DS40002443A 17.3.5): SPI0 alone, its field three bits wide with NONE
/// at 7 and code 2 reserved (no ALT2 name), ALT4 (PD4..PD7) and ALT5
/// (PC0..PC3) taken as a CLIENT - which drives MISO alone, PD5 / PC1:
/// as a host ALT4's SCK would drive PD6, this board's analog net, and
/// ALT5's PC2, the I2C bus - each read back and released; ALT3 (PA0/PA1:
/// this board's quartz) and ALT6 (SS on PF7, the UPDI pin) refused by
/// name at compile time (family fixture negatives). And a pinless host
/// with SSD cleared - which init refuses - made by hand, to see what
/// NONE's internal select reads.
#if !defined(SPI1)
template <typename R = SpiRoute>
void ea_route_legs() {
    if constexpr (requires { R::alt4; R::alt5; }) {
        // The field as the register holds it (a 2-bit mask on the DA/DB).
        const auto code = [] { return static_cast<uint8_t>(PORTMUX.SPIROUTEA & PORTMUX_SPI0_gm); };
        verdict("NONE is code 7 in PORTMUX.SPIROUTEA after a release (DS40002443A 17.3.5)",
                code() == 0x07u);
        verdict("SPI0 ALT4 client init (MOSI PD4, MISO PD5, SCK PD6, SS PD7)",
                S0::init({.route = R::alt4, .role = SpiRole::client}));
        verdict("ALT4 reads back, code 4", S0::routed() == R::alt4 && code() == 0x04u);
        verdict("the ALT4 client drives MISO PD5 alone",
                Pin<'D', 5>::is_output() && !Pin<'D', 4>::is_output() &&
                    !Pin<'D', 6>::is_output() && !Pin<'D', 7>::is_output());
        S0::release();
        verdict("release hands PD5 back and routes to NONE",
                !Pin<'D', 5>::is_output() && S0::routed() == SpiRoute::none);
        verdict("SPI0 ALT5 client init (MOSI PC0, MISO PC1, SCK PC2, SS PC3)",
                S0::init({.route = R::alt5, .role = SpiRole::client}));
        verdict("ALT5 reads back, code 5", S0::routed() == R::alt5 && code() == 0x05u);
        verdict("the ALT5 client drives MISO PC1 alone",
                Pin<'C', 1>::is_output() && !Pin<'C', 0>::is_output() &&
                    !Pin<'C', 2>::is_output() && !Pin<'C', 3>::is_output());
        S0::release();
        verdict("release hands PC1 back and routes to NONE",
                !Pin<'C', 1>::is_output() && S0::routed() == SpiRoute::none);
        // A pinless host whose SSD is cleared after init (init refuses
        // it): what NONE's internal select reads, which no data-sheet
        // text states - printed.
        verdict("pinless host init (SSD set)", S0::init({.route = SpiRoute::none}));
        S0::client_select_disable(false);
        const auto got = S0::transfer(0xA5);
        const bool still_host = S0::is_host();
        print(serial, "  pinless host, SSD cleared by hand: transfer ", got ? "completed" : "did not",
              ", MASTER ", still_host ? "kept" : "CLEARED (demoted)", crlf);
        // Printed above, not judged: no data-sheet text states it, and brio
        // depends on neither answer (init() refuses that configuration).
        S0::release();
    }
}
#endif

#if defined(SPI1)
/// Letter a's byte on an ALT2 route (its comment there).
struct Alt2Byte { bool up; uint16_t edges; std::optional<uint8_t> back; };
template <typename S, typename SckPad, typename MisoPad, typename Ch>
Alt2Byte alt2_byte() {
    Alt2Byte r{S::init({.route = SpiRoute::alt2, .clock = SpiClock::div128}), 0, {}};
    MisoPad::configure({.pull = PinPull::up});
    Ch::source(EvPin<SckPad>{});
    SckCount::init(Ch{});
    SckCount::reset();
    r.back = S::transfer(0xA5);
    r.edges = SckCount::count();
    T1::disable();
    Ch::off();
    S::release();
    MisoPad::configure({});
    return r;
}
#endif

void ta_routes() {
    print(serial, "a routes: PORTMUX, pin claim and teardown, the package and errata "
                  "refusals", crlf);
    quiesce();

    verdict("SPI0 ALT1 host init", host(SpiClock::div16));
    verdict("PORTMUX reads ALT1", S0::routed() == SpiRoute::alt1);
    verdict("route() remembers it", S0::route() == SpiRoute::alt1);
    verdict("MOSI PE0 driven by the SPI", Mosi::is_output());
    verdict("SCK PE2 driven by the SPI", Sck::is_output());
    verdict("MISO PE1 left an input", !Miso::is_output());
    verdict("SS PE3 untouched (SSD set)", !Ss::is_output());
    verdict("the instance is enabled and a host", S0::enabled() && S0::is_host());

    S0::release();
    verdict("release routes back to NONE", S0::routed() == SpiRoute::none);
    verdict("release hands MOSI back", !Mosi::is_output());
    verdict("release hands SCK back", !Sck::is_output());
    verdict("release disables the instance", !S0::enabled());

    // The pinless route: an instance with no pins still runs.
    verdict("SPI0 pinless host init", S0::init({.route = SpiRoute::none}));
    verdict("no pin claimed on the pinless route", !Mosi::is_output() && !Sck::is_output());
    S0::release();
#if defined(SPI1)
    verdict("SPI1 pinless host init", S1::init({.route = SpiRoute::none}));
    verdict("SPI1 PORTMUX reads NONE", S1::routed() == SpiRoute::none);
    S1::release();

    // What must be refused at run time (the compile-time twins live in
    // test/family_avrxt/neg/).
    // ALT2 is the package's (spi.hpp's route table): SPI0's PG4..PG7 and
    // SPI1's PB4..PB7 are both bonded on 64 pins alone, and SPI1's 48-pin
    // listing is non-functional (DB errata 2.11.1). On 64 pins each host
    // claims its pads - ones no board file gives a job - and hands them
    // back at once; a refused init claims nothing.
    constexpr bool alt2 = package_pins >= 64;
    const bool s1_alt2 = S1::init({.route = SpiRoute::alt2});
    if constexpr (alt2) S1::release();
    verdict(alt2 ? "SPI1 ALT2 accepted on a 64-pin part (PB4..PB7)"
                 : "SPI1 ALT2 refused on a 48-pin part (DB errata 2.11.1)",
            s1_alt2 == alt2);
    const bool s0_alt2 = S0::init({.route = SpiRoute::alt2});
    if constexpr (alt2) S0::release();
    verdict(alt2 ? "SPI0 ALT2 accepted on a 64-pin part (PG4..PG7)" : "SPI0 ALT2 refused (PORTG is 64-pin)",
            s0_alt2 == alt2);
    if constexpr (alt2) {
        // A byte on each ALT2 route, no wire: the host at CLK_PER/128 sends
        // 0xA5, its SCK pad's own event counts the clock's rising edges on
        // TCB1 (eight a byte), and the MISO pad, pulled up and driven by
        // nothing, is what the byte reads back - 0xFF on the route's own
        // pad. The pull-up is taken back after.
        const Alt2Byte b1 = alt2_byte<S1, Pin<'B', 6>, Pin<'B', 5>, EventChannel<1>>();
        const Alt2Byte b0 = alt2_byte<S0, Pin<'G', 6>, Pin<'G', 5>, EventChannel<6>>();
        print(serial, "  a byte on SPI1 ALT2: ", b1.edges, " SCK edges on PB6, read ",
              b1.back ? *b1.back : 0u, b1.back ? "" : " (none)", "; on SPI0 ALT2: ", b0.edges,
              " SCK edges on PG6, read ", b0.back ? *b0.back : 0u, b0.back ? "" : " (none)", crlf);
        verdict("SPI1 ALT2 clocks a byte on PB6 and samples PB5 (8 edges, 0xFF from the pull-up)",
                b1.up && b1.edges == 8u && b1.back && *b1.back == 0xFFu);
        verdict("SPI0 ALT2 clocks a byte on PG6 and samples PG5 (8 edges, 0xFF from the pull-up)",
                b0.up && b0.edges == 8u && b0.back && *b0.back == 0xFFu);
    }
#else
    ea_route_legs();

    // What must be refused at run time (the compile-time twins live in
    // test/family_avrxt/neg/).
#endif
    verdict("a pinless host watching SS refused (DA errata 2.10.1)",
            !S0::init({.route = SpiRoute::none, .client_select_disable = false}));
    verdict("a pinless client refused", !S0::init({.route = SpiRoute::none,
                                                   .role = SpiRole::client}));
    verdict("BUFWR without BUFEN refused", !S0::init({.route = SpiRoute::alt1,
                                                      .role = SpiRole::client,
                                                      .buffer_wait = true}));

    // The client's pin picture is the mirror image of the host's.
    verdict("SPI0 ALT1 client init", S0::init({.route = SpiRoute::alt1,
                                               .role = SpiRole::client}));
    verdict("a client drives MISO only",
            Miso::is_output() && !Mosi::is_output() && !Sck::is_output() && !Ss::is_output());
    verdict("a client is not a host", !S0::is_host() && S0::role() == SpiRole::client);
    S0::release();
    verdict("release hands MISO back", !Miso::is_output());

    // A host that watches its SS pin takes it as an input WITH the
    // pull-up: a floating SS would demote it at random.
    verdict("SPI0 ALT1 host with SSD = 0", host(SpiClock::div16, SpiMode::mode0, false, false));
    verdict("SS PE3 an input", !Ss::is_output());
    verdict("SS PE3 pulled up", (pinctrl_of('E', 3) & PORT_PULLUPEN_bm) != 0);
    S0::release();
    verdict("release clears the pull-up it turned on",
            (pinctrl_of('E', 3) & PORT_PULLUPEN_bm) == 0);
    quiesce();
}

// ---- b: the seven bit rates, measured ----------------------------------------

int32_t gaps[7];
uint8_t gap_n = 0;

void measure_rate(SpiClock c, uint32_t division) {
    if (!host(c)) { verdict("host init", false); return; }
    miso_level(true);
    SckMeter::init(clock, ChSck{}, TcbClock::div1);
    cli();
    captures = 0;
    min_ticks = 0xFFFF;
    sei();
    // A stream of bytes: the meter sees one period per SCK cycle, plus
    // the long gap between bytes - so the MINIMUM period is the rate
    // (the first two captures are dropped: arming a capture input reads
    // a spurious edge - a measured property of the TCB).
    for (uint8_t i = 0; i < 64; ++i) {
        (void)xfer(0xAA);
    }
    T0::enable_capt_interrupt(false);
    const uint16_t m = min_ticks;
    const uint16_t got = captures;
    const uint32_t expected = spi_division(c);
    print(serial, "  CLK_PER/", expected, " = ", spi_sck_hz(SysClock::hz, c),
          " Hz: captures=", got, " min period=", m, " ticks", crlf);
    verdict("the SCK period is CLK_PER/", got >= 8 && m == expected ? "division (exact)"
                                                                    : "division",
            got >= 8 && m == expected);
    S0::release();
    T0::disable();
    // The period above is one SCK against the driver's own table; the
    // frames below are runs against the division asked: the data sheet's
    // bare sequence - the silicon's rate and the block's gap - and the
    // engine's polled block beside it.
    if (!host(c, SpiMode::mode0, true)) { verdict("buffered host init", false); return; }
    const uint32_t bare = bare_frame_mc();
    S0::release();
    gaps[gap_n++] = gap_mc(bare, division);
    frame_verdict("the bare sequence", division, bare);
    if (!Host::init(clock)) { verdict("engine init", false); return; }
    const uint32_t mc = frame_mc(c);
    Host::release();
    print(serial, "  the engine's polled block: a frame ");
    print_milli(static_cast<int32_t>(mc));
    print(serial, " CLK_PER", crlf);
    verdict("the engine's polled block is wire-bound here: its frame is the bare "
            "sequence's within a thousandth",
            mc + mc / 1000u >= bare && mc <= bare + bare / 1000u);
}

void tb_rates() {
    print(serial, "b the seven bit rates on SCK (the SPI's own SCK event -> TCB0 "
                  "frequency meter, full period), and a frame inside a block at each", crlf);
    quiesce();
    gap_n = 0;
    ChSck::source(S0::SckEvent{});
    measure_rate(SpiClock::div2, 2);
    measure_rate(SpiClock::div4, 4);
    measure_rate(SpiClock::div8, 8);
    measure_rate(SpiClock::div16, 16);
    measure_rate(SpiClock::div32, 32);
    measure_rate(SpiClock::div64, 64);
    measure_rate(SpiClock::div128, 128);
    // The gap the verdicts charge is the block's, the same at every
    // division: what each frame shows beyond its eight periods.
    int32_t lo = gaps[0];
    int32_t hi = gaps[0];
    for (uint8_t i = 1; i < gap_n; ++i) {
        lo = gaps[i] < lo ? gaps[i] : lo;
        hi = gaps[i] > hi ? gaps[i] : hi;
    }
    print(serial, "  the block's gap beyond eight SCK periods: ");
    print_milli(lo);
    print(serial, " to ");
    print_milli(hi);
    print(serial, " CLK_PER over the seven divisions", crlf);
    verdict("the block's gap is the same two cycles at every division (within a quarter cycle)",
            gap_n == 7u && lo >= 1750 && hi <= 2250);
    quiesce();
}

// ---- c: the data path --------------------------------------------------------

void tc_data() {
    print(serial, "c data path: MISO driven by this board's PORT, MOSI counted "
                  "through a pin event", crlf);
    quiesce();
    verdict("host init", host(SpiClock::div16));

    miso_level(true);
    bool all_ff = true;
    for (uint8_t i = 0; i < 8; ++i) {
        const auto v = xfer(0x00);
        all_ff = all_ff && v && *v == 0xFF;
    }
    verdict("a MISO held high reads 0xFF on every byte", all_ff);

    miso_level(false);
    bool all_00 = true;
    for (uint8_t i = 0; i < 8; ++i) {
        const auto v = xfer(0xFF);
        all_00 = all_00 && v && *v == 0x00;
    }
    verdict("a MISO held low reads 0x00 on every byte", all_00);

    // The pin-direction override the levels above ran into, stated as
    // its own verdict: while the SPI is enabled a host's MISO pad
    // ignores PORT.DIR - the override is latched at ENABLE.
    Miso::input();
    Miso::set();
    Miso::output();                       // DIRSET under a running SPI
    delay_us(clock, 20);
    const bool ignored = !Miso::read();
    S0::enable(false);
    delay_us(clock, 20);
    const bool drives_when_off = Miso::read();
    S0::enable(true);
    delay_us(clock, 20);
    const bool keeps_driving = Miso::read();
    print(serial, "  FINDING: MISO DIRSET under a running host is ",
          ignored ? "IGNORED" : "honoured", ", the same DIR with the SPI disabled ",
          drives_when_off ? "drives" : "does not drive",
          ", and it survives the next enable: ", keeps_driving, crlf);
    verdict("a host's MISO direction is overridden while the SPI runs", ignored);
    verdict("the override is latched at enable, not enforced continuously",
            drives_when_off && keeps_driving);

    // MOSI: a stream of 0xAA is four rising edges per byte. A stream of
    // 0x00 is not silent - see the finding below: the line parks HIGH
    // between transfers, so every byte of zeros costs one rising edge.
    miso_level(false);
    ChMosi::source(EvPin<Mosi>{});
    MosiCount::init(ChMosi{});
    MosiCount::reset();
    delay_us(clock, 1000);
    verdict("no MOSI edges while the bus is idle", MosiCount::count() == 0);
    MosiCount::reset();
    for (uint8_t i = 0; i < 8; ++i) (void)xfer(0xAA);
    const uint16_t edges_aa = MosiCount::count();
    MosiCount::reset();
    for (uint8_t i = 0; i < 8; ++i) (void)xfer(0x00);
    const uint16_t edges_00 = MosiCount::count();
    print(serial, "  MOSI rising edges: 8 x 0xAA = ", edges_aa, " (expect 32), 8 x 0x00 = ",
          edges_00, " (expect 8: the return to the idle level)", crlf);
    verdict("MOSI carries the pattern (0xAA: four rises a byte)", edges_aa == 32);
    verdict("a stream of zeros costs exactly one edge a byte", edges_00 == 8);

    // What MOSI shows BETWEEN transfers: neither the last bit sent nor
    // anything of the byte received - the line parks HIGH.
    miso_level(true);
    (void)xfer(0x00);
    delay_us(clock, 20);
    const bool after_rx_high = Mosi::read();
    miso_level(false);
    (void)xfer(0x00);
    delay_us(clock, 20);
    const bool after_rx_low = Mosi::read();
    print(serial, "  FINDING: after sending 0x00, MOSI sits at ", after_rx_high,
          " with a high MISO and at ", after_rx_low,
          " with a low one, while PORT.OUT for the pin is ",
          (PORTE.OUT & Mosi::mask) != 0,
          " - the host parks MOSI HIGH between transfers", crlf);
    verdict("MOSI parks high between transfers, whatever was sent or received",
            after_rx_high && after_rx_low);

    // A caveat of the self-driven-MISO technique, measured here so that
    // nobody trusts a byte read while MOSI toggles: with MISO held HIGH
    // and a toggling pattern on MOSI, what comes back is the PATTERN,
    // not 0xFF - the two halves of the desk's crossed pair run side by
    // side for 20 cm into an inert board. A MISO held LOW is immune
    // (0x00 comes back whatever is sent), so every byte-level check in
    // this suite either holds MISO low or sends a constant.
    miso_level(true);
    const auto quiet = xfer(0x00);
    const auto toggling = xfer(0xF0);
    print(serial, "  FINDING: MISO high, sending 0x00 reads ", hex(quiet ? *quiet : 0),
          " but sending 0xF0 reads ", hex(toggling ? *toggling : 0),
          " - a toggling MOSI couples into a MISO held high on this desk", crlf);
    verdict("a constant MISO is read exactly (0x00 sent -> 0xFF back)",
            quiet && *quiet == 0xFF);

    // Bit order: an edge count cannot tell MSb-first from LSb-first (a
    // reversed word has exactly as many rising edges in a repeated
    // stream), and a loop-back would be order-symmetric too. What is
    // checked here is the register plumbing and that the path still
    // carries data; the wire proof belongs to the two-board half.
    S0::lsb_first(true);
    verdict("DORD set reads back", S0::lsb_first());
    miso_level(true);
    const auto lsb = xfer(0xC1);
    verdict("the path still carries data with DORD set", lsb && *lsb == 0xFF);
    miso_level(false);
    MosiCount::reset();
    for (uint8_t i = 0; i < 8; ++i) (void)xfer(0xAA);
    const uint16_t edges_lsb = MosiCount::count();
    print(serial, "  8 x 0xAA with DORD set = ", edges_lsb,
          " rising edges: a bit-order proof needs a second board", crlf);
    verdict("an LSb-first stream still moves the same number of edges",
            edges_lsb == edges_aa);
    S0::lsb_first(false);
    verdict("DORD cleared reads back", !S0::lsb_first());
    quiesce();
}

// ---- d: the four transfer modes ----------------------------------------------

void check_mode(SpiMode m) {
    if (!host(SpiClock::div64, m)) { verdict("host init", false); return; }
    miso_level(true);
    const auto v = xfer(0x5A);
    delay_us(clock, 50);
    const bool idle = Sck::read();
    print(serial, "  mode ", static_cast<uint8_t>(m), ": CPOL=", spi_cpol(m),
          " CPHA=", spi_cpha(m), " SCK idle ", idle ? "high" : "low", crlf);
    verdict("SCK idles at CPOL", idle == spi_cpol(m));
    verdict("the mode reads back", S0::mode() == m);
    verdict("the transfer completed", v.has_value());
    S0::release();
    // The mode's frame on the wire, at the letter's division.
    if (!Host::init(clock)) { verdict("engine init", false); return; }
    frame_verdict("this mode at CLK_PER/64", 64, frame_mc(SpiClock::div64, m));
    Host::release();
}

void td_modes() {
    print(serial, "d the four transfer modes: SCK's idle level is CPOL (CPHA needs a "
                  "second board)", crlf);
    quiesce();
    check_mode(SpiMode::mode0);
    check_mode(SpiMode::mode1);
    check_mode(SpiMode::mode2);
    check_mode(SpiMode::mode3);
    quiesce();
}

// ---- e: the write collision --------------------------------------------------

void te_wrcol() {
    print(serial, "e normal mode: WRCOL and the two clear disciplines of the layout",
          crlf);
    quiesce();
    verdict("host init at CLK_PER/128", host(SpiClock::div128));
    miso_level(true);

    // A byte at CLK_PER/128 is 1024 CLK_PER - 42.7 us at 24 MHz, 51.2 at
    // 20: every wait for one below gets ten times that.
    constexpr uint32_t byte_wait_us = 520;
    S0::write(0x5A);              // starts a 42.7 us byte
    S0::write(0x3C);              // ignored, and WRCOL is set
    verdict("a write during a transfer sets WRCOL", S0::write_collision());
    verdict("the transfer itself completed (IF)",
            wait_us([] { return S0::if_flag(); }, byte_wait_us));
    const uint8_t f = S0::flags();
    const uint8_t d = S0::read();      // INTFLAGS then DATA: the documented sequence
    verdict("the collided transfer's data is unharmed", d == 0xFF);
    verdict("both flags were up before the sequence",
            (f & SPI_IF_bm) != 0 && (f & SPI_WRCOL_bm) != 0);
    verdict("the read-then-DATA sequence clears IF and WRCOL",
            !S0::if_flag() && !S0::write_collision());

    // The other documented path: a plain store of one bit. It clears IF
    // and, per the register description, NOTHING else - WRCOL has no
    // write-one-to-clear path at all.
    S0::write(0x5A);
    S0::write(0x3C);
    const bool both_up =
        wait_us([] { return S0::if_flag(); }, byte_wait_us) && S0::write_collision();
    S0::clear_if();
    const bool if_gone = !S0::if_flag();
    const bool wrcol_stays = S0::write_collision();
    print(serial, "  FINDING: after a W1C store to IF alone, WRCOL ",
          wrcol_stays ? "SURVIVES (only the read-then-DATA sequence clears it)"
                      : "is cleared too", crlf);
    verdict("W1C on IF clears IF", both_up && if_gone);
    verdict("W1C on IF leaves WRCOL alone", both_up && wrcol_stays);
    S0::clear_flags_by_data_access();
    verdict("the sequence then clears WRCOL", !S0::write_collision());
    quiesce();
}

// ---- f: buffer mode ----------------------------------------------------------

void tf_buffer() {
    print(serial, "f buffer mode: the four flags, the two transmit levels, BUFOVF",
          crlf);
    quiesce();
    verdict("host init in buffer mode", host(SpiClock::div128, SpiMode::mode0, true));
    verdict("BUFEN reads back", S0::buffer_mode());
    miso_level(true);

    // Every flag below is SAMPLED first and judged afterwards: a
    // verdict line takes a millisecond on the console, and two bytes at
    // CLK_PER/128 are gone in 85 us.
    const bool dre_idle = S0::dre_flag();
    const bool txc_idle = S0::txc_flag();
    S0::write(0x11);              // straight into the shifter
    const bool dre_after_one = S0::dre_flag();
    const bool txc_after_one = S0::txc_flag();
    S0::write(0x22);              // into the transmit buffer
    const bool dre_after_two = S0::dre_flag();
    const bool txc_after_two = S0::txc_flag();
    print(serial, "  idle: DREIF=", dre_idle, " TXCIF=", txc_idle,
          "; after one write: DREIF=", dre_after_one, " TXCIF=", txc_after_one,
          "; after two: DREIF=", dre_after_two, " TXCIF=", txc_after_two, crlf);
    verdict("DREIF is up on an idle transmitter", dre_idle);
    verdict("init leaves TXCIF clear", !txc_idle);
    verdict("the first write leaves room (DREIF up)", dre_after_one);
    verdict("the second write fills the buffer (DREIF down)", !dre_after_two);
    verdict("TXCIF stays down while the two bytes are in flight", !txc_after_two);

    // A W1C store to DREIF must NOT clear it: DREIF follows the DATA
    // register, never a store to INTFLAGS (28.5.5). A byte at CLK_PER/128
    // is 51.2 us at 20 MHz: a wait for one gets ten times that, for two
    // twenty.
    constexpr uint32_t byte_wait_us = 520;
    const bool dre_back = wait_us([] { return S0::dre_flag(); }, byte_wait_us);
    S0::regs().INTFLAGS = SPI_DREIF_bm;
    const bool dre_survives = S0::dre_flag();
    print(serial, "  FINDING: a W1C store to DREIF ",
          dre_survives ? "leaves it set (it follows DATA alone)" : "CLEARS it", crlf);
    verdict("DREIF comes back when the buffer empties", dre_back);
    verdict("a store to DREIF does not clear it", dre_survives);

    verdict("TXCIF rises when shifter and buffer are both empty",
            wait_us([] { return S0::txc_flag(); }, 2u * byte_wait_us));
    S0::clear_txc();
    verdict("TXCIF is write-one-to-clear", !S0::txc_flag());

    // The receive side: two buffers plus the shifter. A third byte with
    // nothing drained sits in the shifter, and the chapter is explicit
    // that BUFOVF is not raised until the NEXT transfer starts.
    verdict("RXCIF is up with the two received bytes unread", S0::rxc_flag());
    S0::clear_txc();
    S0::write(0x33);
    const bool third_out = wait_us([] { return S0::txc_flag(); }, byte_wait_us);
    const bool ovf_third = S0::overflow_flag();
    S0::clear_txc();
    S0::write(0x44);
    const bool fourth_out = wait_us([] { return S0::txc_flag(); }, byte_wait_us);
    const bool ovf_fourth = S0::overflow_flag();
    print(serial, "  BUFOVF after the third undrained byte: ", ovf_third,
          ", after the fourth: ", ovf_fourth, crlf);
    // No BUFOVF says something only of a byte that really went.
    verdict("the third undrained byte waits in the shifter (no BUFOVF yet)",
            third_out && !ovf_third);
    verdict("the next transfer raises BUFOVF", fourth_out && ovf_fourth);
    S0::clear_overflow();
    verdict("BUFOVF is write-one-to-clear", !S0::overflow_flag());
    for (uint8_t i = 0; i < 4; ++i) (void)S0::read();
    verdict("draining DATA clears RXCIF", !S0::rxc_flag());
    S0::clear_txc();

    // BUFWR is a client bit: the chapter says it does not affect Host
    // mode (28.3.2.1.2), and the flag sequence is the check.
    verdict("host init with BUFWR set", S0::init({.route = SpiRoute::alt1,
                                                  .role = SpiRole::host,
                                                  .clock = SpiClock::div128,
                                                  .buffer_mode = true,
                                                  .buffer_wait = true}));
    verdict("BUFWR reads back", S0::buffer_wait());
    const bool dre0 = S0::dre_flag();
    S0::write(0x44);
    const bool dre1 = S0::dre_flag();
    S0::write(0x55);
    const bool dre2 = S0::dre_flag();
    verdict("BUFWR does not change the host's two transmit levels",
            dre0 && dre1 && !dre2);
    verdict("both bytes went out", wait_us([] { return S0::txc_flag(); }, 2u * byte_wait_us));
    quiesce();
}

// ---- g: host demotion --------------------------------------------------------

void tg_demotion() {
    print(serial, "g host demotion: an SS pin seen low takes Host mode away (SSD = 0)",
          crlf);
    quiesce();
    verdict("host init with SSD = 0", host(SpiClock::div128, SpiMode::mode0, false, false));
    verdict("SSD reads back clear", !S0::client_select_disabled());
    verdict("a host with SS pulled high stays a host", S0::is_host() && !S0::demoted());

    // Table 28-2: an SS pin configured as an OUTPUT never demotes,
    // whatever level it is driven to - the pin is then the
    // application's to use. This board proves it on its own pin.
    Ss::clear();
    Ss::output();
    delay_us(clock, 20);
    const bool demoted_by_output = S0::demoted();
    // Back to the input init() made of it - pulled up - with no low on
    // the way: the pad driven high first, the pull-up on, then released
    // (a pad released from a driven low rises through the pull-up's RC,
    // a low the watching host would see). A bare Ss::input() CLEARS the
    // pull-up init() set and leaves the select wire floating from the
    // low it was just driven to - a wire nobody holds: with the far
    // board inert it still read low when the mid-byte demotion below
    // cleared INVEN in 25 of 150 runs, and for 3.8 to 9.3 ms more, so
    // the recovery there failed.
    Ss::set();
    Ss::pull(PinPull::up);
    Ss::input(PinPull::up);
    delay_us(clock, 20);
    verdict("SS back to a pulled-up input leaves the host a host",
            S0::is_host() && !S0::demoted());
    print(serial, "  FINDING: SS driven LOW as an OUTPUT demotes the host: ",
          demoted_by_output, " (table 28-2: an output SS keeps the host activated)",
          crlf);
    verdict("an SS pin driven low as an output does not demote", !demoted_by_output);

    // What does demote is an INPUT seen low. With no second driver on
    // this desk the pin's own INVEN provides it: the pad stays an input
    // held high by its pull-up, and the peripheral sees a low.
    Ss::invert(true);
    delay_us(clock, 20);
    const bool demoted = S0::demoted();
    const bool flagged = S0::if_flag();
    Ss::invert(false);
    verdict("an SS input seen low clears MASTER", demoted);
    verdict("the demotion raises IF (normal layout)", flagged);
    delay_us(clock, 20);
    verdict("MASTER does not come back by itself", !S0::is_host());
    S0::restore_host();
    verdict("restore_host re-arms Host mode", S0::is_host() && !S0::demoted());
    verdict("restore_host cleared the flag", !S0::if_flag());

    // Mid-transfer: a byte at CLK_PER/128 lasts 42.7 us.
    miso_level(true);
    S0::write(0x5A);
    delay_us(clock, 10);
    Ss::invert(true);
    delay_us(clock, 60);
    const bool demoted_mid = S0::demoted();
    Ss::invert(false);
    verdict("SS seen low mid-byte demotes the host too", demoted_mid);
    S0::restore_host();
    verdict("and the host recovers", S0::is_host());
    // The demotion made this instance a CLIENT for a moment, and a
    // client owns the MISO pad: re-establish the suite's level (the
    // helper cycles ENABLE, which is what re-latches the pin roles).
    miso_level(true);
    const auto after = xfer(0xA5);
    verdict("transfers work again after a recovery", after && *after == 0xFF);

    // The buffer layout reports the same event on SSIF.
    verdict("host init in buffer mode with SSD = 0",
            S0::init({.route = SpiRoute::alt1, .role = SpiRole::host,
                      .clock = SpiClock::div128, .client_select_disable = false,
                      .buffer_mode = true}));
    Ss::invert(true);
    delay_us(clock, 20);
    const bool demoted_buf = S0::demoted();
    const bool ssif = S0::ss_flag();
    Ss::invert(false);
    verdict("an SS input seen low demotes a buffer-mode host", demoted_buf);
    verdict("the demotion raises SSIF (buffer layout)", ssif);
    S0::restore_host();
    verdict("restore_host clears SSIF and re-arms", S0::is_host() && !S0::ss_flag());

    // With SSD set the pin is nobody's business.
    verdict("host init with SSD = 1", host(SpiClock::div128));
    Ss::pull(PinPull::up);
    Ss::invert(true);
    delay_us(clock, 20);
    const bool ssd_immune = S0::is_host() && !S0::demoted();
    Ss::invert(false);
    Ss::pull(PinPull::none);
    verdict("SSD = 1 ignores an SS pin seen low", ssd_immune);
    miso_level(true);
    const auto v = xfer(0x00);
    verdict("and keeps transferring", v && *v == 0xFF);
    quiesce();
}

// ---- h: the ISR bodies -------------------------------------------------------

void th_interrupts() {
    print(serial, "h the two ISR bodies on the one SPI vector", crlf);
    quiesce();
    verdict("host init", host(SpiClock::div64));
    miso_level(true);
    buffer_isr = false;
    isr_count = 0;
    S0::enable_interrupt(true);
    S0::write(0x11);
    // A byte at CLK_PER/64 is 25.6 us at 20 MHz: a wait for its interrupt
    // gets ten times that, and the counts below judge what came.
    constexpr uint32_t byte_wait_us = 260;
    (void)wait_us([] { return isr_count != 0u; }, byte_wait_us);
    verdict("one interrupt for one byte (normal layout)", isr_count == 1);
    verdict("the body hands the byte over", isr_data == 0xFF);
    verdict("the body saw IF", (isr_flags & SPI_IF_bm) != 0);
    verdict("the body's read cleared IF", !S0::if_flag());

    isr_count = 0;
    for (uint8_t i = 0; i < 16; ++i) {
        S0::write(i);
        // A byte whose interrupt never came is judged by the count below.
        (void)wait_us([i] { return isr_count > i; }, byte_wait_us);
    }
    verdict("one interrupt per byte over a burst", isr_count == 16);
    S0::enable_interrupt(false);

    // Buffer mode: RXC drains the FIFO, TXC is written one - the two
    // halves of take_buffer().
    // init() re-runs the pin setup, which hands MISO back to PORT as an
    // input: drive it again for the buffer-mode half.
    verdict("host init in buffer mode", host(SpiClock::div64, SpiMode::mode0, true));
    miso_level(true);
    buffer_isr = true;
    isr_count = 0;
    isr_idx = 0;
    S0::enable_rxc_interrupt(true);
    S0::enable_txc_interrupt(true);
    for (uint8_t i = 0; i < 8; ++i) {
        const uint16_t before = isr_count;
        // A CONSTANT byte on MOSI: a toggling one couples into the MISO
        // this board holds high (test c's finding) and the received
        // bytes would not be a clean 0xFF any more.
        S0::write(0x00);
        // A byte whose interrupt never came is judged by the count below.
        (void)wait_us([before] { return isr_count != before; }, byte_wait_us);
    }
    delay_us(clock, 500);
    const uint16_t n = isr_count;
    print(serial, "  buffer-mode interrupts for 8 bytes: ", n,
          " (one RXC each, plus the TXC of every idle gap)", crlf);
    // Each byte raises RXC once, and TXC at most once (the shifter
    // empties once a byte, and the body clears it): 8..16.
    verdict("the buffer body fires and stays quiet afterwards", n >= 8 && n <= 16);
    const uint16_t settled = isr_count;
    delay_us(clock, 2000);
    verdict("no interrupt storm: the body clears what it must",
            isr_count == settled);
    print(serial, "  last buffer-mode ISR flags=", hex(isr_flags), " data=",
          hex(isr_data), crlf);
    print(serial, "  bytes received under the interrupt:");
    for (uint8_t i = 0; i < isr_idx; ++i) print(serial, " ", hex(isr_bytes[i]));
    print(serial, crlf);
    verdict("the last byte received is what MISO carried", isr_data == 0xFF);
    S0::enable_rxc_interrupt(false);
    S0::enable_txc_interrupt(false);
    buffer_isr = false;
    quiesce();
}

// ---- i: the clock commit with an SCK ceiling ---------------------------------

uint16_t measure_now() {
    cli();
    captures = 0;
    min_ticks = 0xFFFF;
    sei();
    for (uint8_t i = 0; i < 32; ++i) {
        (void)S0::transfer(0xAA, 200'000u);
    }
    return min_ticks;
}

void ti_rebase() {
    print(serial, at24 ? "i rebase 24 -> 12 -> 24 MHz: the engine re-picks the division that "
                         "honours its SCK ceiling"
                       : "i rebase 20 -> 10 -> 20 MHz: the engine re-picks the division that "
                         "honours its SCK ceiling", crlf);
    quiesce();
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());

    constexpr uint32_t ceiling = 1'500'000u;
    verdict("engine init with a 1.5 MHz ceiling", Host::init(DynClock{}, ceiling));
    verdict(at24 ? "at 24 MHz the ceiling resolves to CLK_PER/16"
                 : "at 20 MHz the ceiling resolves to CLK_PER/16",
            Host::ceiling_clock() && *Host::ceiling_clock() == SpiClock::div16);

    ChSck::source(S0::SckEvent{});
    SckMeter::init(DynClock{}, ChSck{}, TcbClock::div1);
    miso_level(true);
    // The engine's own division is in force after init(); the resource's
    // polled transfer is the traffic.
    const uint16_t t24 = measure_now();
    print(serial, at24 ? "  24 MHz: min period " : "  20 MHz: min period ", t24, " ticks = ",
          t24 ? SysClock::hz / t24 : 0, " Hz", crlf);
    verdict(at24 ? "SCK is CLK_PER/16 at 24 MHz" : "SCK is CLK_PER/16 at 20 MHz", t24 == 16);
    // A request for CLK_PER/2 under the ceiling: the frame is the
    // ceiling's, 1.5 MHz asked.
    frame_verdict(at24 ? "CLK_PER/2 asked under the ceiling at 24 MHz"
                       : "CLK_PER/2 asked under the ceiling at 20 MHz", 16, frame_mc(SpiClock::div2));
    T0::enable_capt_interrupt(true);

    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    verdict("the ceiling now resolves to CLK_PER/8",
            Host::ceiling_clock() && *Host::ceiling_clock() == SpiClock::div8);
    verdict("a request faster than the ceiling is clamped",
            Host::sck_hz(SpiClock::div2) <= ceiling);
    // Re-arm the peripheral at the re-picked division (init() is what an
    // application calls after a switch; the engine keeps the ceiling).
    verdict(at24 ? "engine re-init at 12 MHz" : "engine re-init at 10 MHz",
            Host::init(DynClock{}, ceiling));
    miso_level(true);
    const uint16_t t12 = measure_now();
    print(serial, at24 ? "  12 MHz: min period " : "  10 MHz: min period ", t12, " ticks = ",
          t12 ? SysClock::hz / 2u / t12 : 0, " Hz", crlf);
    verdict(at24 ? "SCK is CLK_PER/8 at 12 MHz" : "SCK is CLK_PER/8 at 10 MHz", t12 == 8);
    // The ruler counts the CLK_PER in force: eight SCK at 12 MHz / 8 are
    // 64 of its cycles - the clock itself being what the DynamicClock
    // says it set (test_avr_clock's subject).
    frame_verdict(at24 ? "CLK_PER/2 asked under the ceiling at 12 MHz"
                       : "CLK_PER/2 asked under the ceiling at 10 MHz", 8, frame_mc(SpiClock::div2));
    T0::enable_capt_interrupt(true);
    verdict("the ceiling holds in Hz across the switch",
            near(static_cast<int32_t>(t24 ? SysClock::hz / t24 : 0),
                 static_cast<int32_t>(t12 ? SysClock::hz / 2u / t12 : 0), 1000));

    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    verdict(at24 ? "engine re-init at 24 MHz" : "engine re-init at 20 MHz",
            Host::init(DynClock{}, ceiling));
    const uint16_t back = measure_now();
    verdict("SCK is CLK_PER/16 again", back == 16);
    frame_verdict(at24 ? "CLK_PER/2 asked under the ceiling, back at 24 MHz"
                       : "CLK_PER/2 asked under the ceiling, back at 20 MHz", 16,
                  frame_mc(SpiClock::div2));
    T0::enable_capt_interrupt(false);
    quiesce();
}

// ---- C: the ceiling a faster clock cannot honour -----------------------------
// A 100 kHz ceiling is CLK_PER/128 at half the board rate (93.75 kHz at 12
// MHz, 78.1 at 10) and no division at the board rate (/128 is 187.5 or
// 156.3 kHz). The SCK is read on the SPI's own SCK event by TCB0's period
// meter at CLK_PER (letter i's instrument: the period is a whole number of
// the CLK_PER cycles the meter counts, the meter's restart cycle added back,
// one crystal under both - the minimum over 32 bytes is the division
// itself, exactly). A count of CLK_PER reads the same at either rate, so the
// rate itself is judged on the silicon after every round, the main
// prescaler read back (on_rate()), the letter ending there, the board back
// at its rate, when a round left it elsewhere.
//  1. Refused before the switch: the engine started at half the rate with
//     the ceiling, a request for CLK_PER/2 primed (clamped to /128); the
//     engine answers cannot for the board rate and the round is refused.
//  2. A released engine vetoes nothing, even with the instance a host
//     again: the bare resource takes SPI0 as a host (another CTRLB: no
//     BUFEN), the engine's 100 kHz ceiling still kept, and the round to the
//     board rate is done.
//  3. The commit the engine could not refuse (the forced commit's case, or
//     any commit with no prepare() before it): CLK_PER moved under it - the
//     main prescaler written to /4 through the resource, the engine started
//     there with the ceiling (CLK_PER/64, 93.75 or 78.1 kHz), the prescaler
//     back to /1, no prepare() asked - and its commit() told the board rate:
//     the clamp is the slowest division, not the /64 of the old rate (twice
//     too fast now) nor none at all; a request for CLK_PER/2 runs at
//     CLK_PER/128, measured, and fail_over() at the same rate answers false
//     and leaves the clamp there. Nothing is printed while CLK_PER is a
//     quarter of the console's rate.
//  4. An init() refused for its rate over a running engine: the engine
//     brought up at half the rate with a 1.5 MHz ceiling (CLK_PER/8), then
//     asked again for a 50 kHz ceiling, which even CLK_PER/128 cannot
//     honour there (93.75 or 78.1 kHz). The init() answers false, and the
//     running engine keeps its ceiling and its CLK_PER/8, measured. The
//     round back to the board rate then re-picks the KEPT ceiling,
//     CLK_PER/16, measured, never the refused one, whose missing division
//     would read as the CLK_PER/128 clamp. Staged on every run: the
//     refusal is the 50 kHz figure's at every rate the suite reaches.

/// The rate in force judged on the silicon: the main prescaler read back
/// (MCLKCTRLB) is the one `hz` needs - /1 for the board rate, /2 for half
/// of it - and the clock's record agrees. False, the console drained, the
/// board put back at its rate (DynClock::init(), the console's BAUD written
/// for it by hand) and the letter's to end: a red leaves no later letter
/// at another rate.
bool on_rate(uint32_t hz) {
    const ClockDiv want = hz == SysClock::hz ? ClockDiv::div1 : ClockDiv::div2;
    const bool ok = MainClock::prescaler() == want && DynClock::hz() == hz;
    verdict(hz == SysClock::hz ? "the main prescaler reads back /1 (the board rate), the clock's record too"
                               : "the main prescaler reads back /2 (half the rate), the clock's record too",
            ok);
    if (!ok) {
        (void)console_drain();   // the failed verdict off the wire before the clock and BAUD move
        (void)DynClock::init();
        Serial::commit(SysClock::hz);
        print(serial, "  the board put back at its rate; the letter ends here", crlf);
    }
    return ok;
}

void tC_ceiling() {
    constexpr uint32_t ceiling = 100'000u;
    constexpr uint32_t half = SysClock::hz / 2u;
    using Quarter = Clock<SysClock::source, SysClock::source_hz, ClockDiv::div4>;   // a tag: never init()'d
    static_assert(spi_clock_for(half, ceiling) == SpiClock::div128 &&
                      spi_clock_for(Quarter::hz, ceiling) == SpiClock::div64 &&
                      !spi_clock_for(SysClock::hz, ceiling),
                  "letter C needs a ceiling /128 honours at half the rate, /64 at a quarter, none at the full rate");
    constexpr uint16_t slowest = 128u;   // CLK_PER cycles a period at CLK_PER/128, at either rate
    print(serial, "C a 100 kHz SCK ceiling the board rate cannot honour: a round refused, a released "
                  "engine vetoing nothing, the clamp at CLK_PER/128 after a commit with no "
                  "prepare(), then an init() refused over a running engine", crlf);
    quiesce();
    // An early exit hands back what the letter started: the engine and the
    // meter's interrupt.
    auto bail = [] {
        Host::release();
        T0::enable_capt_interrupt(false);
        quiesce();
    };
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    verdict("the round to half the rate is done (the engine released)", switched(half));
    if (!on_rate(half)) { bail(); return; }

    // 1. Refused before the switch.
    verdict("engine init at half the rate with the 100 kHz ceiling: 12 MHz / 128 = 93.75 kHz "
            "(78.1 at 10 MHz), CLK_PER/128",
            Host::init(DynClock{}, ceiling) && Host::ceiling_clock() == SpiClock::div128);
    ChSck::source(S0::SckEvent{});
    SckMeter::init(DynClock{}, ChSck{}, TcbClock::div1);
    miso_level(true);
    Host::prime(SpiMode::mode0, SpiClock::div2);   // the request's /2, clamped
    const uint16_t t_half = measure_now();
    const ClockReady asked = Host::prepare(SysClock::hz);
    (void)console_drain();
    const brio::RateChange r = DynClockRounds::set(SysClock::hz);
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_after = measure_now();
    print(serial, "  at half the rate: SCK ", t_half, " CLK_PER before the round, ", t_after,
          " after; the round answered ", static_cast<uint8_t>(r), " (2 = refused)", crlf);
    verdict("SCK is CLK_PER/128 under the ceiling: 128 CLK_PER a period, exactly", t_half == slowest);
    verdict("the engine answers cannot for the board rate (24 MHz / 128 = 187.5 kHz, 156.3 at 20: "
            "over 100 kHz)", asked == ClockReady::cannot);
    verdict("the round to the board rate is refused", r == brio::RateChange::refused);
    if (!on_rate(half)) { bail(); return; }
    verdict("SCK still 128 CLK_PER a period, the ceiling's division unchanged",
            t_after == slowest && Host::ceiling_clock() == SpiClock::div128);

    // 2. Released, the instance taken by the bare resource as a host.
    Host::release();
    verdict("the bare resource takes SPI0 as a host (no buffer mode)", host(SpiClock::div16));
    verdict("the released engine, its ceiling kept, answers ready for the board rate",
            Host::max_sck_hz() == ceiling && Host::prepare(SysClock::hz) == ClockReady::ready);
    verdict("the round to the board rate is done: the released engine does not veto",
            switched(SysClock::hz));
    if (!on_rate(SysClock::hz)) { bail(); return; }
    S0::release();

    // 3. The clamp after a commit no prepare() preceded.
    (void)console_drain();
    MainClock::prescale(ClockDiv::div4);           // CLK_PER a quarter, no user asked
    const bool at_quarter = Host::init(Quarter{}, ceiling);
    const auto old_clamp = Host::ceiling_clock();
    MainClock::prescale(ClockDiv::div1);           // and back, no user asked
    Host::commit(SysClock::hz);
    const auto clamp = Host::ceiling_clock();
    miso_level(true);
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_full = measure_now();
    const bool follows = Host::fail_over(SysClock::hz);
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_forced = measure_now();
    print(serial, "  the engine started at a quarter of the rate: clamp /",
          old_clamp ? spi_division(*old_clamp) : 0u, "; committed at the board rate: clamp /",
          clamp ? spi_division(*clamp) : 0u, ", SCK ", t_full, " CLK_PER; after fail_over() ", t_forced,
          " CLK_PER", crlf);
    verdict("at a quarter of the rate the ceiling is CLK_PER/64: 6 MHz / 64 = 93.75 kHz (78.1 at 5)",
            at_quarter && old_clamp == SpiClock::div64);
    verdict("committed at the board rate, the clamp is the slowest division, CLK_PER/128",
            clamp == SpiClock::div128);
    verdict("a request for CLK_PER/2 runs at CLK_PER/128: 128 CLK_PER a period, exactly", t_full == slowest);
    verdict("sck_hz() reports the board rate / 128 = 187.5 kHz (156.3 at 20 MHz), above the ceiling",
            Host::sck_hz(SpiClock::div2) == SysClock::hz / 128u);
    verdict("fail_over() at the board rate answers false, the clamp still CLK_PER/128 (128 CLK_PER)",
            !follows && Host::ceiling_clock() == SpiClock::div128 && t_forced == slowest);
    if (!on_rate(SysClock::hz)) { bail(); return; }

    // 4. An init() refused for its rate over a running engine keeps its clamp.
    constexpr uint32_t kept_ceiling = 1'500'000u;
    constexpr uint32_t refused_ceiling = 50'000u;
    static_assert(spi_clock_for(half, kept_ceiling) == SpiClock::div8 &&
                      spi_clock_for(SysClock::hz, kept_ceiling) == SpiClock::div16 &&
                      !spi_clock_for(half, refused_ceiling),
                  "letter C's fourth step needs the 1.5 MHz ceiling at /8 at half the rate and /16 at "
                  "the full rate, and no division for 50 kHz at half the rate");
    verdict("the round to half the rate is done (the engine's clamp at /128 honours it)", switched(half));
    if (!on_rate(half)) { bail(); return; }
    const bool up = Host::init(DynClock{}, kept_ceiling) && Host::ceiling_clock() == SpiClock::div8;
    miso_level(true);
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_kept = measure_now();
    const bool refused = !Host::init(DynClock{}, refused_ceiling);
    const bool kept = Host::max_sck_hz() == kept_ceiling && Host::ceiling_clock() == SpiClock::div8;
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_refused = measure_now();
    print(serial, "  at half the rate: the 1.5 MHz ceiling's SCK ", t_kept, " CLK_PER; after the 50 kHz "
                  "init() ", refused ? "refused" : "ACCEPTED", ", ceiling ", Host::max_sck_hz(), " Hz, SCK ",
          t_refused, " CLK_PER", crlf);
    verdict("engine init at half the rate with a 1.5 MHz ceiling: CLK_PER/8 (12 MHz / 8 = 1.5 MHz, "
            "1.25 at 10)", up);
    verdict("a request for CLK_PER/2 runs at CLK_PER/8: 8 CLK_PER a period, exactly", t_kept == 8u);
    verdict("init() with a 50 kHz ceiling refused: 12 MHz / 128 = 93.75 kHz (78.1 at 10), over 50 kHz",
            refused);
    verdict("the running engine keeps its 1.5 MHz ceiling and CLK_PER/8: 8 CLK_PER a period, exactly",
            kept && t_refused == 8u);
    verdict("the round back to the board rate is done", switched(SysClock::hz));
    if (!on_rate(SysClock::hz)) { bail(); return; }
    Host::prime(SpiMode::mode0, SpiClock::div2);
    const uint16_t t_back = measure_now();
    verdict("the commit re-picks the kept ceiling: CLK_PER/16 at the board rate (24 MHz / 16 = 1.5 MHz, "
            "1.25 at 20), 16 CLK_PER a period, exactly",
            Host::ceiling_clock() == SpiClock::div16 && t_back == 16u);
    T0::enable_capt_interrupt(false);
    quiesce();
}

// ---- D: the client's CLK_PER/6 readback ---------------------------------------
// A client's SCK ceiling is CLK_PER/6 (DS80000915F clarification 3.7.3;
// DS80001048D 3.7 on the AVR EA; the chapter's own two peripheral clocks
// per phase would say /4, the tighter table wins), and SpiClient keeps the rate init() is given for its two
// readbacks, max_sck_hz() and can_follow(). The figures are integers the
// driver divides exactly as written below, so every verdict is an equality,
// no tolerance: CLK_PER / 6 rounded down - 24 MHz / 6 = 4'000'000, 12 MHz / 6
// = 2'000'000; 20 MHz / 6 = 3'333'333 (3'333'333.3 rounded down), 10 MHz / 6 =
// 1'666'666 - and can_follow(x) is x <= that figure, true at it and false
// one hertz above.
//  1. Under the suite's static clock (the board's own): the figure first set
//     to another rate's by a commit made by hand - half the board rate's,
//     what a stale record would hold - and then init(clock) must replace it
//     with the board rate's. A driver whose init() keeps no rate answers the
//     stale half-rate figure here (and 0 and false where nothing wrote one).
//  2. Under the dynamic clock, init() at a rate the static constant cannot
//     name: a round to half the rate (the main prescaler read back,
//     on_rate()), the figure set by hand to the board rate's - a stale
//     record - and init(DynClock{}) must replace it with half the rate's,
//     the rate in force (a driver storing nothing, or the boot rate, reads
//     the board rate's). Then the round back to the board rate, and the
//     client's commit must move the figure to the board rate's again.
// No wire is driven: the client is configured with MISO not driven (the
// pad stays an input), and nothing clocks it.

/// The client's ceiling at `hz`, as the verdicts state it (the
/// clarifications' CLK_PER/6, an integer division).
constexpr uint32_t client_ceiling(uint32_t hz) { return hz / 6u; }
static_assert(client_ceiling(24'000'000u) == 4'000'000u && client_ceiling(12'000'000u) == 2'000'000u &&
                  client_ceiling(20'000'000u) == 3'333'333u && client_ceiling(10'000'000u) == 1'666'666u,
              "letter D's figures: CLK_PER/6 rounded down at the four rates the boards run");

/// One leg's verdicts: the figure is `hz`'s, and can_follow() answers true
/// at it and false one hertz above.
void client_figure(const char* max_name, const char* follow_name, uint32_t hz) {
    const uint32_t c = client_ceiling(hz);
    print(serial, "  max_sck_hz() = ", Client::max_sck_hz(), " Hz, expected ", c, crlf);
    verdict(max_name, Client::max_sck_hz() == c);
    verdict(follow_name, Client::can_follow(c) && !Client::can_follow(c + 1u));
}

/// The client configured on SPI0 ALT1, MISO left an input: nothing on the
/// wire changes.
template <typename C>
bool dark_client(C c) {
    return Client::init(c, {.mode = SpiMode::mode0, .buffer_mode = true, .drive_miso = false});
}

void tD_client_ceiling() {
    constexpr uint32_t half = SysClock::hz / 2u;
    print(serial, "D the client's CLK_PER/6 readback: from init() under the static clock, then "
                  "through a clock round", crlf);
    quiesce();
    auto bail = [] {
        Client::release();
        quiesce();
    };

    // 1. The static clock.
    Client::commit(half);   // a stale record: half the board rate's figure
    verdict("client init with the board's static clock", dark_client(clock));
    client_figure(at24 ? "max_sck_hz() is the board rate's CLK_PER/6: 24 MHz / 6 = 4000000 Hz"
                       : "max_sck_hz() is the board rate's CLK_PER/6: 20 MHz / 6 = 3333333 Hz",
                  "can_follow() true at that figure, false one hertz above", SysClock::hz);
    Client::release();

    // 2. The dynamic clock: init() at half the rate, then a round back.
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    verdict("the round to half the rate is done", switched(half));
    if (!on_rate(half)) { bail(); return; }
    Client::commit(SysClock::hz);   // a stale record: the board rate's figure
    verdict("client init with the dynamic clock at half the rate", dark_client(DynClock{}));
    client_figure(at24 ? "max_sck_hz() is the rate in force's: 12 MHz / 6 = 2000000 Hz"
                       : "max_sck_hz() is the rate in force's: 10 MHz / 6 = 1666666 Hz",
                  "can_follow() true at half the rate's figure, false one hertz above", half);
    verdict("the round back to the board rate is done", switched(SysClock::hz));
    if (!on_rate(SysClock::hz)) { bail(); return; }
    client_figure(at24 ? "max_sck_hz() follows the round: 24 MHz / 6 = 4000000 Hz"
                       : "max_sck_hz() follows the round: 20 MHz / 6 = 3333333 Hz",
                  "can_follow() at the board rate's figure again, not one hertz above", SysClock::hz);
    bail();
}

// ---- j: the transfer engine (SpiHost) ----------------------------------------

uint8_t eng_rx[8];
const uint8_t eng_cmd[3] = {0x11, 0x22, 0x33};

/// One request through the engine: true when start() completed it
/// (every request this host takes completes inside the call) with
/// spi_ok.
bool run_engine(const Host::Request& r) { return bus_ended_with<Host>(r, spi_ok); }

void tj_engine() {
    print(serial, "j the transfer engine: descriptors, the polled requests and the refusal of "
                  "an asynchronous one, CS and DC, the ceiling", crlf);
    quiesce();
    verdict("engine init on ALT1", Host::init(clock));
    verdict("the engine took the route", S0::routed() == SpiRoute::alt1);
    miso_level(true);
    Ss::set();
    Ss::output();                          // PE3 is the chip select here (not wired)

    // Polled bulk read.
    for (uint8_t i = 0; i < 8; ++i) eng_rx[i] = 0;
    bool ok = run_engine({Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 8, {},
                          SpiClock::div16, SpiMode::mode0, SpiEngine::polled, 0});
    bool all_ff = ok;
    for (uint8_t i = 0; i < 8; ++i) all_ff = all_ff && eng_rx[i] == 0xFF;
    verdict("a polled request completes synchronously and fills rx", all_ff);
    verdict("the engine released CS", Ss::read());

    // THE REFUSAL: asynchronous is DMA, and this host has none. A request
    // naming SpiEngine::dma answers start() true at once with spi_rejected,
    // before the registers or the select are touched. The witnesses: the
    // SCK event counted on TCB1 stays at zero; the select (PE3) never
    // falls - its falling edge sensed into the pin's flag with interrupts
    // masked, so that no handler takes the flag, and read after; CTRLA and
    // CTRLB stay what the polled request before left (mode 0 at
    // CLK_PER/16) although the refused request asks for mode 3 at
    // CLK_PER/64, so no CPOL flip reaches the SCK pad, which stays low; rx
    // keeps its marker. The same request polled is the control of every
    // witness: 64 edges counted, the select's fall seen, status() spi_ok.
    {
        static_assert(!Host::has_dma);
        for (uint8_t i = 0; i < 8; ++i) eng_rx[i] = 0x5A;
        if (!quiet()) {
            Host::release();
            Ss::input();
            quiesce();
            return;
        }
        ChSck::source(S0::SckEvent{});
        SckCount::init(ChSck{});
        SckCount::reset();
        const uint8_t ctrla = S0::regs().CTRLA;
        const uint8_t ctrlb = S0::regs().CTRLB;
        cli();
        Ss::sense(PinSense::falling);
        Ss::clear_flag();
        const bool sync = Host::start({Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 8, {},
                                       SpiClock::div64, SpiMode::mode3, SpiEngine::dma, 0});
        const uint8_t status = Host::status();
        const uint16_t edges = SckCount::count();
        const bool cs_fell = Ss::flag();
        const bool regs_kept = S0::regs().CTRLA == ctrla && S0::regs().CTRLB == ctrlb;
        const bool sck_low = !Sck::read();
        bool untouched = true;
        for (uint8_t i = 0; i < 8; ++i) untouched = untouched && eng_rx[i] == 0x5A;
        Ss::clear_flag();
        for (uint8_t i = 0; i < 8; ++i) eng_rx[i] = 0;
        ok = run_engine({Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 8, {},
                         SpiClock::div64, SpiMode::mode0, SpiEngine::polled, 0});
        const uint16_t control = SckCount::count();
        const bool control_fell = Ss::flag();
        Ss::sense(PinSense::none);
        Ss::clear_flag();
        sei();
        T1::disable();
        ChSck::off();
        bool filled = ok;
        for (uint8_t i = 0; i < 8; ++i) filled = filled && eng_rx[i] == 0xFF;
        print(serial, "  an asynchronous request: start() ", sync ? "true" : "false", ", status ",
              status, " (spi_rejected ", spi_rejected, "), SCK edges ", edges, ", the select fell ",
              cs_fell ? "yes" : "no", ", CTRLA/CTRLB ", regs_kept ? "kept" : "CHANGED", ", SCK ",
              sck_low ? "low" : "HIGH", crlf);
        print(serial, "  the same request polled: ", control - edges, " SCK edges (64), the select fell ",
              control_fell ? "yes" : "no", crlf);
        verdict("an asynchronous request is refused at once: start() true, status spi_rejected",
                sync && status == spi_rejected);
        verdict("the refusal touches nothing: no SCK edge, the select never asserted, the registers "
                "and SCK's idle level kept, rx untouched",
                edges == 0u && !cs_fell && regs_kept && sck_low && untouched);
        verdict("the same request polled runs: 64 SCK edges, the select's fall seen, rx filled, "
                "status spi_ok",
                filled && control == 64u && control_fell);
    }

    // A command phase with a DC pin: the D/C line ends HIGH (the data
    // phase), and the command bytes go out on MOSI - counted with MISO
    // held LOW, so the line falls back to zero between bytes (the
    // received byte's MSb is what MOSI idles at - test c).
    miso_level(false);
    ChMosi::source(EvPin<Mosi>{});
    MosiCount::init(ChMosi{});
    MosiCount::reset();
    ok = run_engine({{}, Ss::ref(), lend<Lease::reply>(eng_cmd), 3, {}, {}, 0, {},
                     SpiClock::div16, SpiMode::mode0, SpiEngine::polled, 0});
    // 0x11, 0x22, 0x33 back to back from a line that PARKS HIGH between
    // bytes (test c). 0x11 = 0,0,0,1,0,0,0,1: two rises, ends high, the
    // park adds none. 0x22 = 0,0,1,0,0,0,1,0: two rises, ends low, the
    // park adds one. 0x33 = 0,0,1,1,0,0,1,1: two rises, ends high.
    // Seven in all.
    const uint16_t cmd_edges = MosiCount::count();
    print(serial, "  command phase 0x11 0x22 0x33: ", cmd_edges,
          " MOSI rising edges (expect 7)", crlf);
    verdict("the command phase reaches the wire", ok && cmd_edges == 7);
    verdict("DC ends in the data phase (high)", Ss::read());

    // A REQUEST'S END (docs/design/spi-bus.md, "When a request ends"): the D/C
    // high whatever the phases, and a refusal moves it not at all. This host has
    // no failure once the select has fallen - no bound and no stall, every burst
    // ending inside start() -, so these are its every end.
    ok = run_engine({{}, Ss::ref(), lend<Lease::reply>(eng_cmd), 3, {}, lend<Lease::reply>(eng_rx), 8, {},
                     SpiClock::div16, SpiMode::mode0, SpiEngine::polled, 0});
    verdict("a command with data behind it ends with DC high", ok && Ss::read());
    Ss::clear();
    const bool refused_sync = Host::start({{}, Ss::ref(), lend<Lease::reply>(eng_cmd), 3, {},
                                           lend<Lease::reply>(eng_rx), 8, {}, SpiClock::div16,
                                           SpiMode::mode0, SpiEngine::dma, 0});
    verdict("a refusal moves no DC: left low by the program, it stays low",
            refused_sync && Host::status() == spi_rejected && !Ss::read());
    Ss::set();

    // cs_setup_us and the degenerate request.
    ok = run_engine({Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 1, {},
                     SpiClock::div16, SpiMode::mode3, SpiEngine::polled, 10});
    verdict("a request with a chip-select setup delay still runs", ok);
    verdict("a mode-3 request leaves SCK idle high", Sck::read());
    ok = run_engine({{}, {}, {}, 0, {}, {}, 0, {}, SpiClock::div16, SpiMode::mode0, SpiEngine::polled, 0});
    verdict("a zero-length request completes on the spot without the wire", ok);

    // The ceiling clamps a too-fast request.
    verdict("engine re-init with a 400 kHz ceiling", Host::init(clock, 400'000u));
    verdict("the ceiling resolved to CLK_PER/64",
            Host::ceiling_clock() && *Host::ceiling_clock() == SpiClock::div64);
    ChSck::source(S0::SckEvent{});
    SckMeter::init(clock, ChSck{}, TcbClock::div1);
    cli();
    captures = 0;
    min_ticks = 0xFFFF;
    sei();
    (void)run_engine({Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 8, {},
                      SpiClock::div4, SpiMode::mode0, SpiEngine::polled, 0});
    const uint16_t clamped = min_ticks;
    print(serial, "  a CLK_PER/4 request under a 400 kHz ceiling ran at CLK_PER/",
          clamped, crlf);
    verdict("the engine slowed the request to its ceiling", clamped == 64);
    T0::enable_capt_interrupt(false);
    frame_verdict("CLK_PER/4 asked under a 400 kHz ceiling", 64, frame_mc(SpiClock::div4));

    Host::release();
    verdict("the engine's release hands the pins back",
            !Mosi::is_output() && !Sck::is_output());
    Ss::input();
    quiesce();
}

// ---- K: the refusal through the arbiter, in a kernel ----------------------------
// Letter j judges the engine's start() refusing an asynchronous request;
// here the same refusal travels through the arbiter, SpiBus, in a kernel
// turned by hand (Tenuto's step(): this suite runs no kernel of its own).
// One dispatch of a requester posts three requests - polled, ASYNCHRONOUS,
// polled - and each comes back through its own ReplyTo. The witnesses:
// the replies' order and statuses (spi_ok, spi_rejected, spi_ok); the
// refused request's rx keeps its marker; the two polled ones fill theirs
// with the 0xFF a MISO held high shifts in; and the SCK event, counted on
// TCB1, shows exactly the polled requests' edges - two requests of eight
// bytes of eight rising edges each, 2 x 8 x 8 = 128 (letter j's instrument:
// a counter of the SCK event's rising edges, sixteen bits, no wrap below
// 65536), the refused one adding none. Staged on every run: the middle
// request names SpiEngine::dma, which this host has not got (has_dma).
// Every request this host takes ends inside start(), so the kernel needs
// no time to pass: the step loop serves the requester's dispatch, the
// bus's three and the requester's three replies, and finds every queue
// empty. The turns are counted and judged: the requester comes first in
// the kernel's pack, so a reply is served before the next request - one
// turn for the requester's kick, then a request and its reply three times,
// 1 + 3 + 3 = 7. An arbiter that held a request instead of answering it in
// its own dispatch changes the count or leaves a queue unserved; the loop
// stops at sixteen whatever it finds.
namespace kl {

constexpr uint8_t len = 8;
uint8_t rx[3][len];

struct Refuse {};

struct Requester : Fsm<Requester, SpiDone, Refuse> {
    static inline EventQueue<Event, 4, AvrPlatform> queue;
    static inline uint8_t posted = 0;
    static inline uint8_t replies = 0;
    static inline uint8_t order[3] = {};   ///< the replies' statuses, in arrival order
    static void init() {
        posted = 0;
        replies = 0;
        for (uint8_t& o : order) o = 0xEE;
        start(&running);
    }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }

private:
    static Status running(const Event& e) {
        return match(
            e,
            [](const Refuse&) {
                for (uint8_t i = 0; i < 3; ++i) {
                    if (post<Bus>(request(i, i != 1u))) ++posted;
                }
                return handled();
            },
            [](const SpiDone& d) {
                if (replies < 3u) order[replies] = d.status;
                ++replies;
                return handled();
            },
            [](auto) { return unhandled(); });
    }
    static Host::Request request(uint8_t i, bool polled) {
        return Host::Request{Ss::ref(), {}, {}, 0, {}, lend<Lease::reply>(rx[i]), len,
                             reply_to<Requester, SpiDone>(), SpiClock::div16, SpiMode::mode0,
                             polled ? SpiEngine::polled : SpiEngine::dma, 0};
    }
};

using Kernel = Tenuto<AvrPlatform, Requester, Bus>;

}   // namespace kl

void tK_arbiter() {
    print(serial, "K the refusal through the arbiter: polled, asynchronous, polled from one "
                  "dispatch, in a kernel turned by hand", crlf);
    quiesce();
    static_assert(!Host::has_dma);
    verdict("engine init on ALT1", Host::init(clock));
    miso_level(true);
    Ss::set();
    Ss::output();                          // PE3 is the chip select here, as in j
    for (auto& r : kl::rx) {
        for (uint8_t& b : r) b = 0x5A;
    }
    ChSck::source(S0::SckEvent{});
    SckCount::init(ChSck{});
    SckCount::reset();
    kl::Kernel::init_all();
    const bool kicked = post<kl::Requester>(kl::Refuse{});
    uint8_t turns = 0;
    while (turns < 16u && kl::Kernel::step()) ++turns;
    const bool drained = !kl::Kernel::step();
    const uint16_t edges = SckCount::count();
    T1::disable();
    ChSck::off();
    auto all = [](const uint8_t* r, uint8_t v) {
        for (uint8_t k = 0; k < kl::len; ++k) {
            if (r[k] != v) return false;
        }
        return true;
    };
    print(serial, "  ", kl::Requester::posted, " posted, ", kl::Requester::replies, " replies: ",
          kl::Requester::order[0], ", ", kl::Requester::order[1], ", ", kl::Requester::order[2],
          " (spi_ok ", spi_ok, ", spi_rejected ", spi_rejected, ") in ", turns, " turns; SCK edges ",
          edges, " (128); the arbiter turned away ", Bus::rejected_count(), crlf);
    verdict("one dispatch posted three requests and the kernel drained them in 1 + 3 + 3 = 7 turns",
            kicked && kl::Requester::posted == 3u && drained && turns == 7u);
    verdict("the replies came back in order: spi_ok, spi_rejected, spi_ok - the bus carried the next "
            "request after the refusal",
            kl::Requester::replies == 3u && kl::Requester::order[0] == spi_ok &&
                kl::Requester::order[1] == spi_rejected && kl::Requester::order[2] == spi_ok);
    verdict("the refused request's rx keeps its marker, the polled ones read 0xFF",
            all(kl::rx[1], 0x5A) && all(kl::rx[0], 0xFF) && all(kl::rx[2], 0xFF));
    verdict("SCK carried the polled requests alone: 2 x 8 bytes x 8 edges = 128, exactly",
            edges == 128u);
    Host::release();
    Ss::input();
    quiesce();
}

// ---- t: a read the silicon does not take, and the engine through it ---------
//
// The fact (docs/avrxt/spi.md, "A read that empties the FIFO as a byte
// enters it is not taken"): with one byte in the receive FIFO, a DATA read
// made in the cycle the next byte enters it returns the first byte and
// leaves it there, the arrival queues behind it, RXCIF falls, and the next
// read returns the first byte AGAIN. Shown first as the silicon's own
// sweep (MISO held low for the byte in the FIFO and high for the arrival,
// so the repeat is visible as a value), then the engine through it: a
// TCB2 handler of a fixed length, fired at a swept time after each
// request starts, holds the core so that the polled loop resumes at every
// phase of the next arrival - the loop never makes the read that empties
// the FIFO while a byte shifts, so no phase may cost it a byte. Every
// request alternates the MISO level, so a byte read twice or left behind
// shows as a wrong level in the next one. Beside the sweep of the read itself, the
// sweep of the REPAIR READ a cure by RXCIF would make - after a read, RXCIF
// down means read once more and drop it - against the same arrival: the
// phase where that read takes the arriving byte is why the client's runs
// read by count.

using T2 = Tcb<2>;
volatile uint8_t hold_turns = 0;          ///< the TCB2 handler's length, 3-cycle turns

template <uint8_t nops>
[[gnu::always_inline]] inline void spin3(uint8_t cnt) {
    __asm__ __volatile__("1: dec %0\n\tbrne 1b" : "+r"(cnt));
    if constexpr (nops >= 1) __asm__ __volatile__("nop");
    if constexpr (nops >= 2) __asm__ __volatile__("nop");
}

/// The receiver emptied at the resource level, the write-one flags cleared.
void raw_drain() {
    for (uint8_t k = 0; k < 4; ++k) (void)S0::read();
    S0::clear_txc();
    S0::clear_overflow();
}

/// The longest byte the sweeps clock - CLK_PER/16, 6.4 us at 20 MHz - a
/// hundred microseconds for its TXCIF. A byte that never ended leaves the
/// FIFO without it, which the sweep's own verdict reads as a wrong value:
/// the waits in the sweeps drop their answer for that reason.
constexpr uint32_t sweep_wait_us = 100;

/// One byte at the resource level, waited for.
void raw_one(uint8_t v) {
    S0::clear_txc();
    S0::write(v);
    (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // a lost byte: the sweep's verdict
}

struct Untaken {
    uint16_t normal = 0;
    uint16_t repeated = 0;
    uint16_t other = 0;
    uint8_t cnt = 0;
    uint8_t nops = 0;
};

template <uint8_t nops>
void untaken_sweep(uint8_t span, Untaken& u) {
    for (uint8_t cnt = 1; cnt < span; ++cnt) {
        cli();
        raw_drain();
        miso_level(false);
        raw_one(0xFF);                      // A = 0x00 waits in the FIFO
        miso_level(true);
        S0::clear_txc();
        S0::write(0xFF);                    // B = 0xFF on its way
        spin3<nops>(cnt);
        const uint8_t d = S0::read();       // the read under test
        (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
        const uint8_t f = S0::flags();
        const uint8_t r1 = S0::read();
        const uint8_t f1 = S0::flags();
        const uint8_t r2 = S0::read();
        sei();
        if (d == 0x00 && (f & SPI_RXCIF_bm) != 0 && r1 == 0xFF && (f1 & SPI_RXCIF_bm) == 0) {
            ++u.normal;
        } else if (d == 0x00 && (f & SPI_RXCIF_bm) == 0 && r1 == 0x00 && (f1 & SPI_RXCIF_bm) != 0 &&
                   r2 == 0xFF) {
            if (u.repeated == 0) {
                u.cnt = cnt;
                u.nops = nops;
            }
            ++u.repeated;
        } else {
            ++u.other;
        }
    }
}

/// The FIFO left FULL UNDER A LOWERED RXCIF: untaken_sweep's sequence at
/// one phase (`cnt` turns and `nops`), interrupts masked by the caller.
/// True when the read returned A and RXCIF fell behind B's arrival - the
/// state reached.
template <uint8_t nops>
bool untaken_state_at(uint8_t cnt) {
    raw_drain();
    miso_level(false);
    raw_one(0xFF);                          // A = 0x00 waits in the FIFO
    miso_level(true);
    S0::clear_txc();
    S0::write(0xFF);                        // B = 0xFF on its way
    spin3<nops>(cnt);
    const uint8_t d = S0::read();
    (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
    return d == 0x00 && !S0::rxc_flag();
}

/// The state reached at whichever phase this function's own code puts the
/// read on (a cycle off untaken_sweep's, which is another instruction
/// sequence): every phase of `span` tried in order until one reaches it.
bool untaken_state(uint8_t span) {
    for (uint8_t cnt = 1; cnt < span; ++cnt) {
        if (untaken_state_at<0>(cnt) || untaken_state_at<1>(cnt) || untaken_state_at<2>(cnt)) {
            return true;
        }
    }
    return false;
}

struct Repair {
    uint16_t kept = 0;        ///< the arrival read once, after the sequence
    uint16_t lost = 0;        ///< nothing left: the repair read took the arrival
    uint16_t doubled = 0;     ///< the first byte left behind as well
    uint16_t other = 0;
    uint16_t repaired = 0;    ///< samples whose flag test made the repair read
    uint16_t repair_new = 0;  ///< of those, the repair read returned the arrival
    uint8_t cnt = 0;          ///< the first phase that lost
    uint8_t nops = 0;
};

/// THE REPAIR READ against an arrival: one byte held, the next on its
/// way, and at each phase of its arrival the sequence a cure by RXCIF
/// would run - a read, the flag tested, and when RXCIF is down one more
/// read whose byte is dropped. Kept is right whatever the phase; lost is
/// the arrival taken by the repair read and dropped with it.
template <uint8_t nops>
void repair_sweep(uint8_t span, Repair& u) {
    for (uint8_t cnt = 1; cnt < span; ++cnt) {
        cli();
        raw_drain();
        miso_level(false);
        raw_one(0xFF);                      // A = 0x00 waits in the FIFO
        miso_level(true);
        S0::clear_txc();
        S0::write(0xFF);                    // B = 0xFF on its way
        spin3<nops>(cnt);
        const uint8_t v = S0::read();       // the read
        const uint8_t f = S0::flags();      // the flag test
        uint8_t r = 0x55;
        const bool rep = (f & SPI_RXCIF_bm) == 0;
        if (rep) r = S0::read();            // the repair read, dropped
        (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
        uint8_t left[3] = {0x55, 0x55, 0x55};
        uint8_t n = 0;
        while (S0::rxc_flag() && n < 3) left[n++] = S0::read();
        sei();
        if (rep) {
            ++u.repaired;
            if (r == 0xFF) ++u.repair_new;
        }
        if (v == 0x00 && n == 1 && left[0] == 0xFF) {
            ++u.kept;
        } else if (v == 0x00 && n == 0) {
            if (u.lost == 0) {
                u.cnt = cnt;
                u.nops = nops;
            }
            ++u.lost;
        } else if (n >= 2 || (n == 1 && left[0] == 0x00)) {
            ++u.doubled;
        } else {
            ++u.other;
        }
    }
}

/// Two bytes held, a third on its way, a read at each phase of its
/// arrival: true when every read was taken (the first byte, then the
/// second and the third by RXCIF).
template <uint8_t nops>
void two_held_sweep(uint8_t span, uint16_t& taken, uint16_t& other) {
    for (uint8_t cnt = 1; cnt < span; ++cnt) {
        cli();
        raw_drain();
        miso_level(false);
        raw_one(0xFF);                      // A0 = 0x00
        raw_one(0xFF);                      // A1 = 0x00
        miso_level(true);
        S0::clear_txc();
        S0::write(0xFF);                    // B = 0xFF on its way
        spin3<nops>(cnt);
        const uint8_t d = S0::read();       // two in the FIFO: one stays
        (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
        uint8_t v[3] = {0x55, 0x55, 0x55};
        uint8_t n = 0;
        while (S0::rxc_flag() && n < 3) v[n++] = S0::read();
        const bool ovf = S0::overflow_flag();
        sei();
        if (d == 0x00 && n == 2 && v[0] == 0x00 && v[1] == 0xFF && !ovf) ++taken;
        else ++other;
    }
}

/// One byte (or two, the second into the buffer) written, a flags read
/// and a DATA read right behind it at each phase of the arrival. Counts
/// the samples whose flags said the byte had arrived (TXCIF, or DREIF
/// with two written) and whose read found nothing yet.
template <uint8_t nops>
void flag_sweep(bool two, uint8_t span, uint16_t& claimed, uint16_t& early) {
    for (uint8_t cnt = 1; cnt < span; ++cnt) {
        cli();
        raw_drain();
        S0::clear_txc();
        S0::write(0xFF);                    // A, the shifter
        if (two) S0::write(0xFF);           // B, the buffer
        spin3<nops>(cnt);
        const uint8_t f = S0::flags();
        (void)S0::read();
        (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
        uint8_t after = 0;
        while (S0::rxc_flag() && after < 3) {
            (void)S0::read();
            ++after;
        }
        sei();
        // A read made before A arrived leaves A to be read after it.
        const bool claims = two ? (f & (SPI_DREIF_bm | SPI_TXCIF_bm)) != 0 : (f & SPI_TXCIF_bm) != 0;
        const uint8_t expected = two ? 1 : 0;
        if (claims) {
            ++claimed;
            if (after > expected) ++early;
        }
    }
}

struct Swept {
    uint16_t runs = 0;
    uint16_t completed = 0;
    uint16_t exact = 0;
    uint16_t clean = 0;
};

/// 16 bytes full duplex at CLK_PER/16 under the TCB2 handler fired at C.
void swept_request(uint16_t C, bool level, Swept& w) {
    static uint8_t out[16];
    for (uint8_t i = 0; i < 16; ++i) out[i] = 0xFF;   // a constant MOSI: immune to coupling
    static uint8_t in[16];
    for (uint8_t i = 0; i < 16; ++i) in[i] = level ? 0x00 : 0xFF;
    miso_level(level);
    T2::init({.mode = TcbMode::periodic, .clock = TcbClock::div1, .compare = C});
    T2::enable_capt_interrupt(true);
    const bool ok = run_engine({{}, {}, {}, 0, lend<Lease::reply>(static_cast<const uint8_t*>(out)),
                                lend<Lease::reply>(static_cast<uint8_t*>(in)), 16, {},
                                SpiClock::div16, SpiMode::mode0, SpiEngine::polled, 0});
    T2::enable_capt_interrupt(false);
    T2::disable();
    bool exact = true;
    for (uint8_t i = 0; i < 16; ++i) exact = exact && in[i] == (level ? 0xFF : 0x00);
    ++w.runs;
    if (ok) ++w.completed;
    if (exact) ++w.exact;
    if ((S0::flags() & (SPI_RXCIF_bm | SPI_BUFOVF_bm)) == 0) ++w.clean;
}

void tt_untaken() {
    print(serial, "t a read that empties the FIFO as a byte enters it is not taken: the "
                  "silicon's sweep, then the engine through it", crlf);
    quiesce();
    verdict("engine init on ALT1", Host::init(clock));

    for (const SpiClock c : {SpiClock::div4, SpiClock::div16}) {
        Host::prime(SpiMode::mode0, c);
        const uint8_t span = c == SpiClock::div4 ? 40 : 120;
        Untaken u;
        untaken_sweep<0>(span, u);
        untaken_sweep<1>(span, u);
        untaken_sweep<2>(span, u);
        print(serial, "  CLK_PER/", spi_division(c), ": one byte held, a read at each of ",
              u.normal + u.repeated + u.other, " phases of the next arrival - taken ", u.normal,
              ", returned again with RXCIF down ", u.repeated, " (spin ", u.cnt, " + ", u.nops,
              " nops), other ", u.other, crlf);
        verdict("the read in the arrival's cycle returns its byte again and drops RXCIF, at one phase",
                u.repeated == 1 && u.other == 0);
        Repair p;
        repair_sweep<0>(span, p);
        repair_sweep<1>(span, p);
        repair_sweep<2>(span, p);
        print(serial, "  CLK_PER/", spi_division(c), ": the repair read (RXCIF down after a read: "
                      "read once more, drop it) at each of ",
              p.kept + p.lost + p.doubled + p.other, " phases of the next arrival - kept ", p.kept,
              ", LOST ", p.lost, " (first at spin ", p.cnt, " + ", p.nops, " nops), doubled ",
              p.doubled, ", other ", p.other, "; repair reads ", p.repaired, ", of them returning the arrival ",
              p.repair_new, crlf);
        // The finding the client's runs are built on (avrxt/spi.hpp): a cure
        // by RXCIF is no cure - an arrival between the flag test and the
        // second read is taken by that read and dropped with it.
        verdict("the repair read takes an arrival and drops it, at a phase: RXCIF cannot pace a cure",
                p.lost != 0 && p.lost == p.repair_new && p.doubled == 0 && p.other == 0);
    }

    // What the engine's reads rest on, at every phase too.
    uint16_t taken = 0, other = 0, claimed = 0, early = 0;
    for (const SpiClock c : {SpiClock::div4, SpiClock::div16}) {
        Host::prime(SpiMode::mode0, c);
        const uint8_t span = c == SpiClock::div4 ? 40 : 120;
        two_held_sweep<0>(span, taken, other);
        two_held_sweep<1>(span, taken, other);
        two_held_sweep<2>(span, taken, other);
        for (const bool two : {false, true}) {
            flag_sweep<0>(two, span, claimed, early);
            flag_sweep<1>(two, span, claimed, early);
            flag_sweep<2>(two, span, claimed, early);
        }
    }
    print(serial, "  two bytes held, a read at each of ", taken + other,
          " phases of the third's arrival: taken ", taken, ", other ", other, crlf);
    verdict("a read that leaves a byte in the FIFO is taken at every phase", other == 0);
    print(serial, "  a flags read and a DATA read behind it at every phase: ", claimed,
          " samples saw DREIF (two written) or TXCIF, ", early, " of them read before the byte", crlf);
    verdict("DREIF or TXCIF seen: the byte is in the FIFO for the next load", claimed != 0 && early == 0);

    uint8_t held_ok = 0;
    for (const SpiClock c : {SpiClock::div2, SpiClock::div4, SpiClock::div16}) {
        Host::prime(SpiMode::mode0, c);
        for (uint8_t t = 0; t < 8; ++t) {
            cli();
            raw_drain();
            miso_level(false);
            raw_one(0xFF);                  // 0x00
            raw_one(0xFF);                  // 0x00
            miso_level(true);
            raw_one(0xFF);                  // 0xFF, held in the shifter behind a full FIFO
            S0::clear_txc();
            const uint8_t first = S0::read();
            S0::write(0xFF);                // a transfer starts right behind the read
            (void)wait_us([] { return S0::txc_flag(); }, sweep_wait_us);   // see sweep_wait_us
            uint8_t v[4] = {0x55, 0x55, 0x55, 0x55};
            uint8_t n = 0;
            while (S0::rxc_flag() && n < 4) v[n++] = S0::read();
            const bool ovf = S0::overflow_flag();
            sei();
            if (first == 0x00 && n == 3 && v[0] == 0x00 && v[1] == 0xFF && v[2] == 0xFF && !ovf) ++held_ok;
        }
    }
    print(serial, "  three received unread (the FIFO full, one held in the shifter), a read and a "
                  "write right behind it, CLK_PER/2, /4, /16: all three kept, BUFOVF clear, in ",
          held_ok, " of 24", crlf);
    verdict("a byte held behind a full FIFO enters it before the next write's transfer", held_ok == 24);

    uint8_t empty_ok = 0;
    uint8_t stale = 0;
    Host::prime(SpiMode::mode0, SpiClock::div16);
    for (uint8_t t = 0; t < 16; ++t) {
        cli();
        raw_drain();
        miso_level(false);
        raw_one(0xFF);
        (void)S0::read();                   // the FIFO empty, the last byte read 0x00
        miso_level(true);
        stale = S0::read();                 // a read of the empty FIFO
        const bool quiet = !S0::rxc_flag();
        raw_one(0xFF);
        const bool up = S0::rxc_flag();
        const uint8_t v = S0::read();
        const bool down = !S0::rxc_flag();
        sei();
        if (quiet && up && v == 0xFF && down) ++empty_ok;
    }
    print(serial, "  a read of the empty FIFO returns ", hex(stale),
          " (the last byte read); the next byte raises RXCIF and is read alone, in ", empty_ok,
          " of 16", crlf);
    verdict("a read of the empty FIFO changes nothing after it", empty_ok == 16);

    // The resource's init() stores one to RXCIF: over a byte in the FIFO.
    uint8_t store_ok = 0;
    for (uint8_t t = 0; t < 16; ++t) {
        cli();
        raw_drain();
        raw_one(0xFF);                      // one byte in the FIFO, RXCIF up
        S0::clear_rxc();
        const bool dropped = !S0::rxc_flag();
        raw_one(0xFF);                      // the next one arrives
        const bool still = !S0::rxc_flag();
        (void)S0::read();                   // with the flag down
        const bool back = S0::rxc_flag();
        (void)S0::read();
        const bool empty = !S0::rxc_flag();
        sei();
        if (dropped && still && back && empty) ++store_ok;
    }
    print(serial, "  a one stored to RXCIF over a byte in the FIFO: the flag falls, stays down "
                  "through the next arrival, and the first read brings it back for the second byte, in ",
          store_ok, " of 16", crlf);
    verdict("a store of one to RXCIF drops the flag and leaves the bytes", store_ok == 16);

    bool level = false;
    {
        Swept w;
        for (const uint8_t hold : {16, 18, 20, 22, 24, 26}) {
            hold_turns = hold;
            for (uint16_t C = 100; C < 700; ++C) {
                level = !level;
                swept_request(C, level, w);
            }
        }
        print(serial, "  polled 16 bytes at CLK_PER/16 under a held core, ", w.runs,
              " runs: completed ", w.completed, ", every byte the level MISO held ", w.exact,
              ", receiver empty after ", w.clean, crlf);
        verdict("every polled request completed", w.completed == w.runs);
        verdict("and read every byte once, none left behind", w.exact == w.runs && w.clean == w.runs);
    }

    // THE ENGINE'S TWO VERBS EMPTY THAT FIFO. The untaken read at its phase
    // of CLK_PER/16 leaves the FIFO FULL UNDER A LOWERED RXCIF (A = 0x00
    // and B = 0xFF kept, the flag down); a probe then clocks one byte with
    // MISO high and reads once: 0xFF and the FIFO empty behind it when the
    // FIFO had been emptied, A's 0x00 when it had not (the control).
    uint8_t reached = 0, stale_kept = 0, by_init = 0, by_recover = 0;
    for (uint8_t t = 0; t < 8; ++t) {
        for (uint8_t verb = 0; verb < 3; ++verb) {   // none (the control), init(), recover()
            (void)Host::init(clock);
            Host::prime(SpiMode::mode0, SpiClock::div16);
            cli();
            const bool state = untaken_state(120);
            if (verb == 1) (void)Host::init(clock);
            if (verb == 2) Host::recover();
            Host::prime(SpiMode::mode0, SpiClock::div16);
            miso_level(true);
            raw_one(0xFF);
            const uint8_t v = S0::read();
            const bool empty = !S0::rxc_flag();
            sei();
            if (state) ++reached;
            if (verb == 0 && state && v == 0x00) ++stale_kept;
            if (verb == 1 && state && v == 0xFF && empty) ++by_init;
            if (verb == 2 && state && v == 0xFF && empty) ++by_recover;
        }
    }
    print(serial, "  the FIFO full under a lowered RXCIF reached in ", reached, " of 24 tries; the "
                  "probe read the stale byte with no verb in ", stale_kept, " of 8, a fresh one "
                  "alone after init() in ", by_init, " of 8, after recover() in ", by_recover,
          " of 8", crlf);
    verdict("the untaken read leaves the FIFO full under a lowered RXCIF, and a probe reads the "
            "stale byte first (the control)",
            reached == 24 && stale_kept == 8);
    verdict("SpiHost::init() empties it", by_init == 8);
    verdict("SpiHost::recover() empties it", by_recover == 8);

    (void)Host::init(clock);
    verdict("and the engine runs a request after them",
            run_engine({{}, {}, {}, 0, {}, lend<Lease::reply>(eng_rx), 8, {}, SpiClock::div16,
                        SpiMode::mode0, SpiEngine::polled, 0}));
    quiesce();
}

// ==============================================================================
//  THE TWO-BOARD HALF (k .. s, `y`): the far board runs `spi_peer`, driven IN
//  BAND over the very bus under test - the protocol is src/apps/spi_link.hpp.
//  The command channel is SPI mode 0, MSb first, CLK_PER/32, with PE3 as a
//  plain GPIO chip select (this end runs with SSD set, so the peripheral
//  leaves the pin alone). One exchange is three phases: the command frame in
//  ONE select window, a settling pause while the peer prepares its answer,
//  then a second window in which this end clocks dummies until its own
//  decoder is satisfied. Every action carries a byte count and a millisecond
//  deadline after which the peer restores its dark command-mode client by
//  itself, so a test that loses the thread recovers by retrying.
//
//  These tests NEVER drive PE0, PE1 or PE2 from PORT and never call
//  miso_level(): the other board is on the far end of all four wires.
// ==============================================================================

const uint8_t no_payload[1] = {0};
spilink::Decoder dec;
bool link_quiet = false;              ///< suppress the failure dump while probing

/// The command channel's division, and the one place it is named.
constexpr SpiClock command_clock = SpiClock::div32;
static_assert(spi_division(command_clock) == spilink::command_division,
              "the command channel's SpiClock and spi_link.hpp must agree");

SpiMode mode_of(uint8_t m) {
    switch (m & 0x03u) {
        case 1: return SpiMode::mode1;
        case 2: return SpiMode::mode2;
        case 3: return SpiMode::mode3;
        default: return SpiMode::mode0;
    }
}

/// The inter-byte pause that lets the peer's polled loop turn a byte
/// around, and the pause between two select windows. Both are timed off
/// the CONSTEXPR 24 MHz clock, so a commit to 12 MHz makes them twice as
/// long in real time - slower, never shorter.
void gap() { delay_us(clock, spilink::gap_us); }
void settle() { delay_us(clock, static_cast<uint32_t>(spilink::settle_ms) * 1000u); }

void cs_assert() { Ss::clear(); }
void cs_release() { Ss::set(); }

/// SPI0 as the command channel's host, and PE3 as its chip select.
bool link_command_mode() {
    Ss::invert(false);
    Ss::pull(PinPull::none);
    Ss::set();
    Ss::output();
    const bool ok = S0::init({.route = SpiRoute::alt1,
                              .role = SpiRole::host,
                              .mode = SpiMode::mode0,
                              .clock = command_clock,
                              .client_select_disable = true});
    dec.reset();
    return ok;
}

void put_link(uint8_t b) {
    (void)S0::transfer(b, 200'000u);
    gap();
}

void send_frame(spilink::Op op, const uint8_t* p, uint8_t len) {
    cs_assert();
    gap();
    spilink::write_frame(put_link, op, p, len);
    cs_release();
}

uint8_t raw_seen[16];
uint8_t raw_n = 0;

/// One answer window: dummies at the command pace until the decoder is
/// satisfied or the budget runs out. What was clocked is kept for the
/// failure dump - "the peer said nothing" and "the peer said something
/// this end could not parse" are different faults.
bool recv_frame(spilink::Frame& out) {
    dec.reset();
    raw_n = 0;
    bool got = false;
    cs_assert();
    gap();
    for (uint16_t i = 0; i < spilink::answer_bytes; ++i) {
        const auto v = S0::transfer(0x00, 200'000u);
        gap();
        if (!v) break;
        if (raw_n < 16) raw_seen[raw_n++] = *v;
        if (dec.feed(*v) == spilink::Decoder::Result::frame) {
            out = dec.frame();
            got = true;
            break;
        }
    }
    cs_release();
    return got;
}

bool command_once(spilink::Op op, const uint8_t* p, uint8_t len) {
    send_frame(op, p, len);
    settle();
    spilink::Frame f;
    if (!recv_frame(f)) return false;
    return f.op == spilink::Op::ack && f.len == 2 && f.data[0] == spilink::byte_of(op);
}

/// The recovery guarantee in action: three attempts, each separated by
/// longer than the peer's own answer-window bound, so a peer that was
/// serving into nothing is certainly dark again before the retry.
bool command(spilink::Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    uint8_t first_n = 0;
    uint8_t first_seen[16];
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len)) return true;
        if (k == 0) {
            first_n = raw_n;
            for (uint8_t i = 0; i < raw_n; ++i) first_seen[i] = raw_seen[i];
        }
        (void)link_command_mode();
        delay_us(clock, 400'000u);
    }
    if (link_quiet) return false;
    print(serial, "    LINK FAILURE op ", hex(spilink::byte_of(op)),
          ": the first answer window carried");
    if (first_n == 0) print(serial, " nothing");
    for (uint8_t i = 0; i < first_n; ++i) print(serial, " ", hex(first_seen[i]));
    print(serial, crlf, "      the peer board must be running `spi_peer`; its console '0' forces "
                        "the dark client back.", crlf);
    (void)link_command_mode();
    return false;
}

bool query(spilink::Op op, spilink::Frame& data) {
    if (!command(op)) return false;
    settle();
    return recv_frame(data);
}

bool peer_ident(spilink::Ident& d) {
    spilink::Frame f;
    if (!query(spilink::Op::ident, f) || f.op != spilink::Op::ident_data ||
        f.len != spilink::ident_size) {
        return false;
    }
    d = spilink::get_ident(f.data);
    return true;
}

/// Ask for the report of the last action. The caller has already given
/// the peer's bound time to expire.
bool peer_report(spilink::Report& r) {
    (void)link_command_mode();
    for (uint8_t k = 0; k < 4; ++k) {
        spilink::Frame f;
        if (query(spilink::Op::report, f) && f.op == spilink::Op::report_data &&
            f.len == spilink::report_size) {
            r = spilink::get_report(f.data);
            return true;
        }
        delay_us(clock, 60'000u);
    }
    return false;
}

bool peer_act(spilink::Op op, const spilink::Params& a) {
    uint8_t p[spilink::params_size];
    spilink::put_params(p, a);
    if (!command(op, p, spilink::params_size)) return false;
    settle();
    return true;
}

/// Which implementation the peer is: Ident::version's high byte
/// (spi_link.hpp), learnt by every ensure_link() - 0 until a peer has
/// answered ident.
uint8_t peer_arch = 0;

/// Is the peer the avrxt spi_peer? Several verdicts of this half are
/// facts about an AVR128DB CLIENT (its buffering regimes, its CLK_PER/6
/// ceiling, its loss semantics, its self-selected client): drawn against
/// that peer, printed and not judged against another - whose own suite
/// draws them where this board is the instrument (test_samc_spi h).
bool peer_avr() { return peer_arch == spilink::peer_avrxt; }

bool ensure_link() {
    link_quiet = true;
    (void)link_command_mode();
    for (uint8_t k = 0; k < 3; ++k) {
        if (command(spilink::Op::ping)) {
            link_quiet = false;
            spilink::Ident d{};
            peer_arch = peer_ident(d) ? spilink::peer_kind(d.version) : 0u;
            return true;
        }
    }
    link_quiet = false;
    print(serial, "  the peer did not answer. The peer board must be running `spi_peer`; its "
                  "console '0' forces it back to the dark client.", crlf);
    return false;
}

// ---- the exchange, the workhorse of this half ---------------------------------

struct Exchange {
    spilink::Cfg cfg{};                     ///< what the CLIENT becomes
    SpiMode host_mode = SpiMode::mode0;     ///< and what THIS end runs
    bool host_lsb = false;
    SpiClock rate = SpiClock::div32;
    uint16_t count = 8;
    uint8_t seed_a = 0x13;
    uint8_t seed_b = 0x57;
    uint8_t pattern = spilink::pattern_prbs;
    uint8_t flags = 0;
    uint16_t ms = 250;
};

constexpr uint8_t max_exchange = 16;
uint8_t xrx[max_exchange];

/// Command an exchange, then be the host of it. The rx bytes land in
/// `xrx`; what they SHOULD be is verify_rx's business, because the
/// answer's alignment depends on the client's buffering regime.
bool do_exchange(const Exchange& e) {
    spilink::Params a{};
    a.cfg = e.cfg;
    a.count = e.count;
    a.ms = e.ms;
    a.seed_a = e.seed_a;
    a.seed_b = e.seed_b;
    a.pattern = e.pattern;
    a.flags = e.flags;
    // A bit-order mismatch is not a shrug: told about it, the client
    // checks the exact bit-reverse of what this end sent, and this end
    // checks the exact bit-reverse of what the client answered.
    if (e.host_lsb != (e.cfg.dord != 0)) a.flags |= spilink::flag_expect_reversed;
    if (!peer_act(spilink::Op::exchange, a)) return false;
    if (!S0::init({.route = SpiRoute::alt1,
                   .role = SpiRole::host,
                   .mode = e.host_mode,
                   .clock = e.rate,
                   .lsb_first = e.host_lsb,
                   .client_select_disable = true})) {
        return false;
    }
    Ss::set();
    Ss::output();
    settle();
    for (uint8_t i = 0; i < max_exchange; ++i) xrx[i] = 0xEE;
    spilink::Stream out(e.pattern, e.seed_a);
    cs_assert();
    gap();
    for (uint16_t i = 0; i < e.count && i < max_exchange; ++i) {
        const auto v = S0::transfer(out.next(), 200'000u);
        xrx[i] = v ? *v : 0xEE;
        gap();
    }
    cs_release();
    (void)link_command_mode();
    return true;
}

struct Verify {
    uint16_t mism = 0;
    uint8_t idx = 0xFF;
    uint8_t got = 0;
    uint8_t exp = 0;
    uint8_t dummy = 0;
    bool leads = false;    ///< buffer mode without BUFWR: a dummy comes first
};

/// The read-back against ONE alignment: from the first byte, or one
/// place late behind a leading dummy.
Verify verify_as(const Exchange& e, bool leads) {
    Verify v{};
    const bool reversed = e.host_lsb != (e.cfg.dord != 0);
    v.leads = leads;
    if (v.leads) v.dummy = xrx[0];
    for (uint16_t i = v.leads ? 1u : 0u; i < e.count && i < max_exchange; ++i) {
        uint8_t exp = spilink::pattern_value(
            e.pattern, e.seed_b, v.leads ? static_cast<uint16_t>(i - 1) : i);
        if (reversed) exp = spilink::bit_reverse(exp);
        if (xrx[i] != exp) {
            if (v.mism == 0) {
                v.idx = static_cast<uint8_t>(i);
                v.got = xrx[i];
                v.exp = exp;
            }
            ++v.mism;
        }
    }
    return v;
}

/// What the host read back, against what the client's regime says it
/// should be. In buffer mode WITHOUT BUFWR the client's first write went
/// into the transmit buffer and the shift register's leftover leads, so
/// byte 0 is a DUMMY - measured, never assumed - and the answer stream
/// is one place late. That is spi_link.hpp's table, the AVR client's;
/// against any other peer, normal and buffer are a MAPPING of that
/// peer's own (the table's closing paragraph), so the alignment is
/// MEASURED: the stream from the first byte if it matches there, else
/// behind a dummy if it matches there, else whichever is closer - a
/// broken exchange stays broken under both.
Verify verify_rx(const Exchange& e) {
    if (peer_avr() || e.cfg.regime == spilink::regime_buffer_wait) {
        return verify_as(e, e.cfg.regime == spilink::regime_buffer);
    }
    const Verify first = verify_as(e, false);
    const Verify behind = verify_as(e, true);
    if (first.mism == 0) return first;
    if (behind.mism == 0) return behind;
    return behind.mism < first.mism ? behind : first;
}

/// An exchange plus its report, judged: exact in BOTH directions.
bool exchange_exact(const Exchange& e, Verify& v, spilink::Report& r) {
    const bool ran = do_exchange(e);
    const bool rep = ran && peer_report(r);
    v = verify_rx(e);
    return ran && rep && v.mism == 0 && r.mism == 0 && r.count == e.count;
}

/// Everything a failed exchange knows: the two mismatch counts, the
/// first offender each end saw, and the whole byte row this end read
/// against the row the client's regime says it should have read.
void dump_exchange(const Exchange& e, const Verify& v, const spilink::Report& r) {
    print(serial, "    host mism=", v.mism, " (first idx ", v.idx, " got ", hex(v.got),
          " exp ", hex(v.exp), "), client count=", r.count, " mism=", r.mism,
          " (first idx ", r.idx, " got ", hex(r.got), " exp ", hex(r.exp),
          ") flags=", hex(r.flags), crlf);
    const bool reversed = e.host_lsb != (e.cfg.dord != 0);
    print(serial, "    read:");
    for (uint16_t i = 0; i < e.count && i < max_exchange; ++i) {
        print(serial, " ", hex(xrx[i]));
    }
    print(serial, crlf, "    want:");
    for (uint16_t i = 0; i < e.count && i < max_exchange; ++i) {
        if (v.leads && i == 0) {
            print(serial, " --");
            continue;
        }
        uint8_t exp = spilink::pattern_value(
            e.pattern, e.seed_b, v.leads ? static_cast<uint16_t>(i - 1) : i);
        if (reversed) exp = spilink::bit_reverse(exp);
        print(serial, " ", hex(exp));
    }
    print(serial, crlf);
}

// ---- k: the bring-up ------------------------------------------------------------

/// Is `label` (an Ident's NUL-padded USERROW label) this board's own id?
bool same_board(const char* label, std::string_view mine) {
    uint8_t n = 0;
    while (n < 8 && label[n] != 0) ++n;
    if (n != mine.size()) return false;
    for (uint8_t i = 0; i < n; ++i) {
        if (label[i] != mine[i]) return false;
    }
    return true;
}


void tk_bringup() {
    print(serial, "k two boards: the command channel over SPI0 ALT1, the peer's identity, "
                  "the nak and the recovery", crlf);
    quiesce();
    const bool up = ensure_link();
    verdict("the peer answers a ping", up);
    if (!up) return;

    spilink::Ident d{};
    const bool got = peer_ident(d);
    char label[9] = {};
    for (uint8_t i = 0; i < 8; ++i) label[i] = d.label[i];
    print(serial, "  peer: label='", label, "' xtal=", d.xtal, " sanity=", hex(d.sanity),
          " fw=", hex(d.version), crlf);
    verdict("ident comes back", got);
    verdict("the sanity byte names spi_peer", got && d.sanity == spilink::ident_sanity);
    // A SECOND CHIP, not a name: the label is a USERROW id like this
    // board's own, and the half needs only that it is NOT this board -
    // which board sits where is the manifest's, never the firmware's.
    verdict("the peer names a board, and not this one",
            got && label[0] != 0 && !same_board(label, board_id()));
    // The peer's crystal is its board's premise, not this one's: a peer
    // that reports none is a skip, never a failure of this suite.
    if (got && d.xtal == 0) {
        bench.skip("the peer's crystal: it reports none, its rates come from its RC oscillator");
    } else {
        verdict("the peer's 24 MHz crystal started", got && d.xtal == 1);
    }

    // A frame with an op the protocol knows and a checksum that does
    // not match: nak'ed by name, and the channel usable straight after.
    const uint8_t op_byte = spilink::byte_of(spilink::Op::ping);
    const uint8_t good = spilink::checksum(op_byte, 0, no_payload);
    cs_assert();
    gap();
    put_link(spilink::magic);
    put_link(op_byte);
    put_link(0);
    put_link(static_cast<uint8_t>(good ^ 0xFFu));
    cs_release();
    settle();
    spilink::Frame nf;
    const bool nak = recv_frame(nf) && nf.op == spilink::Op::nak && nf.len == 2 &&
                     nf.data[0] == op_byte;
    verdict("a frame with a broken checksum is nak'ed by name", nak);
    verdict("and the channel still works right afterwards", command(spilink::Op::ping));

    // A frame that stops half way: the peer's reassembly must time out
    // on the quiet wire instead of eating the next command.
    cs_assert();
    gap();
    put_link(spilink::magic);
    put_link(spilink::byte_of(spilink::Op::ident));
    cs_release();
    delay_us(clock, 200'000u);
    verdict("a truncated frame does not eat the next command",
            command(spilink::Op::ping));
    quiesce();
}

// ---- l: the client matrix -------------------------------------------------------

const char* const regime_name[3] = {"normal", "buffer", "buffer+BUFWR"};
const char* const combo_name[8] = {"mode 0 MSb, ", "mode 0 LSb, ", "mode 1 MSb, ",
                                   "mode 1 LSb, ", "mode 2 MSb, ", "mode 2 LSb, ",
                                   "mode 3 MSb, ", "mode 3 LSb, "};

void tl_matrix() {
    print(serial, "l the client matrix: 4 transfer modes x 2 bit orders x 3 buffering "
                  "regimes at CLK_PER/32, exact BOTH ways", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    uint8_t dummy_seen = 0;
    uint8_t dummy_n = 0;
    uint8_t dummy_nonzero = 0;
    uint8_t led[3] = {};                  ///< per regime: combinations a dummy led
    for (uint8_t m = 0; m < 4; ++m) {
        for (uint8_t dord = 0; dord < 2; ++dord) {
            for (uint8_t reg = 0; reg < 3; ++reg) {
                Exchange e{};
                e.cfg.mode = m;
                e.cfg.dord = dord;
                e.cfg.regime = reg;
                e.host_mode = mode_of(m);
                e.host_lsb = dord != 0;
                e.count = 8;
                e.seed_a = static_cast<uint8_t>(0x11 + m * 16 + dord * 5 + reg);
                e.seed_b = static_cast<uint8_t>(0x83 + m * 16 + dord * 5 + reg);
                Verify v{};
                spilink::Report r{};
                const bool ok = exchange_exact(e, v, r);
                if (v.leads) {
                    dummy_seen = v.dummy;
                    ++dummy_n;
                    ++led[reg];
                    if (v.dummy != 0) ++dummy_nonzero;
                }
                if (!ok) dump_exchange(e, v, r);
                verdict(combo_name[m * 2 + dord], regime_name[reg], ok);
            }
        }
    }
    if (!peer_avr()) {
        // Not an AVR client: its regimes are a mapping (spi_link.hpp's
        // table), and what arrived is the measurement, printed - the
        // AVR client's alignment is judged where an AVR is the peer
        // (test_samc_spi h).
        print(serial, "  the peer (kind ", hex(peer_arch), ") MEASURED: a dummy led ",
              led[0], " of 8 normal, ", led[1], " of 8 buffer, ", led[2],
              " of 8 buffer+BUFWR combinations; ", dummy_nonzero,
              " of those dummies non-zero, the last ", hex(dummy_seen), crlf);
        quiesce();
        return;
    }
    print(serial, "  FINDING: in buffer mode WITHOUT BUFWR the answer stream is led by a "
                  "DUMMY byte - the shift register's leftover. Over the ", dummy_n,
          " combinations that used the regime, ", dummy_nonzero,
          " were non-zero; the last one measured was ", hex(dummy_seen),
          " (a fresh init leaves the shifter clear)", crlf);
    verdict("the leading dummy is the shift register a fresh init cleared",
            dummy_n == 8 && dummy_nonzero == 0);
    quiesce();
}

// ---- m: the rates, and the client's ceiling -------------------------------------

struct RateCase {
    SpiClock c;
    const char* name;
};

void tm_rates() {
    print(serial, "m the rates against a real client: inside the CLK_PER/6 ceiling, and "
                  "above it", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    static const RateCase inside[5] = {
        {SpiClock::div8, at24 ? "CLK_PER/8 (3 MHz)" : "CLK_PER/8 (2.5 MHz)"},
        {SpiClock::div16, at24 ? "CLK_PER/16 (1.5 MHz)" : "CLK_PER/16 (1.25 MHz)"},
        {SpiClock::div32, at24 ? "CLK_PER/32 (750 kHz)" : "CLK_PER/32 (625 kHz)"},
        {SpiClock::div64, at24 ? "CLK_PER/64 (375 kHz)" : "CLK_PER/64 (312.5 kHz)"},
        {SpiClock::div128, at24 ? "CLK_PER/128 (187.5 kHz)" : "CLK_PER/128 (156.25 kHz)"}};
    // CLK_PER/8 is inside an AVR client's ceiling, and inside a SAM C21
    // client's too: measured exact both ways in every run against that
    // peer (and to 6 MHz, docs/samc21/spi.md), so all five rungs are
    // judged against either peer. A client of any other silicon has its
    // own ceiling, and against it the top rung is printed.
    for (const RateCase& rc : inside) {
        Exchange e{};
        e.rate = rc.c;
        e.count = 12;
        e.seed_a = 0x21;
        e.seed_b = 0x9B;
        Verify v{};
        spilink::Report r{};
        const bool ok = exchange_exact(e, v, r);
        if (!ok) dump_exchange(e, v, r);
        if (rc.c == SpiClock::div8 && !peer_avr() && peer_arch != spilink::peer_samc21) {
            print(serial, "  the peer (kind ", hex(peer_arch), ") at ", rc.name, ": ",
                  ok ? "exact both ways" : "NOT exact", ", host mism=", v.mism,
                  " client mism=", r.mism, " count=", r.count, crlf);
            continue;
        }
        verdict("exact at ", rc.name, ok);
    }

    // The client's ceiling is CLK_PER/6 = 4 MHz on a 24 MHz peer
    // (errata clarification 3.7.3). Above it the bytes must be
    // corrupted, and this has to SEE the corruption: a test that cannot
    // observe its own failure signal passes vacuously. That is a fact
    // about an AVR client, judged against one; another peer's figures are
    // printed (and the AVR's ceiling judged in test_samc_spi h).
    static const RateCase above[2] = {
        {SpiClock::div4, at24 ? "CLK_PER/4 (6 MHz)" : "CLK_PER/4 (5 MHz)"},
        {SpiClock::div2, at24 ? "CLK_PER/2 (12 MHz)" : "CLK_PER/2 (10 MHz)"}};
    for (const RateCase& rc : above) {
        Exchange e{};
        e.rate = rc.c;
        e.count = 12;
        e.seed_a = 0x35;
        e.seed_b = 0xC7;
        Verify v{};
        spilink::Report r{};
        const bool ran = do_exchange(e);
        const bool rep = ran && peer_report(r);
        v = verify_rx(e);
        if (!peer_avr()) {
            print(serial, "  the peer (kind ", hex(peer_arch), ") at ", rc.name, ": host mism=",
                  v.mism, "/", e.count, " (first idx ", v.idx, " got ", hex(v.got), " exp ",
                  hex(v.exp), "), client count=", r.count, " mism=", r.mism, "/", e.count,
                  rep ? "" : " (no report)", crlf);
            continue;
        }
        print(serial, "  FINDING: ", rc.name, " is above the client's CLK_PER/6 ceiling: "
              "host mism=", v.mism, "/", e.count, " (first idx ", v.idx, " got ",
              hex(v.got), " exp ", hex(v.exp), "), client count=", r.count, " mism=",
              r.mism, "/", e.count, crlf);
        verdict("the exchange is positively corrupted at ", rc.name,
                ran && rep && (v.mism > 0 || r.mism > 0));
    }

    Exchange back{};
    back.count = 12;
    back.seed_a = 0x4D;
    back.seed_b = 0xE1;
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(back, v, r);
    if (!ok) dump_exchange(back, v, r);
    verdict("CLK_PER/32 is exact again after the over-speed runs", ok);
    quiesce();
}

// ---- n: deliberate mismatches ----------------------------------------------------

void tn_mismatch() {
    print(serial, "n deliberate mismatches: CPOL alone, CPHA alone, and the bit order as "
                  "an EXACT two-way reversal", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }

    // CPOL only: this end mode 0, the client mode 2 - same sampling
    // edge in each end's own frame of reference, opposite idle level.
    Exchange cpol{};
    cpol.cfg.mode = 2;
    cpol.host_mode = SpiMode::mode0;
    cpol.count = 12;
    cpol.seed_a = 0x19;
    cpol.seed_b = 0x71;
    Verify v1{};
    spilink::Report r1{};
    bool ran = do_exchange(cpol);
    bool rep = ran && peer_report(r1);
    v1 = verify_rx(cpol);
    print(serial, "  FINDING: host mode 0 against a mode-2 client (CPOL apart): host "
                  "mism=", v1.mism, "/", cpol.count, " first got ", hex(v1.got), " exp ",
          hex(v1.exp), ", client mism=", r1.mism, "/", r1.count, crlf);
    verdict("a CPOL mismatch positively corrupts the data",
            ran && rep && (v1.mism > 0 || r1.mism > 0));

    // CPHA only: mode 0 against mode 1.
    Exchange cpha{};
    cpha.cfg.mode = 1;
    cpha.host_mode = SpiMode::mode0;
    cpha.count = 12;
    cpha.seed_a = 0x2B;
    cpha.seed_b = 0x8D;
    Verify v2{};
    spilink::Report r2{};
    ran = do_exchange(cpha);
    rep = ran && peer_report(r2);
    v2 = verify_rx(cpha);
    print(serial, "  FINDING: host mode 0 against a mode-1 client (CPHA apart): host "
                  "mism=", v2.mism, "/", cpha.count, " first got ", hex(v2.got), " exp ",
          hex(v2.exp), ", client mism=", r2.mism, "/", r2.count, crlf);
    verdict("a CPHA mismatch positively corrupts the data",
            ran && rep && (v2.mism > 0 || r2.mism > 0));

    // DORD: this is the one mismatch with an EXACT answer - each end
    // reads the other's bytes bit-reversed, and both check it.
    Exchange dord{};
    dord.cfg.dord = 1;
    dord.host_lsb = false;
    dord.count = 12;
    dord.seed_a = 0x3D;
    dord.seed_b = 0xA9;
    Verify v3{};
    spilink::Report r3{};
    ran = do_exchange(dord);
    rep = ran && peer_report(r3);
    v3 = verify_rx(dord);
    print(serial, "  a MSb-first host against an LSb-first client: host mism=", v3.mism,
          "/", dord.count, ", client mism=", r3.mism, "/", r3.count,
          " - both sides checked the exact bit-reverse", crlf);
    if (v3.mism != 0 || r3.mism != 0) dump_exchange(dord, v3, r3);
    verdict("a bit-order mismatch is an exact reversal, host side",
            ran && rep && v3.mism == 0);
    verdict("and client side", ran && rep && r3.mism == 0 && r3.count == dord.count);

    Exchange back{};
    back.count = 8;
    back.seed_a = 0x5F;
    back.seed_b = 0xB7;
    Verify v4{};
    spilink::Report r4{};
    const bool ok = exchange_exact(back, v4, r4);
    if (!ok) dump_exchange(back, v4, r4);
    verdict("a matched exchange is exact again", ok);
    quiesce();
}

// ---- o: the select wire dropped mid-byte -----------------------------------------

void to_ss_midbyte() {
    print(serial, "o the select wire raised MID-BYTE at CLK_PER/128: what each end keeps",
          crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    spilink::Params a{};
    a.cfg.regime = spilink::regime_normal;
    a.count = 8;
    a.ms = 300;
    a.seed_a = 0x61;
    a.seed_b = 0xB3;
    a.pattern = spilink::pattern_counting;
    if (!peer_act(spilink::Op::exchange, a)) {
        verdict("the peer took the exchange", false);
        return;
    }
    if (!S0::init({.route = SpiRoute::alt1,
                   .role = SpiRole::host,
                   .mode = SpiMode::mode0,
                   .clock = SpiClock::div128,
                   .client_select_disable = true})) {
        verdict("host init at CLK_PER/128", false);
        return;
    }
    Ss::set();
    Ss::output();
    settle();
    uint8_t rx[3] = {};
    cs_assert();
    gap();
    for (uint8_t i = 0; i < 3; ++i) {
        const auto v = S0::transfer(spilink::pattern_value(a.pattern, a.seed_a, i), 200'000u);
        rx[i] = v ? *v : 0xEE;
        gap();
    }
    // A byte lasts 42.7 us at CLK_PER/128: start the fourth and take the
    // select wire away in the middle of it.
    S0::write(spilink::pattern_value(a.pattern, a.seed_a, 3));
    delay_us(clock, 21);
    cs_release();
    // This end is the clock: its own byte finishes whatever SS does
    // (42.7 us at 24 MHz, 51.2 at 20; ten times that).
    const bool host_finished = wait_us([] { return S0::if_flag(); }, 520u);
    const uint8_t host_last = S0::read();

    delay_us(clock, 400'000u);            // let the peer's deadline expire
    spilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  FINDING: 3 clean bytes then SS raised mid-byte 4. The host read ",
          hex(rx[0]), " ", hex(rx[1]), " ", hex(rx[2]), " then ", hex(host_last),
          " where the client's loaded answer was ",
          hex(spilink::pattern_value(a.pattern, a.seed_b, 3)),
          " - the pad stops driving at the SS edge and the rest of the byte is the "
          "released line; the client counted ", r.count, " byte(s), mism=", r.mism, crlf);
    verdict("the host's own byte completes whatever the select wire does", host_finished);
    verdict("the client kept the three complete bytes", rep && r.count == 3);
    verdict("and they are exact", rep && r.mism == 0);
    verdict("the interrupted byte never reached the client",
            rep && r.count == 3 && (r.flags & spilink::report_timed_out) != 0);

    Exchange back{};
    back.count = 8;
    back.seed_a = 0x77;
    back.seed_b = 0xC3;
    Verify v{};
    spilink::Report r2{};
    const bool ok = exchange_exact(back, v, r2);
    if (!ok) dump_exchange(back, v, r2);
    verdict("a clean exchange proves both ends recovered", ok);
    quiesce();
}

// ---- p: what a client that never drains keeps -------------------------------------

/// Stream `count` bytes with NO inter-byte gap into a client that has
/// been told not to drain. Returns the report.
bool sink_burst(uint8_t regime, uint8_t seed, uint16_t count, uint8_t flags,
                spilink::Report& r) {
    spilink::Params a{};
    a.cfg.regime = regime;
    a.count = count;
    a.ms = 250;
    a.seed_a = seed;
    a.flags = flags;
    a.pattern = spilink::pattern_counting;
    if (!peer_act(spilink::Op::sink_slow, a)) return false;
    if (!S0::init({.route = SpiRoute::alt1,
                   .role = SpiRole::host,
                   .mode = SpiMode::mode0,
                   .clock = command_clock,
                   .client_select_disable = true})) {
        return false;
    }
    Ss::set();
    Ss::output();
    settle();
    cs_assert();
    gap();
    for (uint16_t i = 0; i < count; ++i) {
        (void)S0::transfer(static_cast<uint8_t>(seed + i), 200'000u);   // gapless
    }
    cs_release();
    delay_us(clock, 350'000u);
    return peer_report(r);
}

void tp_loss() {
    print(serial, "p a client that never drains: the normal-mode survivor, buffer mode's "
                  "BUFOVF, and the client's write collision", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }

    // WHAT A CLIENT KEEPS is a fact about ITS silicon: the verdicts below
    // are an AVR client's (DS40002247B 28.3.2.2, 28.5.5), drawn against
    // the avrxt peer. Another peer's retained bytes and flags are printed
    // and only the arrival of its reports judged - the AVR client's facts
    // are judged where an AVR is the peer (test_samc_spi h).
    const bool avr = peer_avr();
    if (!avr) {
        print(serial, "  the peer is kind ", hex(peer_arch),
              ", not an AVR client: what it keeps is printed, not judged", crlf);
    }
    spilink::Report r{};
    bool rep = sink_burst(spilink::regime_normal, 0x40, 8, 0, r);
    const bool rep_normal = rep;
    print(serial, "  FINDING: normal mode, 8 gapless bytes 0x40..0x47, DATA never read: "
                  "the client retained ", r.count, " byte(s) = ", hex(r.aux0), " ",
          hex(r.aux1), " ", hex(r.aux2), " ", hex(r.aux3), "; INTFLAGS ", hex(r.sum),
          " ever raised, ", hex(r.got), " before the drain and ", hex(r.exp), " after",
          crlf);
    if (avr) {
        verdict("a normal-mode client keeps exactly one of the eight", rep && r.count == 1);
        verdict("and it is the LAST byte: a new one overwrites the unread one",
                rep && r.count >= 1 && r.aux0 == 0x47);
    }

    rep = sink_burst(spilink::regime_buffer, 0x50, 8, 0, r);
    const bool rep_buffer = rep;
    const bool ovf_idle_tx = rep && (r.flags & spilink::report_bufovf) != 0;
    print(serial, "  FINDING: buffer mode, 8 gapless bytes 0x50..0x57, DATA never read and "
                  "the transmitter IDLE: the client retained ", r.count, " byte(s) = ",
          hex(r.aux0), " ", hex(r.aux1), " ", hex(r.aux2), " ", hex(r.aux3),
          "; INTFLAGS ", hex(r.sum), " ever raised, ", hex(r.got),
          " before the drain and ", hex(r.exp), " after, BUFOVF=", ovf_idle_tx, crlf);
    if (avr) {
        verdict("a buffer-mode client keeps three: the two-deep FIFO plus the shifter",
                rep && r.count == 3);
        verdict("the FIFO holds the FIRST two bytes of the burst",
                rep && r.count >= 2 && r.aux0 == 0x50 && r.aux1 == 0x51);
        verdict("and the shifter holds the LAST", rep && r.count >= 3 && r.aux2 == 0x57);
    }

    // 28.5.5 puts a condition on the flag: "If there is no transmit
    // data, the Buffer Overflow will not be set before the start of a
    // new serial transfer." The same flood with the client's
    // TRANSMITTER kept fed is the experiment that isolates it.
    spilink::Report rf{};
    const bool repf = sink_burst(spilink::regime_buffer, 0x60, 8, spilink::flag_feed_tx, rf);
    const bool ovf_fed_tx = repf && (rf.flags & spilink::report_bufovf) != 0;
    print(serial, "  FINDING: the same flood with the client's TRANSMITTER FED: retained ",
          rf.count, " byte(s) = ", hex(rf.aux0), " ", hex(rf.aux1), " ", hex(rf.aux2),
          " ", hex(rf.aux3), "; INTFLAGS ", hex(rf.sum), " ever raised, ", hex(rf.got),
          " before the drain, BUFOVF=", ovf_fed_tx, crlf);
    if (avr) {
        verdict("BUFOVF marks the loss when the client has transmit data", ovf_fed_tx);
        verdict("and stays clear when its transmitter is idle (28.5.5)", !ovf_idle_tx);
    } else {
        verdict("the peer reported each of the three undrained bursts",
                rep_normal && rep_buffer && repf);
    }

    // The client's own write collision, and the BOUNDARY it turns on. A
    // write to DATA is a collision only while the shifter is running; in
    // the gap between two bytes it is an ordinary write that replaces
    // the answer already loaded. Both sides are walked in one burst of
    // constant streams (host 0x5A, client 0xA5) with the client writing
    // a marker over its own answer at each - so which write was obeyed
    // and which ignored is legible straight off the wire.
    Exchange e{};
    e.cfg.regime = spilink::regime_normal;
    e.count = 8;
    e.pattern = spilink::pattern_fixed;
    e.seed_a = 0x5A;
    e.seed_b = 0xA5;
    e.flags = spilink::flag_wrcol;
    spilink::Report rw{};
    const bool ran = do_exchange(e);
    const bool repw = ran && peer_report(rw);
    const uint8_t gap_pos = spilink::wrcol_gap_at + 1;
    const uint8_t hold_pos = spilink::wrcol_hold_at + 1;
    print(serial, "  FINDING: the client wrote ", hex(spilink::wrcol_marker),
          " over its own answer twice - in the GAP after byte ", spilink::wrcol_gap_at,
          " and INSIDE the transfer after byte ", spilink::wrcol_hold_at, "; WRCOL=",
          (rw.flags & spilink::report_wrcol) != 0, ", the host read");
    for (uint8_t i = 0; i < e.count; ++i) print(serial, " ", hex(xrx[i]));
    print(serial, crlf);
    bool others_ok = ran && repw;
    for (uint8_t i = 0; i < e.count; ++i) {
        if (i == gap_pos) continue;
        others_ok = others_ok && xrx[i] == e.seed_b;
    }
    if (avr) {
        verdict("a client's write INSIDE a transfer sets WRCOL",
                repw && (rw.flags & spilink::report_wrcol) != 0);
        verdict("and is ignored: the answer loaded before it goes out intact",
                ran && repw && xrx[hold_pos] == e.seed_b);
        verdict("a write in the inter-byte GAP is no collision at all: it is obeyed",
                ran && repw && xrx[gap_pos] == spilink::wrcol_marker);
        verdict("nothing else in the burst is disturbed", others_ok);
    }
    verdict("the client received the whole burst either way",
            repw && rw.count == e.count && rw.mism == 0);

    // The other half of the same coin: a client that MISSES its load
    // entirely. In normal mode the shift register is shared between the
    // two directions, so what goes out next is whatever came in last -
    // with two constant streams (host 0x5A, client 0xA5) that is
    // unmistakable, and the answer resumes one place late afterwards.
    Exchange sk{};
    sk.cfg.regime = spilink::regime_normal;
    sk.count = 8;
    sk.pattern = spilink::pattern_fixed;
    sk.seed_a = 0x5A;
    sk.seed_b = 0xA5;
    sk.flags = spilink::flag_skip_write;
    spilink::Report rs{};
    const bool sran = do_exchange(sk);
    const bool srep = sran && peer_report(rs);
    print(serial, "  FINDING: the client answered 0xA5 to every 0x5A but skipped its load "
                  "after byte ", spilink::skip_at, "; the host read");
    for (uint8_t i = 0; i < sk.count; ++i) print(serial, " ", hex(xrx[i]));
    print(serial, crlf);
    bool echoed = sran && srep && xrx[spilink::skip_at + 1] == sk.seed_a;
    bool rest_ok = sran && srep;
    for (uint8_t i = 0; i < sk.count; ++i) {
        if (i == spilink::skip_at + 1) continue;
        rest_ok = rest_ok && xrx[i] == sk.seed_b;
    }
    if (avr) {
        verdict("a client that misses its load sends back the byte it just received",
                echoed);
        verdict("and every other byte of that burst is the client's own answer", rest_ok);
    }
    verdict("the client still received the whole burst",
            srep && rs.count == sk.count && rs.mism == 0);
    quiesce();
}

// ---- q: a REAL host demotion -------------------------------------------------------

void tq_demotion() {
    print(serial, "q a REAL host demotion: the peer board drives the shared select wire low",
          crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    spilink::Params a{};
    a.aux8 = 60;          // milliseconds after the ack window before it takes the wire
    a.aux16 = 20'000;     // and microseconds to hold it low - long enough to be caught
    a.ms = 250;           // still held when this end reacts
    if (!peer_act(spilink::Op::ss_pulse, a)) {
        verdict("the peer took ss_pulse", false);
        return;
    }
    // This end becomes a host that WATCHES its SS pin: SSD = 0, the pin
    // an input held up by its own pull-up, no INVEN anywhere. The low
    // that demotes it comes from the other board - which is what the
    // single-board half could only fake.
    Ss::invert(false);
    Ss::input();
    const bool init_ok = S0::init({.route = SpiRoute::alt1,
                                   .role = SpiRole::host,
                                   .mode = SpiMode::mode0,
                                   .clock = command_clock,
                                   .client_select_disable = false});
    verdict("host with SSD = 0 on the shared select wire", init_ok);
    verdict("it starts out a host", init_ok && S0::is_host() && !S0::demoted());

    // The peer takes the wire 60 ms after its ack window and holds it 20
    // ms: watched for 400 ms.
    uint8_t flags_at = 0;
    const bool demoted = wait_us(
        [&flags_at] {
            if (!S0::demoted()) return false;
            flags_at = S0::flags();
            return true;
        },
        400'000u);
    print(serial, "  FINDING: the peer's low on PE3 ", demoted ? "DEMOTED" : "did NOT demote",
          " this host; INTFLAGS at the moment = ", hex(flags_at), " (IF=",
          (flags_at & SPI_IF_bm) != 0, "), MASTER now ", S0::is_host(), crlf);
    verdict("a real second driver on SS clears MASTER", demoted);
    verdict("the demotion raises IF (normal layout)", (flags_at & SPI_IF_bm) != 0);
    verdict("MASTER does not come back by itself", !S0::is_host());

    // Re-arming is not a thing an application can do whenever it likes:
    // the demotion follows the LEVEL on the pin, so a host that writes
    // MASTER back while the other one is still holding the wire is
    // simply demoted again. This end reacts within a fraction of the
    // peer's hold, so the wire really is still low here.
    const bool still_low = !Ss::read();
    S0::restore_host();
    const bool armed_while_low = S0::is_host();
    uint16_t waited = 0;
    for (; waited < 400 && !Ss::read(); ++waited) delay_us(clock, 1000);
    const bool released = Ss::read();
    print(serial, "  FINDING: with the peer still holding SS low, restore_host left MASTER ",
          armed_while_low, "; the wire was released ", waited, " ms later", crlf);
    verdict("this end reacted while the wire was still held", still_low);
    verdict("restore_host does not stick while the wire is still held low",
            still_low && !armed_while_low);
    verdict("the peer released the wire on its own bound", released);
    S0::restore_host();
    verdict("restore_host re-arms Host mode once the wire is free",
            S0::is_host() && !S0::demoted());
    verdict("restore_host cleared the flag", !S0::if_flag());

    (void)link_command_mode();
    delay_us(clock, 150'000u);
    Exchange back{};
    back.count = 8;
    back.seed_a = 0x0F;
    back.seed_b = 0xF0;
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(back, v, r);
    if (!ok) dump_exchange(back, v, r);
    verdict("an exchange after the recovery is exact", ok);
    quiesce();
}

// ---- r: the USART's own Host SPI against a real client -----------------------------

/// The USART that meets PE0..PE2: USART4 at its default route on the
/// AVR DA/DB; on the AVR EA, which has no USART on PORTE, USART1 on ALT1
/// (TXD PC4, RXD PC5, XCK PC6), which this board jumpers onto PE0..PE2
/// (board.hpp's board::pc_pe_jumpers): the same three nets.
using Mspi = std::conditional_t<(usart_count >= 5), MspiHost<4, UsartRoute::def>,
                                MspiHost<1, UsartRoute::alt1>>;
static_assert(usart_count >= 5 || board::pc_pe_jumpers,
              "letter r's Host SPI reaches the SPI pins through the PC4..PC7 jumpers");

struct MspiCase {
    uint8_t mode;         ///< bit 0 = UCPHA, bit 1 = the SCK inversion
    uint8_t dord;         ///< UDORD
    const char* name;
};

bool run_mspi_case(const MspiCase& mc, uint32_t sck_hz, Exchange& shape, Verify& v,
                   spilink::Report& r) {
    constexpr uint16_t lead_ms = 25;
    constexpr uint16_t count = 12;
    const uint8_t seed_a = static_cast<uint8_t>(0x91 + mc.mode * 4 + mc.dord);
    const uint8_t seed_b = static_cast<uint8_t>(0x3B + mc.mode * 4 + mc.dord);

    spilink::Params a{};
    a.cfg.mode = mc.mode;
    a.cfg.dord = mc.dord;
    a.cfg.regime = spilink::regime_normal;
    a.count = count;
    a.ms = 800;
    a.seed_a = seed_a;
    a.seed_b = seed_b;
    a.pattern = spilink::pattern_prbs;
    a.aux8 = lead_ms;
    if (!peer_act(spilink::Op::mspi, a)) return false;

    // Hand PORTE over: the SPI lets go of MOSI/SCK, the select wire goes
    // back to an input (the peer holds it up and selects ITSELF with
    // INVEN - Host SPI mode has no client select), and USART4 takes
    // TXD PE0, RXD PE1, XCK PE2.
    S0::release();
    Ss::invert(false);
    Ss::input();
    if (!Mspi::init(clock, sck_hz,
                    {.lsb_first = mc.dord != 0,
                     .sample_trailing = (mc.mode & 0x01u) != 0,
                     .invert_sck = (mc.mode & 0x02u) != 0})) {
        (void)link_command_mode();
        return false;
    }
    delay_us(clock, (static_cast<uint32_t>(lead_ms) + 10u) * 1000u);
    for (uint8_t i = 0; i < max_exchange; ++i) xrx[i] = 0xEE;
    for (uint16_t i = 0; i < count && i < max_exchange; ++i) {
        const auto b = Mspi::transfer(spilink::pattern_value(a.pattern, seed_a, i), 200'000u);
        xrx[i] = b ? *b : 0xEE;
        delay_us(clock, spilink::gap_us);
    }
    delay_us(clock, 10'000u);             // the peer clears its INVEN at the count bound
    Mspi::release();
    (void)link_command_mode();

    shape = Exchange{};                   // only to describe the expected stream
    shape.cfg.dord = mc.dord;
    shape.host_lsb = mc.dord != 0;
    shape.cfg.regime = spilink::regime_normal;
    shape.count = count;
    shape.seed_a = seed_a;
    shape.seed_b = seed_b;
    shape.pattern = a.pattern;
    v = verify_rx(shape);
    return peer_report(r);
}

void tr_mspi() {
    print(serial, usart_count >= 5
                      ? "r the USART's own Host SPI (MspiHost on USART4) against a real SPI "
                        "client - usart.md's deferred electrical check"
                      : "r the USART's own Host SPI (MspiHost on USART1 ALT1, PC4..PC6 jumpered "
                        "onto PE0..PE2) against a real SPI client - usart.md's deferred "
                        "electrical check", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    // The capability the peer's kind says it has not got (spi_link.hpp's
    // Ident: the high byte EXPECTS a capability): Host SPI has no client
    // select, and only the avrxt peer's client can select itself (INVEN on
    // its SS pin); any other answers Op::mspi with report_cfg_failed.
    if (!peer_avr()) {
        print(serial, "  the peer is kind ", hex(peer_arch), crlf);
        bench.skip("the peer is not the avrxt spi_peer - the USART's Host SPI frames no select, "
                   "and only that peer's client selects itself. MspiHost needs an AVR peer; the "
                   "AVR's self-selected client is judged in test_samc_spi h");
        quiesce();
        return;
    }
    static const MspiCase cases[5] = {
        {0, 0, "UCPHA=0 MSb (SPI mode 0)"},   {1, 0, "UCPHA=1 MSb (SPI mode 1)"},
        {2, 0, "inverted SCK MSb (mode 2)"},  {3, 0, "inverted SCK UCPHA=1 (mode 3)"},
        {0, 1, "UCPHA=0 LSb (UDORD)"},
    };
    for (const MspiCase& mc : cases) {
        Verify v{};
        spilink::Report r{};
        Exchange shape{};
        const bool rep = run_mspi_case(mc, 750'000u, shape, v, r);
        const bool ok = rep && v.mism == 0 && r.mism == 0 && r.count == 12;
        if (!ok) dump_exchange(shape, v, r);
        verdict("Host SPI exact on the wire: ", mc.name, ok);
    }
    Exchange back{};
    back.count = 8;
    back.seed_a = 0x6B;
    back.seed_b = 0xD5;
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(back, v, r);
    if (!ok) dump_exchange(back, v, r);
    verdict("SPI0 takes PORTE back and the bus is exact again", ok);
    quiesce();
}

// ---- s: a commit under two-board traffic --------------------------------------------

bool rebase_step(uint32_t hz, const char* what) {
    Exchange e{};
    e.count = 12;
    e.seed_a = static_cast<uint8_t>(hz / 1'000'000u);
    e.seed_b = static_cast<uint8_t>(0xC0 + (hz / 1'000'000u));
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(e, v, r);
    if (!ok) dump_exchange(e, v, r);
    verdict("the command channel and the client are exact ", what, ok);

    ChSck::source(S0::SckEvent{});
    SckMeter::init(DynClock{}, ChSck{}, TcbClock::div1);
    const uint16_t t = measure_now();
    T0::enable_capt_interrupt(false);
    T0::disable();
    ChSck::off();
    print(serial, "  ", what, ": CLK_PER = ", hz, " Hz, SCK period ", t,
          " CLK_PER ticks = ", t ? hz / t : 0, " Hz", crlf);
    const bool tracked = t == spilink::command_division;
    verdict("the division still reads CLK_PER/32 ", what, tracked);
    (void)link_command_mode();
    return ok && tracked;
}

void ts_rebase() {
    print(serial, at24 ? "s 24 -> 12 -> 24 MHz under two-board traffic: the command channel is a "
                         "DIVISION of CLK_PER and follows it"
                       : "s 20 -> 10 -> 20 MHz under two-board traffic: the command channel is a "
                         "DIVISION of CLK_PER and follows it", crlf);
    quiesce();
    verdict("DynamicClock init (boot = the crystal)", DynClock::init());
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    (void)rebase_step(SysClock::hz, at24 ? "at 24 MHz" : "at 20 MHz");
    verdict(at24 ? "switch to 12 MHz" : "switch to 10 MHz", switched(SysClock::hz / 2u));
    (void)rebase_step(SysClock::hz / 2u, at24 ? "at 12 MHz" : "at 10 MHz");
    verdict(at24 ? "back to 24 MHz" : "back to 20 MHz", switched(SysClock::hz));
    (void)rebase_step(SysClock::hz, at24 ? "back at 24 MHz" : "back at 20 MHz");
    quiesce();
}

// ---- u: back to back - where the client's answer reload stops ---------------------

/// One rung of the ladder: the CLK_PER this end runs at and the division.
/// The divisions of the crystal's 24 MHz give 1.5, 3, 6 and 12 MHz; the
/// internal oscillator at 16 and 20 MHz adds 4, 5, 8 and 10 between them
/// (no main prescaler reaches those from 24 MHz, so the rung changes the
/// SOURCE, and the console with it).
struct B2bRung {
    uint32_t clk_hz;
    SpiClock c;
    const char* name;
};

using Osc16 = Clock<ClockSource::internal, 16'000'000>;
using Osc20 = Clock<ClockSource::internal, 20'000'000>;

/// CLK_PER for a rung, the console re-initialized at the new rate. The
/// waits this half spends (gap(), settle()) are timed off the constexpr
/// board clock, so on a slower source they are longer, never shorter.
#if defined(CLKCTRL_FRQSEL_gm)   // OSCHF's rate a register field: the DA/DB
bool rung_clock(uint32_t hz) {
    // A console still sending garbles its line across the switch; a wedged
    // one is switched all the same - there is nothing left to wait for.
    (void)console_drain();
    bool ok = false;
    if (hz == 16'000'000u) {
        ok = Osc16::init();
        Serial::init(Osc16{}, 460800);
    } else if (hz == 20'000'000u) {
        ok = Osc20::init();
        Serial::init(Osc20{}, 460800);
    } else {
        ok = SysClock::init();
        Serial::init(clock, 460800);
    }
    return ok;
}

#else
/// The AVR EA board: every rung is its crystal's - OSCHF runs at the
/// fuse's rate alone (no FRQSEL), so no rung lies between its divisions.
bool rung_clock(uint32_t) {
    // A console still sending garbles its line across the switch; a wedged
    // one is switched all the same - there is nothing left to wait for.
    (void)console_drain();
    const bool ok = SysClock::init();
    Serial::init(clock, 460800);
    return ok;
}
#endif

uint8_t b2b_tx[max_exchange];

/// The exchange with its data phase ONE polled engine request: no gap
/// between characters but the engine's own (docs/avrxt/spi.md: the
/// block's two CLK_PER cycles, about a third of the wire more at
/// CLK_PER/2, counted). `answer_only` asks the peer to serve the answers
/// with a transmit-only run (spilink::spare_answer_only). The select is
/// framed by hand around the request, with the inter-byte gap on both
/// sides, as do_exchange() frames it. `ticks` is the request's time on
/// the ruler, in CLK_PER cycles.
bool b2b_exchange(const Exchange& e, bool answer_only, uint32_t& ticks) {
    spilink::Params a{};
    a.cfg = e.cfg;
    a.count = e.count;
    a.ms = e.ms;
    a.seed_a = e.seed_a;
    a.seed_b = e.seed_b;
    a.pattern = e.pattern;
    a.spare = answer_only ? spilink::spare_answer_only : 0u;
    ticks = 0;
    if (!peer_act(spilink::Op::exchange, a)) return false;
    if (!Host::init(clock)) return false;   // no ceiling and no cs setup: the rate is the division
    Ss::set();
    Ss::output();
    settle();
    const uint16_t n = e.count < max_exchange ? e.count : max_exchange;
    spilink::Stream out(e.pattern, e.seed_a);
    for (uint16_t i = 0; i < max_exchange; ++i) {
        xrx[i] = 0xEE;
        b2b_tx[i] = i < n ? out.next() : 0xFF;
    }
    if (!quiet()) {
        Host::release();
        (void)link_command_mode();
        return false;
    }
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Ruler::reset();
    cs_assert();
    gap();
    const uint32_t t0 = Ruler::read();
    const bool ok = Host::start({{}, {}, {}, 0,
                                 lend<Lease::reply>(static_cast<const uint8_t*>(b2b_tx)),
                                 lend<Lease::reply>(xrx), n, {}, e.rate, e.host_mode, SpiEngine::polled, 0});
    ticks = Ruler::read() - t0;
    gap();
    cs_release();
    RulerLo::disable();
    RulerHi::disable();
    ChCarry::off();
    ChSnap::off();
    Host::release();
    (void)link_command_mode();
    return ok;
}

#if defined(CLKCTRL_FRQSEL_gm)
void tu_back_to_back() {
    print(serial, "u back to back: the client's answer reload against the wire - a gapped "
                  "exchange, then the same one gapless, full duplex and answer-only, at "
                  "every rung", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    static const B2bRung rungs[] = {
        {24'000'000u, SpiClock::div16, "1.5 MHz"}, {24'000'000u, SpiClock::div8, "3 MHz"},
        {16'000'000u, SpiClock::div4, "4 MHz"},    {20'000'000u, SpiClock::div4, "5 MHz"},
        {24'000'000u, SpiClock::div4, "6 MHz"},    {16'000'000u, SpiClock::div2, "8 MHz"},
        {20'000'000u, SpiClock::div2, "10 MHz"},   {24'000'000u, SpiClock::div2, "12 MHz"},
    };
    // The verdicts are the SAM C21 peer's (docs/samc21/spi.md): its runs
    // exact back to back up to 8 MHz, where the gapped control is exact
    // too; above it the gapped control breaks the same way - the
    // answer's path on the wire, not the reload - so those rungs are
    // printed. Any other peer's ladder is printed whole: its boundary is
    // its own document's.
    const bool samc = peer_arch == spilink::peer_samc21;
    uint8_t k = 0;
    for (const B2bRung& g : rungs) {
        ++k;
        if (!rung_clock(g.clk_hz)) {
            verdict("the clock switch", false);
            break;
        }
        const uint32_t div = spi_division(g.c);
        const uint32_t sck = g.clk_hz / div;
        Exchange e{};
        e.rate = g.c;
        e.count = max_exchange;
        e.cfg.regime = spilink::regime_buffer_wait;   // exact on every peer
        e.seed_a = static_cast<uint8_t>(0x31 + k);
        e.seed_b = static_cast<uint8_t>(0xA3 + 7u * k);

        Verify gv{};
        spilink::Report gr{};
        const bool gapped = exchange_exact(e, gv, gr);

        uint32_t t_full = 0;
        const bool ran_full = b2b_exchange(e, false, t_full);
        spilink::Report fr{};
        const bool rep_full = ran_full && peer_report(fr);
        const Verify fv = verify_rx(e);
        const bool full = ran_full && rep_full && fv.mism == 0 && fr.mism == 0 &&
                          fr.count == e.count;
        if (!full) dump_exchange(e, fv, fr);

        uint32_t t_ans = 0;
        const bool ran_ans = b2b_exchange(e, true, t_ans);
        spilink::Report ar{};
        const bool rep_ans = ran_ans && peer_report(ar);
        const Verify av = verify_rx(e);
        const bool ans = ran_ans && av.mism == 0;
        if (!ans) dump_exchange(e, av, ar);

        print(serial, "  ", sck / 1000u, " kHz (", g.clk_hz / 1'000'000u, " MHz / ", div,
              "): gapped ", gapped ? "exact" : "BROKEN", " (host mism ", gv.mism,
              ", client ", gr.mism, ") | b2b full ", full ? "exact" : "BROKEN", " (host ",
              fv.mism, ", client ", fr.mism, "/", fr.count, ") | b2b answers ",
              ans ? "exact" : "BROKEN", " (host ", av.mism, ", loaded ", ar.count,
              rep_ans ? "" : ", no report", ")", crlf);
        print(serial, "      a request of ", e.count, " back to back: ", t_full, " and ",
              t_ans, " CLK_PER, the wire's ", 8u * div * e.count, crlf);
        if (samc && sck <= 8'000'000u) {
            verdict("gapped exchange exact at ", g.name, gapped);
            verdict("back to back, the exchange run exact at ", g.name, full);
            verdict("back to back, the answer run exact at ", g.name, ans);
        }
    }
    verdict("back on the 24 MHz crystal", rung_clock(24'000'000u));
    Exchange back{};
    back.count = 12;
    back.seed_a = 0x4D;
    back.seed_b = 0xE1;
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(back, v, r);
    if (!ok) dump_exchange(back, v, r);
    verdict("CLK_PER/32 is exact after the ladder", ok);
    quiesce();
}

#else
void tu_back_to_back() {
    print(serial, "u back to back: the client's answer reload against the wire - a gapped "
                  "exchange, then the same one gapless, full duplex and answer-only, at "
                  "every rung", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    // The verdicts are the SAM C21 peer's (docs/samc21/spi.md): its runs
    // exact back to back up to 8 MHz, where the gapped control is exact
    // too; above it the gapped control breaks the same way - the
    // answer's path on the wire, not the reload - so those rungs are
    // printed. Any other peer's ladder is printed whole: its boundary is
    // its own document's.
    const bool samc = peer_arch == spilink::peer_samc21;
    uint8_t k = 0;
    // The AVR EA board: its 20 MHz crystal's four divisions. OSCHF runs
    // at the fuse's 20 MHz alone (no FRQSEL), so no rung lies between
    // them.
    static const B2bRung rungs[] = {
        {20'000'000u, SpiClock::div16, "1.25 MHz"}, {20'000'000u, SpiClock::div8, "2.5 MHz"},
        {20'000'000u, SpiClock::div4, "5 MHz"},     {20'000'000u, SpiClock::div2, "10 MHz"},
    };
    for (const B2bRung& g : rungs) {
        ++k;
        if (!rung_clock(g.clk_hz)) {
            verdict("the clock switch", false);
            break;
        }
        const uint32_t div = spi_division(g.c);
        const uint32_t sck = g.clk_hz / div;
        Exchange e{};
        e.rate = g.c;
        e.count = max_exchange;
        e.cfg.regime = spilink::regime_buffer_wait;   // exact on every peer
        e.seed_a = static_cast<uint8_t>(0x31 + k);
        e.seed_b = static_cast<uint8_t>(0xA3 + 7u * k);

        Verify gv{};
        spilink::Report gr{};
        const bool gapped = exchange_exact(e, gv, gr);

        uint32_t t_full = 0;
        const bool ran_full = b2b_exchange(e, false, t_full);
        spilink::Report fr{};
        const bool rep_full = ran_full && peer_report(fr);
        const Verify fv = verify_rx(e);
        const bool full = ran_full && rep_full && fv.mism == 0 && fr.mism == 0 &&
                          fr.count == e.count;
        if (!full) dump_exchange(e, fv, fr);

        uint32_t t_ans = 0;
        const bool ran_ans = b2b_exchange(e, true, t_ans);
        spilink::Report ar{};
        const bool rep_ans = ran_ans && peer_report(ar);
        const Verify av = verify_rx(e);
        const bool ans = ran_ans && av.mism == 0;
        if (!ans) dump_exchange(e, av, ar);

        print(serial, "  ", sck / 1000u, " kHz (", g.clk_hz / 1'000'000u, " MHz / ", div,
              "): gapped ", gapped ? "exact" : "BROKEN", " (host mism ", gv.mism,
              ", client ", gr.mism, ") | b2b full ", full ? "exact" : "BROKEN", " (host ",
              fv.mism, ", client ", fr.mism, "/", fr.count, ") | b2b answers ",
              ans ? "exact" : "BROKEN", " (host ", av.mism, ", loaded ", ar.count,
              rep_ans ? "" : ", no report", ")", crlf);
        print(serial, "      a request of ", e.count, " back to back: ", t_full, " and ",
              t_ans, " CLK_PER, the wire's ", 8u * div * e.count, crlf);
        if (samc && sck <= 8'000'000u) {
            verdict("gapped exchange exact at ", g.name, gapped);
            verdict("back to back, the exchange run exact at ", g.name, full);
            verdict("back to back, the answer run exact at ", g.name, ans);
        }
    }
    verdict("back on the 20 MHz crystal", rung_clock(SysClock::hz));
    Exchange back{};
    back.count = 12;
    back.seed_a = 0x4D;
    back.seed_b = 0xE1;
    Verify v{};
    spilink::Report r{};
    const bool ok = exchange_exact(back, v, r);
    if (!ok) dump_exchange(back, v, r);
    verdict("CLK_PER/32 is exact after the ladder", ok);
    quiesce();
}

#endif

// ---- v: this board as the CLIENT, the peer as the host ---------------------------
//
// The client's runs (avrxt/spi.hpp, SpiClient: answer, exchange, receive)
// against a real host - the peer's host_burst (spi_link.hpp: the roles
// invert), which clocks a bounded burst one character at a time with
// spilink::gap_us between characters and its select low for the whole
// burst - and the runs' rare ends staged on purpose: a burst shorter than
// the run (`closed`), a run nobody selects and one whose select is held
// low with no clock (`stalled`, the peer's ss_pulse), and a handler timed
// into the run (`late`: TCA1 above). Mode 0, MSb first; either peer, whose
// host_burst division names its own clock (aux16). The client is `Client`,
// declared beside the engine above.

constexpr uint16_t client_cap = 16;
uint8_t c_out[client_cap];
uint8_t c_in[client_cap];

enum class RunKind : uint8_t { exchange, answer, receive };

struct ClientLeg {
    RunKind kind = RunKind::exchange;
    bool buffered = true;
    bool bufwr = true;
    uint16_t run_len = 12;
    uint16_t burst = 12;                  ///< characters the peer clocks
    uint8_t seed_a = 0x21;                ///< what the peer sends
    uint8_t seed_b = 0x6A;                ///< what this end answers
    uint8_t want_b = 0x6A;                ///< what the peer checks it read against
    uint16_t div = 64;                    ///< the peer's division of its own clock
    HoldShape shape = HoldShape::off;
    uint16_t offset_us = 0;
    uint16_t spin_us = 0;
    uint8_t skip = 0;
};

struct ClientResult {
    bool commanded = false;
    bool reported = false;
    Client::Run run{0, Client::RunEnd::stalled};
    spilink::Report host{};               ///< what the peer, as host, read
    uint16_t rx_mism = 0;                 ///< this end's received bytes against P_A
    uint8_t rx_first = 0xFF;              ///< the first wrong one
    uint8_t fired = 0;
    uint8_t lost = 0;
};

/// The run's budget: 400 000 counts, about half a second at the 30 CLK_PER a
/// count of await_select costs (measured below) - the peer's lead-in is
/// 40 ms and its burst under a millisecond.
constexpr uint32_t client_spins = 400'000u;

/// This board out of the host role and into the client's, the select pad
/// an input held up by its own pull (the peer drives it only inside the
/// burst).
bool become_client(bool buffered, bool bufwr) {
    S0::release();
    Ss::invert(false);
    Ss::input(PinPull::up);
    return Client::init(clock, {.mode = SpiMode::mode0,
                                .lsb_first = false,
                                .buffer_mode = buffered,
                                .buffer_wait = bufwr,
                                .drive_miso = true});
}

ClientResult client_leg(const ClientLeg& g) {
    ClientResult res{};
    spilink::Params a{};
    a.count = g.burst;
    a.ms = 300;
    a.seed_a = g.seed_a;
    a.seed_b = g.want_b;
    a.pattern = spilink::pattern_counting;
    a.aux8 = 40;                          // lead-in ms: this end becomes the client in it
    a.aux16 = g.div;
    res.commanded = peer_act(spilink::Op::host_burst, a);
    if (!res.commanded) return res;
    if (!become_client(g.buffered, g.bufwr)) return res;
    spilink::Stream out(spilink::pattern_counting, g.seed_b);
    for (uint16_t i = 0; i < client_cap; ++i) {
        c_out[i] = out.next();
        c_in[i] = 0xEE;
    }
    const uint16_t n = g.run_len < client_cap ? g.run_len : client_cap;
    // The console's vector would land inside the run: no run without the
    // drain (the result left stalled, as an unrun run reads).
    if (!quiet()) {
        S0::release();
        (void)link_command_mode();
        return res;
    }
    hold_arm(g.shape, g.offset_us, g.spin_us, g.skip);
    switch (g.kind) {
        case RunKind::exchange:
            res.run = Client::exchange(std::span<const uint8_t>(c_out, n),
                                       std::span<uint8_t>(c_in, n), client_spins);
            break;
        case RunKind::answer:
            res.run = Client::answer(std::span<const uint8_t>(c_out, n), client_spins);
            break;
        case RunKind::receive:
            res.run = Client::receive(std::span<uint8_t>(c_in, n), client_spins);
            break;
    }
    res.fired = hold_fired;
    res.lost = hold_lost;
    hold_arm(HoldShape::off, 0, 0, 0);
    if (g.kind != RunKind::answer) {
        for (uint16_t i = 0; i < res.run.count; ++i) {
            if (c_in[i] == static_cast<uint8_t>(g.seed_a + i)) continue;
            if (res.rx_mism == 0) res.rx_first = static_cast<uint8_t>(i);
            ++res.rx_mism;
        }
    }
    delay_us(clock, 20'000u);             // the burst is over before this end hosts again
    S0::release();
    (void)link_command_mode();
    res.reported = peer_report(res.host);
    return res;
}

const char* end_name(Client::RunEnd e) {
    switch (e) {
        case Client::RunEnd::complete: return "complete";
        case Client::RunEnd::closed: return "closed";
        case Client::RunEnd::stalled: return "stalled";
        case Client::RunEnd::late: return "late";
    }
    return "?";
}

void print_leg(const char* name, const ClientResult& r) {
    print(serial, "  ", name, ": run ", end_name(r.run.end), " count ", r.run.count,
          ", received mism ", r.rx_mism);
    if (r.rx_mism) print(serial, " (first at ", r.rx_first, ": ", hex(c_in[r.rx_first]), ")");
    print(serial, " | the host read ", r.host.count, " mism ", r.host.mism);
    if (r.host.mism) print(serial, " (first at ", r.host.idx, " got ", hex(r.host.got), " exp ",
                           hex(r.host.exp), ")");
    if (r.fired) print(serial, " | hold fired ", r.fired, " lost ", r.lost);
    print(serial, crlf);
}

void tv_client() {
    print(serial, "v this board as the CLIENT, the peer clocking a burst (host_burst): the "
                  "runs in both modes and their rare ends staged", crlf);
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }

    // Buffer mode with BUFWR: the run's own case, every end of it complete.
    ClientLeg g{};
    ClientResult r = client_leg(g);
    print_leg("buffer + BUFWR exchange, 12 of 12", r);
    verdict("buffer mode with BUFWR: the exchange run against a host's burst ends complete, "
            "and every byte is exact both ways",
            r.commanded && r.run.end == Client::RunEnd::complete && r.run.count == 12 &&
                r.rx_mism == 0 && r.reported && r.host.count == 12 && r.host.mism == 0);

    // `closed`: the burst is shorter than the run.
    g = {};
    g.run_len = 16;
    g.burst = 8;
    g.seed_a = 0x35;
    g.seed_b = g.want_b = 0x91;
    r = client_leg(g);
    print_leg("buffer + BUFWR exchange, a run of 16 against a burst of 8", r);
    verdict("a burst shorter than the run ends it CLOSED with the eight bytes it carried, "
            "exact, read out of the FIFO by the count",
            r.commanded && r.run.end == Client::RunEnd::closed && r.run.count == 8 &&
                r.rx_mism == 0);
    verdict("and the host read the eight answers exact",
            r.reported && r.host.count == 8 && r.host.mism == 0);

    // Buffer mode WITHOUT BUFWR: the shifter's leftover leads (28.3.2.2.2),
    // so the host reads P_B(i - 1) at character i - asked as the stream
    // one below (pattern_counting): only character 0, the dummy, may differ.
    g = {};
    g.bufwr = false;
    g.seed_a = 0x44;
    g.seed_b = 0x70;
    g.want_b = 0x6F;
    r = client_leg(g);
    print_leg("buffer without BUFWR exchange, 12 of 12", r);
    verdict("buffer mode WITHOUT BUFWR: the exchange run ends complete with every byte exact",
            r.commanded && r.run.end == Client::RunEnd::complete && r.run.count == 12 &&
                r.rx_mism == 0);
    verdict("and the host read a leading dummy, then the answers one place late",
            r.reported && r.host.count == 12 && (r.host.mism == 0 || (r.host.mism == 1 && r.host.idx == 0)));

    // Normal mode: the three runs, the host's 20 us gap the turn's room.
    g = {};
    g.buffered = false;
    g.bufwr = false;
    g.seed_a = 0x52;
    g.seed_b = g.want_b = 0xC1;
    r = client_leg(g);
    print_leg("normal exchange, 12 of 12", r);
    verdict("NORMAL mode: the exchange run ends complete, every byte exact both ways",
            r.commanded && r.run.end == Client::RunEnd::complete && r.run.count == 12 &&
                r.rx_mism == 0 && r.reported && r.host.count == 12 && r.host.mism == 0);

    g.kind = RunKind::answer;
    g.seed_b = g.want_b = 0x0D;
    r = client_leg(g);
    print_leg("normal answer, 12 of 12", r);
    verdict("NORMAL mode: the answer run loads all twelve and ends at the host's close",
            r.commanded && r.run.end == Client::RunEnd::closed && r.run.count == 12);
    verdict("and the host read the twelve answers exact",
            r.reported && r.host.count == 12 && r.host.mism == 0);

    // The receive run writes nothing: the shifter sends back what it last
    // received (avrxt/spi.hpp), P_A(i - 1) at character i.
    g.kind = RunKind::receive;
    g.seed_a = 0x63;
    g.want_b = 0x62;
    r = client_leg(g);
    print_leg("normal receive, 12 of 12", r);
    verdict("NORMAL mode: the receive run ends complete with every byte exact",
            r.commanded && r.run.end == Client::RunEnd::complete && r.run.count == 12 &&
                r.rx_mism == 0);
    verdict("and the host read the echo, each byte one character late",
            r.reported && r.host.count == 12 && (r.host.mism == 0 || (r.host.mism == 1 && r.host.idx == 0)));

    // `stalled`, nobody selects: the budget alone ends the run.
    {
        S0::release();
        (void)become_client(true, true);
        Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
        Ruler::reset();
        constexpr uint32_t budget = 20'000u;
        const uint32_t t0 = Ruler::read();
        const Client::Run s = Client::exchange(std::span<const uint8_t>(c_out, 8),
                                               std::span<uint8_t>(c_in, 8), budget);
        const uint32_t took = Ruler::read() - t0;
        RulerLo::disable();
        RulerHi::disable();
        ChCarry::off();
        ChSnap::off();
        print(serial, "  nobody selects: run ", end_name(s.end), " count ", s.count, " after ",
              took, " CLK_PER, ", took / budget, " a count of the budget", crlf);
        verdict("a run nobody selects ends STALLED on its budget, with nothing",
                s.end == Client::RunEnd::stalled && s.count == 0);
        S0::release();
        (void)link_command_mode();
    }

    // `stalled`, the select held low and no clock: the peer's ss_pulse.
    {
        spilink::Params a{};
        a.aux8 = 20;                      // ms before the peer takes the wire
        a.aux16 = 40'000u;                // us it holds it low
        const bool took_cmd = peer_act(spilink::Op::ss_pulse, a);
        (void)become_client(true, true);
        // The peer takes the wire 20 ms after its ack window: watched for
        // 200 ms.
        const bool fell = wait_us([] { return Client::selected(); }, 200'000u);
        Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
        Ruler::reset();
        constexpr uint32_t budget = 5'000u;
        const uint32_t t0 = Ruler::read();
        const Client::Run s = Client::exchange(std::span<const uint8_t>(c_out, 8),
                                               std::span<uint8_t>(c_in, 8), budget);
        const uint32_t took = Ruler::read() - t0;
        RulerLo::disable();
        RulerHi::disable();
        ChCarry::off();
        ChSnap::off();
        const bool still = Client::selected();
        print(serial, "  the select held with no clock: run ", end_name(s.end), " count ", s.count,
              " after ", took, " CLK_PER, ", took / budget, " a count of the budget; the select "
              "still low at its end: ", still ? "yes" : "no", crlf);
        verdict("a run whose select is held low with no clock ends STALLED on its budget, "
                "with nothing, the select still low",
                took_cmd && fell && s.end == Client::RunEnd::stalled && s.count == 0 && still);
        delay_us(clock, 60'000u);         // the pulse is over
        S0::release();
        (void)link_command_mode();
    }

    // `late`, buffer mode: a handler of 300 us lands 100 us after the
    // select's fall - after the first two or three characters (a character
    // and its gap are 30 to 45 us on either peer) - and outlasts the
    // turn's deadline, one transfer, several times over.
    g = {};
    g.seed_a = 0x17;
    g.seed_b = g.want_b = 0xA8;
    g.shape = HoldShape::plain;
    g.offset_us = 100;
    g.spin_us = 300;
    r = client_leg(g);
    print_leg("buffer + BUFWR exchange, a 300 us handler 100 us in", r);
    verdict("a handler longer than a transfer ends the buffer-mode run LATE (TXCIF)",
            r.commanded && r.fired == 1 && r.run.end == Client::RunEnd::late);
    verdict("with the bytes before it in order and exact",
            r.run.count >= 1 && r.run.count < 12 && r.rx_mism == 0);
    verdict("and every answer loaded before it reached the host intact",
            r.reported && (r.host.mism == 0 || r.host.idx >= r.run.count));

    // `late`, normal mode: the handler returns INSIDE a transfer - one whole
    // transfer after the gap it found, and the one it began in, if it began
    // in one, besides - so the turn's write meets it and WRCOL rises
    // (28.3.2.2.1), while IF stands for two transfers and DATA holds the
    // later byte.
    g = {};
    g.buffered = false;
    g.bufwr = false;
    g.seed_a = 0x2A;
    g.seed_b = g.want_b = 0x5F;
    g.shape = HoldShape::into_transfer;
    g.offset_us = 100;
    g.skip = 1;
    r = client_leg(g);
    print_leg("normal exchange, a handler returning inside a transfer", r);
    verdict("NORMAL mode: a handler that returns inside a transfer ends the run LATE - the "
            "turn's write meets the transfer (WRCOL)",
            r.commanded && r.fired == 1 && r.lost == 0 && r.run.end == Client::RunEnd::late);
    verdict("with the bytes it counts in order and exact - the late turn's byte, a later one "
            "than IF announced, left out",
            r.run.count >= 1 && r.rx_mism == 0);

    // Normal mode has no count: a handler that lets a transfer pass and
    // returns in a GAP writes in time for the next one, and nothing marks
    // the byte the run missed.
    g = {};
    g.buffered = false;
    g.bufwr = false;
    g.seed_a = 0x3B;
    g.seed_b = g.want_b = 0x84;
    g.shape = HoldShape::into_gap;
    g.offset_us = 100;
    g.skip = 2;
    r = client_leg(g);
    print_leg("normal exchange, a handler returning in a gap after two transfers", r);
    verdict("NORMAL mode: a handler that returns in a gap is not seen by the run's flags",
            r.commanded && r.fired == 1 && r.lost == 0 && r.run.end != Client::RunEnd::late);

    quiesce();
    (void)link_command_mode();
    verdict("the command channel survives the role swaps", command(spilink::Op::ping));
    quiesce();
}

// ---- w: a pin edge out of STANDBY - the fully asynchronous Px2 ----------------
//
// The I/O multiplexing note of DS40002247B (port.md: "Px2 and Px6 are
// FULLY asynchronous"): a fully asynchronous pin senses an edge with every
// clock stopped, so it wakes the device from any sleep mode on ANY sense;
// a partially asynchronous one, with CLK_PER stopped, wakes only on BOTH
// edges or a level, and then only if the level is still there when the
// wake-up has restarted CLK_PER (18.3.3.1, table 18-4 and its note). The
// edges come from the OTHER board: its host_burst (spi_link.hpp) drives
// PE3 low for the burst - the select - and clocks SCK on PE2, mode 0 (SCK
// idles low, its first edge rising), with this board's SPI released and
// the four pads plain inputs. One burst per leg, the core in STANDBY
// through the lead-in, the RTC PIT (CLK_RTC, alive in standby) the
// counted backstop - CLK_PER is stopped, nothing else can end the sleep:
// PE2 RISING, PE2 FALLING, PE3 FALLING (the control: the select's fall
// happens - the peer's report says it clocked the burst - and no
// interrupt follows), PE3 BOTHEDGES. THE BURST'S LENGTH IS THE NOTE'S: a
// standby wake on the crystal with its RUNSTDBY clear takes 1.5 ms
// (docs/avrxt/platform.md, the latency table), so the select is held low
// for 160 characters at the peer's 750 kHz and 20 us gaps - 4.9 ms.

volatile bool wake_watch = false;     ///< PORTE's vector counts the wake (letter w)
volatile uint8_t wake_pins = 0;       ///< bit 0 PE2's flag, bit 1 PE3's, at the entry
volatile uint8_t wake_irqs = 0;
volatile uint8_t pit_irqs = 0;

struct PinWake {
    bool commanded = false;
    uint8_t wfis = 0;
    uint8_t pins = 0;
    uint8_t irqs = 0;
    bool backstop = false;
    bool reported = false;
    spilink::Report host{};
};

PinWake pin_wake(PinSense sck, PinSense ss) {
    PinWake w{};
    // The backstop: the PIT on OSC32K at 2 Hz, synchronized to one of its
    // own interrupts first (its first one lands anywhere in a period,
    // 26.5.2.2), so the sleep below has 500 ms ahead of it against a burst
    // some 50 ms away (the command's round trip, then 40 ms of lead).
    RtcClock::select(RtcSource::osc32k);
    Pit::init(PitPeriod::cyc16384);
    const uint8_t p0 = pit_irqs;
    // One period of the 2 Hz PIT on OSC32K - 500 ms, give or take the
    // oscillator's ten per cent - waited for a second; a PIT that never
    // ticks has no backstop to offer, and the leg is not run.
    if (!wait_us([p0] { return pit_irqs != p0; }, 1'000'000u)) {
        Pit::enable_interrupt(false);
        verdict("the 2 Hz PIT, the sleep's backstop, ticks", false);
        return w;
    }
    spilink::Params a{};
    a.count = 160;
    a.ms = 300;
    a.seed_a = 0x31;
    a.seed_b = 0x00;
    a.pattern = spilink::pattern_counting;
    a.aux8 = 40;
    a.aux16 = 64;
    w.commanded = peer_act(spilink::Op::host_burst, a);
    if (!w.commanded) {
        Pit::enable_interrupt(false);
        return w;
    }
    S0::release();
    Ss::invert(false);
    Ss::input(PinPull::up);
    Sck::input();
    Mosi::input();
    Miso::input();
    Sck::sense(PinSense::none);
    Ss::sense(PinSense::none);
    Sck::clear_flag();
    Ss::clear_flag();
    wake_pins = 0;
    wake_irqs = 0;
    wake_watch = true;
    Sck::sense(sck);
    Ss::sense(ss);
    // A console still sending would wake the core on its own vector: no
    // sleep without the drain (no sleep counted, which every verdict of
    // the letter fails on).
    const bool drained = quiet();
    const uint8_t p1 = pit_irqs;
    while (drained && w.wfis < 8u) {
        cli();
        if (wake_irqs != 0u || pit_irqs != p1) {
            sei();
            break;
        }
        Sleep::arm(SleepMode::standby);
        sei();
        Sleep::sleep();
        Sleep::disarm();
        ++w.wfis;
    }
    wake_watch = false;
    Sck::sense(PinSense::none);
    Ss::sense(PinSense::none);
    Pit::enable_interrupt(false);
    w.pins = wake_pins;
    w.irqs = wake_irqs;
    w.backstop = pit_irqs != p1;
    delay_us(clock, 20'000u);             // the burst over before this end hosts again
    (void)link_command_mode();
    w.reported = peer_report(w.host);
    return w;
}

void print_wake(const char* name, const PinWake& w) {
    print(serial, "  ", name, ": ", w.wfis, " sleep(s), pin interrupts ", w.irqs, " (PE2 ",
          (w.pins & 1u) ? 1 : 0, ", PE3 ", (w.pins & 2u) ? 1 : 0, "), the backstop ",
          w.backstop ? "FIRED" : "silent", "; the peer clocked ", w.host.count, crlf);
}

void tw_pin_wake() {
    if constexpr (all_pins_fully_async) {
        print(serial, "w a pin edge out of STANDBY: PE2 and PE3 on every sense (on the AVR EA "
                      "every pin is fully asynchronous) - the peer's host_burst driving them", crlf);
    } else {
        print(serial, "w a pin edge out of STANDBY: PE2 (fully asynchronous) on every sense, PE3 "
                      "(partially) on both edges only - the peer's host_burst driving them", crlf);
    }
    quiesce();
    if (!ensure_link()) {
        verdict("no peer answered on ", peer_wire, false);
        return;
    }
    const PinWake r = pin_wake(PinSense::rising, PinSense::none);
    print_wake("PE2 rising", r);
    verdict("PE2 RISING wakes STANDBY: one sleep, its own interrupt, the backstop silent",
            r.commanded && r.wfis == 1u && r.irqs == 1u && r.pins == 1u && !r.backstop &&
                r.reported && r.host.count == 160u);
    const PinWake f = pin_wake(PinSense::falling, PinSense::none);
    print_wake("PE2 falling", f);
    verdict("PE2 FALLING wakes STANDBY too: a fully asynchronous pin on either edge",
            f.commanded && f.wfis == 1u && f.irqs == 1u && f.pins == 1u && !f.backstop &&
                f.reported && f.host.count == 160u);
    const PinWake c = pin_wake(PinSense::none, PinSense::falling);
    print_wake("PE3 falling", c);
    if constexpr (all_pins_fully_async) {
        // The AVR EA: every pin senses asynchronously (DS40002443A
        // 18.3.3.1), PE3 included - the DA/DB's control becomes a wake.
        verdict("on the AVR EA PE3's falling edge wakes STANDBY too: every pin is fully "
                "asynchronous there",
                c.commanded && c.wfis == 1u && c.irqs == 1u && c.pins == 2u && !c.backstop &&
                    c.reported && c.host.count == 160u);
    } else {
        verdict("THE CONTROL: PE3's falling edge - the select really fell, the peer clocked its "
                "burst - does NOT wake STANDBY: a partially asynchronous pin's edge sense needs "
                "CLK_PER, and the backstop ends the sleep",
                c.commanded && c.irqs == 0u && c.backstop && c.reported && c.host.count == 160u);
    }
    const PinWake b = pin_wake(PinSense::none, PinSense::both);
    print_wake("PE3 both edges", b);
    if constexpr (all_pins_fully_async) {
        verdict("and PE3 on BOTH edges as well",
                b.commanded && b.wfis == 1u && b.irqs == 1u && b.pins == 2u && !b.backstop &&
                    b.reported && b.host.count == 160u);
    } else {
        verdict("and PE3 on BOTH edges does wake it: the partially asynchronous pin's one way out",
                b.commanded && b.wfis == 1u && b.irqs == 1u && b.pins == 2u && !b.backstop &&
                    b.reported && b.host.count == 160u);
    }
    quiesce();
    (void)link_command_mode();
}


// ---- x - the select's rule, and the sum that would wrap -----------------------

/**
 * WHEN A REQUEST ENDS THE WIRE HAS ENDED: right after start() returns, the SCK
 * pad must already rest at the mode's idle level. Modes 0..3, the read shape
 * (the receive FIFO drained by count) and the write shape, with the select (PE3)
 * and with a null one, at CLK_PER/128 (a bit 128 cycles, half of it 64) and
 * CLK_PER/16, eight frames a request, MISO held high by this board's PORT.
 *
 * THE BOUND, derived: the burst ends on TXCIF, and an end half a bit early
 * would leave the last edge 64 cycles after it at CLK_PER/128. The pad is read
 * after the burst's tail - one to three DATA reads, the select's store, the
 * return - a few tens of cycles, inside those 64; the instrument is marginal
 * there and blind at /16. So the SPI's own SCK event counted on TCB1 is the
 * second witness, with no latency: its count read at the end and again 1 ms
 * later must agree - the rising edges in modes 2 and 3, whose last edge rises,
 * and in modes 0 and 1, whose last edge falls, the falling ones: the event
 * inverted by a LUT (CCL LUT0, NOT of its event input A, no clock, no pin)
 * onto channel 5, the counter on that.
 *
 * THE SUM THAT WOULD WRAP: a command of one and 65535 data frames, 65536 in
 * all, polled at CLK_PER/4 - the ruler must count the wire's 65536 x 32 cycles,
 * where a sum taken in sixteen bits read the request as empty and returned
 * spi_ok with nothing on the wire.
 */
void tx_select() {
    print(serial, "x the select's rule (SCK idle when a request ends), and a request of 65536 frames",
          crlf);
    quiesce();
    verdict("engine init on ALT1", Host::init(clock));
    miso_level(true);
    Ss::set();
    Ss::output();
    uint16_t early_pad = 0, early_edges = 0, rows = 0;
    for (uint8_t m = 0; m < 4u; ++m) {
        const SpiMode mode = static_cast<SpiMode>(m);
        const bool idle = (m & 0x02u) != 0u;
        for (const SpiClock c : {SpiClock::div128, SpiClock::div16}) {
            for (uint8_t read = 0; read < 2u; ++read) {
                for (uint8_t cs = 0; cs < 2u; ++cs) {
                    if (!quiet()) {
                        Host::release();
                        miso_level(false);
                        Ss::input();
                        return;
                    }
                    ChSck::source(S0::SckEvent{});
                    if (idle) {
                        SckCount::init(ChSck{});
                    } else {
                        // The falling edges: SCK's event inverted by LUT0.
                        Ccl::disable();
                        Lut<0>::init({.in0 = LutInput::event_a, .truth = 0x01});
                        Lut<0>::event_a_on(ChSck{});
                        Ccl::enable();
                        ChFall::source(Lut<0>::OutEvent{});
                        SckCount::init(ChFall{});
                    }
                    SckCount::reset();
                    const Host::Request r{cs ? Ss::ref() : PinRef{}, {}, {}, 0, {},
                                          read ? lend<Lease::reply>(eng_rx) : Borrowed<uint8_t, Lease::reply>{},
                                          8, {}, c, mode, SpiEngine::polled, 0};
                    (void)Host::start(r);
                    const bool sck = Sck::read();
                    const uint16_t at_end = SckCount::count();
                    delay_us(clock, 1000);
                    const uint16_t later = SckCount::count();
                    T1::disable();
                    ChSck::off();
                    ChFall::off();
                    Ccl::disable();
                    ++rows;
                    const bool pad_ok = sck == idle;
                    const bool edges_ok = later == at_end;
                    if (!pad_ok && c == SpiClock::div128) ++early_pad;
                    if (!edges_ok) ++early_edges;
                    if (!pad_ok || !edges_ok) {
                        print(serial, "    mode ", m, c == SpiClock::div128 ? " /128" : " /16",
                              read ? " read " : " write", cs ? " cs  " : " null", ": SCK ",
                              sck ? "high" : "low", idle ? ", rising" : ", falling",
                              " SCK edges after the end ", later - at_end, crlf);
                    }
                }
            }
        }
    }
    print(serial, "  ", rows, " requests: the pad not idle at the end at /128 ", early_pad,
          ", an SCK edge after the end (rising in modes 2 and 3, falling in 0 and 1) ", early_edges, crlf);
    verdict("THE SELECT'S RULE: every request of the four modes, read and write, with a select and "
            "without, ends with SCK idle (/128) and no SCK edge after it (the mode's last edge, "
            "both rates)",
            early_pad == 0u && early_edges == 0u);

    if (!quiet()) {
        Host::release();
        miso_level(false);
        Ss::input();
        return;
    }
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Ruler::reset();
    static const uint8_t one[1] = {0x2C};
    const uint32_t t0 = Ruler::read();
    const bool sync = Host::start({{}, {}, lend<Lease::reply>(one), 1, {}, {}, 65535u, {},
                                   SpiClock::div4, SpiMode::mode0, SpiEngine::polled, 0});
    const uint32_t took = Ruler::read() - t0;
    RulerLo::disable();
    RulerHi::disable();
    ChCarry::off();
    ChSnap::off();
    print(serial, "  1 + 65535 frames at CLK_PER/4: ", took, " cycles against the wire's ", 65536UL * 32UL,
          ", status ", Host::status(), crlf);
    verdict("cmd_len + len = 65536: all of it on the wire, not an empty request",
            sync && Host::status() == spi_ok && took >= 65536UL * 32UL);
    Host::release();
    miso_level(false);
    Ss::input();
}

// ---- the menu ----------------------------------------------------------------

void register_tests() {
    if constexpr (brio::test_letters_carry_any("klmnopqrsuvw")) {
        bench.peer_proof(ensure_link, peer_wire);
    }
    bench.letter(key<'a'>(), "routes", ta_routes);
    bench.letter(key<'b'>(), "bit rates", tb_rates);
    bench.letter(key<'c'>(), "data path", tc_data);
    bench.letter(key<'d'>(), "modes", td_modes);
    bench.letter(key<'e'>(), "write collision", te_wrcol);
    bench.letter(key<'f'>(), "buffer mode", tf_buffer);
    bench.letter(key<'g'>(), "host demotion", tg_demotion);
    bench.letter(key<'h'>(), "isr bodies", th_interrupts);
    bench.letter(key<'i'>(), "rebase", ti_rebase);
    bench.letter(key<'j'>(), "engine", tj_engine);
    bench.letter(key<'K'>(), "the refusal through the arbiter", tK_arbiter);
    bench.letter(key<'C'>(), "a ceiling the faster clock cannot honour", tC_ceiling);
    bench.letter(key<'D'>(), "the client's CLK_PER/6 readback", tD_client_ceiling);
    bench.letter(key<'t'>(), "the untaken read", tt_untaken);
    bench.letter(key<'x'>(), "the select's rule, and a request of 65536 frames", tx_select);
    bench.second_letter(key<'k'>(), "bring-up", tk_bringup);
    bench.second_letter(key<'l'>(), "client matrix", tl_matrix);
    bench.second_letter(key<'m'>(), "rates and the client ceiling", tm_rates);
    bench.second_letter(key<'n'>(), "mismatches", tn_mismatch);
    bench.second_letter(key<'o'>(), "SS mid-byte", to_ss_midbyte);
    bench.second_letter(key<'p'>(), "undrained client", tp_loss);
    bench.second_letter(key<'q'>(), "real demotion", tq_demotion);
    bench.second_letter(key<'r'>(), "Host SPI", tr_mspi);
    bench.second_letter(key<'s'>(), "rebase", ts_rebase);
    bench.second_letter(key<'u'>(), "back to back", tu_back_to_back);
    bench.second_letter(key<'v'>(), "this board as the client", tv_client);
    bench.second_letter(key<'w'>(), "a pin edge out of STANDBY", tw_pin_wake);
}

void help() {
    print(serial, "test_avr_spi: z = the single-board letters, y = the two-board ones", crlf);
    bench.menu();
    print(serial, "  NO WIRES of its own: PE0..PE3 (SPI0 ALT1) to the peer board's SPI - "
                  "an AVR's PE0..PE3 straight across, or a SAM C21's PA16, PA18, PA19, PA17. "
                  "The peer board runs `spi_peer`, which stays DARK - it drives MISO only for "
                  "one answer window - so z passes with the peer attached", crlf);
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }

ISR(SPI0_INT_vect) {
    if (buffer_isr) {
        isr_flags = S0::take_buffer();      // TXCIF/SSIF/BUFOVF written one
        const uint8_t d = S0::read();       // RXCIF follows the data
        if (isr_flags & SPI_RXCIF_bm) isr_data = d;
        if (isr_idx < 12) { isr_bytes[isr_idx] = d; isr_flag_log[isr_idx] = isr_flags; isr_idx = isr_idx + 1; }
    } else {
        const auto r = S0::take_normal();   // INTFLAGS then DATA: the clear sequence
        isr_flags = r.flags;
        isr_data = r.data;
    }
    isr_count = isr_count + 1;
}

ISR(TCB2_INT_vect) {
    T2::clear_capt();
    T2::disable();                          // one shot: the request's own delay
    uint8_t n = hold_turns;
    if (n != 0) __asm__ __volatile__("1: dec %0\n\tbrne 1b" : "+r"(n));
}

/// The select's falling edge (letter v's hold): TCA1 started for the
/// offset, the edge's sense dropped so the burst's close does not count.
ISR(PORTE_PORT_vect) {
    if (wake_watch) {
        // Letter w: which pad woke the core, then both senses off.
        wake_pins = static_cast<uint8_t>((Sck::flag() ? 1u : 0u) | (Ss::flag() ? 2u : 0u));
        wake_irqs = static_cast<uint8_t>(wake_irqs + 1u);
        Sck::sense(PinSense::none);
        Ss::sense(PinSense::none);
        Sck::clear_flag();
        Ss::clear_flag();
        return;
    }
    Ss::clear_flag();
    Ss::sense(PinSense::none);
    if (hold_shape == HoldShape::off) return;
    (void)Hold::init({.mode = TcaMode::normal, .clock = TcaClock::div1, .period = hold_offset});
    Hold::enable_ovf_interrupt(true);
}

/// The hold itself.
ISR(TCA1_OVF_vect) {
    Hold::ovf();
    Hold::enable_ovf_interrupt(false);
    Hold::disable();
    hold_fired = static_cast<uint8_t>(hold_fired + 1u);
    const HoldShape shape = hold_shape;
    if (shape == HoldShape::off) return;
    uint16_t n = hold_spin;
    if (n != 0) __asm__ __volatile__("1: sbiw %0, 1\n\tbrne 1b" : "+w"(n));
    if (shape == HoldShape::plain) return;
    uint16_t budget = 60000u;
    bool ok = sck_gap(budget);
    // Let `skip` transfers pass: eight rising edges each (mode 0).
    const uint8_t edges = static_cast<uint8_t>(8u * hold_skip);
    for (uint8_t e = 0; ok && e < edges; ++e) {
        ok = sck_level(true, budget) && sck_level(false, budget);
    }
    if (ok && shape == HoldShape::into_transfer) {
        ok = sck_level(true, budget);         // the next transfer has started
    } else if (ok) {
        ok = sck_gap(budget);                 // the last of them is over
    }
    if (!ok) hold_lost = static_cast<uint8_t>(hold_lost + 1u);
}

ISR(RTC_PIT_vect) {
    (void)Pit::take_flag();
    pit_irqs = static_cast<uint8_t>(pit_irqs + 1u);
}

ISR(TCB0_INT_vect) {
    const uint16_t t = SckMeter::period_ticks();
    last_ticks = t;
    captures = captures + 1;
    if (captures > 2 && t < min_ticks) min_ticks = t;
}

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ruler::init(TcbClock::div1, ChCarry{}, ChSnap{});   // running from boot: a clock round's bound
    Ruler::reset();
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    print(serial, crlf, "test_avr_spi - SPI test suite (board ", board,
          ", clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
          at24 ? " 24 MHz, silicon rev " : " 20 MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
    register_tests();
    help();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
