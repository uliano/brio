// test_avr_i2c_eeprom - the 24Cxx EEPROM driver (devices/eeprom24.hpp) on the
// 64-pin board's CAT24C256 (boards/db64/board.hpp's I2cEeprom: the part, its
// address 0x50; TWI1 on PF2/PF3 with the board's pull-ups), through the I2cBus
// arbiter and the real kernel. Nothing to wire: the part is on the board.
//
// Every byte a letter writes is read back and checked. The bytes are a
// pattern numbered by address and salted with a byte the letter derives
// from what it finds there (the salt one more than the last run's), so a
// write that did nothing, a page written at the wrong address or a stale
// read fails, and every run changes the cells a previous run of this suite
// left.
//
// What it asks:
//   a  a probe; a run inside one page written and read back.
//   b  a run of 208 bytes from the middle of a page, across three page
//      ends; the 16 bytes on each side read before and after, unchanged.
//   c  the part's last byte written and read back; a run one byte past the
//      end refused out_of_range, with no entry of the TWI vector meanwhile.
//   d  eight page writes, each write cycle's polls judged against the bound
//      the part's tWR and the tick's tolerance give (below), the cycle's
//      length printed; then the eight pages read back in one run.
//   e  a part busy at a run's start, staged every run: a raw page write
//      through the bus (its STOP starts the part's cycle), and at its
//      answer the driver's read of that page - whose first tenure meets the
//      part busy - judged waited out exactly once (busy_waits()), the page
//      whole and new.
//   f  two requesters posting at once - a write, then a read of the same
//      page - answered in that order, the read seeing the new bytes; at
//      400 kHz judged, at 1 MHz printed.
//   g  the core's cycles: one page written with every turn of the kernel
//      that dispatches the object alone timed on TCB2 + TCB3 cascaded at
//      CLK_PER - the piece, the tenure's answer, two turns a poll - printed
//      beside the release listing's count; the page answered and read back
//      judged.
//
// THE POLL BOUND OF d. The part's sheet bounds its write cycle, tWR <= 5 ms
// (CAT24C256/D Rev. 16, Table 6). The driver's poll period is one tick here
// (asserted below), and its k-th poll leaves more than k - 1 tick periods
// after its timer was armed, which is after the write's STOP
// (kernel/time_event.hpp, "When a timer matures"). The tick is the RTC PIT
// at a nominal 1024 Hz off CLK_RTC, the internal OSC32K unless a crystal
// runs, and the OSC32K may run anywhere in 29.5..36 kHz (docs/avrxt/
// clkctrl.md): at 36 kHz a tick is 0.889 ms, so a poll with k - 1 >=
// ceil(5 ms / 0.889 ms) = 6 periods (5.33 ms) leaves after any cycle inside
// the sheet, and a healthy part answers by poll 7 - the same 7 at the
// nominal rate. A firing is skipped only while a poll is still on the bus,
// and a poll at 100 kHz is 0.1 ms against a period of 0.89 ms or more: no
// firing is skipped here.
//
// THE WAITS. Every run is awaited through util/test_wait.hpp's wait_ticks,
// the kernel pumped in its condition, against a budget of the driver's own
// worst case: per page, the tenure's wire time at the run's speed (nine bit
// times a byte) plus max_polls poll periods plus two ticks of arming phase
// and dispatch, the read's wire time likewise.
//
// Console on USART2 ALT1 (PF4/PF5) at 460800. Commands: ? for the menu,
// z = every letter.
//
// build: boards = db64
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "devices/eeprom24.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using P = AvrPlatform;
using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;
TestBench<Serial> bench;

static_assert(board::i2c_bus && board::i2c_eeprom,
              "test_avr_i2c_eeprom needs the board's standard bus and its EEPROM (board.hpp)");
static_assert(board::i2c_twi == 1, "the vector bound below is TWI1's");
static_assert(board::console_usart == 2 && board::console_route == UsartRoute::alt1,
              "the vectors bound below are USART2's");

using Host = I2cHost<board::i2c_twi, board::i2c_route>;
using Bus = I2cBus<Host, P, 4>;
using Part = board::I2cEeprom::Part;

/// The driver as a program writes it: the board's device and its bus, the
/// default speed (100 kHz). Two more on the same part for f's speeds, used
/// one at a time.
using Ee = Eeprom24<board::I2cEeprom, Bus>;
using Ee400 = Eeprom24<board::I2cEeprom, Bus, {.speed = I2cSpeed::fast_400k}>;
using Ee1m = Eeprom24<board::I2cEeprom, Bus, {.speed = I2cSpeed::fast_plus_1m}>;

/// Every answer, counted in arrival order across both requesters.
uint8_t answers_seen = 0;

template <int tag>
struct Requester : Fsm<Requester<tag>, EepromDone> {
    using Base = Fsm<Requester<tag>, EepromDone>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 4, P> queue;
    static inline EepromDone last{};
    static inline uint8_t count = 0;
    static inline uint8_t order = 0;   ///< answers_seen when this one's last answer came
    static void init() {
        count = 0;
        Base::start(&only);
    }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(e,
            [](EepromDone d) {
                last = d;
                ++count;
                order = ++answers_seen;
                return Base::handled();
            },
            [](auto) { return Base::handled(); });
    }
};
using R0 = Requester<0>;
using R1 = Requester<1>;

/// e's raw writer: a page through the bus with no driver, and at its answer
/// (the STOP made, the part's cycle running) the driver's read of the page.
struct RawWriter : Fsm<RawWriter, I2cDone> {
    static inline EventQueue<Event, 2, P> queue;
    static inline uint8_t status = 0xFF;
    static inline uint8_t* into = nullptr;
    static inline uint16_t at = 0;
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return match(e,
            [](I2cDone d) {
                status = d.status;
                if (d.status == i2c_ok) {
                    // (void): the object's queue is empty in letter e (quiesce()),
                    // and a refused post would show as the read never answered.
                    (void)post<Ee>(EepromRead{.at = at, .into = lend<Lease::reply>(into), .len = 64,
                                              .reply = reply_to<R0, EepromDone>()});
                }
                return handled();
            },
            [](auto) { return handled(); });
    }
};

using K = Tenuto<P, R0, R1, RawWriter, Ee, Ee400, Ee1m, Bus>;

volatile uint8_t twi_entries = 0;   ///< TWI1 host vector entries
volatile uint8_t twi_done = 0;      ///< of them, the ones that ended a tenure

// ---- the waits ------------------------------------------------------------------

/// One turn of the kernel loop, minus the sleep.
void pump() {
    TimeEvents<P>::process();
    (void)K::step();
}

/// Ticks covering `bytes` wire bytes of nine bit times at `hz`, rounded up,
/// and one more for the phase of the tick the wait starts in.
constexpr uint32_t wire_ticks(uint32_t bytes, uint32_t hz) {
    return ticks_from_ms<P>((bytes * 9u * 1000u + hz - 1u) / hz) + 1u;
}

/// The worst case of a write of `pages` pieces at `hz`: per piece its
/// tenure, the driver's whole poll bound and two ticks of arming phase and
/// dispatch (the file header's "THE WAITS").
constexpr uint32_t write_budget(uint32_t pages, uint32_t hz) {
    return pages * (wire_ticks(1u + Part::address_bytes + Part::page, hz) +
                    Ee::max_polls * Ee::poll_period_ticks + 2u);
}

/// The worst case of a read of `len` bytes at `hz`: its tenures' wire time
/// (two device addresses and the memory address each, 255 bytes a tenure)
/// plus a busy part's whole poll bound and two ticks.
constexpr uint32_t read_budget(uint32_t len, uint32_t hz) {
    const uint32_t tenures = len / Ee::read_chunk + 1u;
    return wire_ticks(len + tenures * (2u + Part::address_bytes), hz) +
           Ee::max_polls * Ee::poll_period_ticks + 2u;
}

/// Pump until requester R holds `n` answers, within `budget` ticks.
template <typename R>
bool await(uint8_t n, uint32_t budget) {
    return wait_ticks<P>([n] {
        pump();
        return R::count >= n;
    }, budget);
}

// ---- the runs ---------------------------------------------------------------

uint8_t out[512];
uint8_t in[512];

uint8_t pattern(uint32_t a, uint8_t salt) {
    return static_cast<uint8_t>((a * 7u) ^ (a >> 8) ^ salt);
}

template <typename E, typename R>
bool read_run(uint32_t at, uint16_t len, uint32_t hz) {
    for (uint16_t i = 0; i < len; ++i) {
        in[i] = 0;
    }
    const uint8_t n = static_cast<uint8_t>(R::count + 1u);
    if (!post<E>(EepromRead{.at = at, .into = lend<Lease::reply>(in), .len = len,
                            .reply = reply_to<R, EepromDone>()})) {
        return false;
    }
    return await<R>(n, read_budget(len, hz));
}

template <typename E, typename R>
bool write_run(uint32_t at, uint16_t len, uint32_t hz) {
    const uint8_t n = static_cast<uint8_t>(R::count + 1u);
    if (!post<E>(EepromWrite{.at = at, .from = lend<Lease::reply>(static_cast<const uint8_t*>(out)),
                             .len = len, .reply = reply_to<R, EepromDone>()})) {
        return false;
    }
    const uint32_t pieces = (at % Part::page + len + Part::page - 1u) / Part::page;
    return await<R>(n, write_budget(pieces, hz));
}

/// The salt for the run at `at`: one more than the one the last run left
/// there, read from the byte the pattern puts at `at` (0 after an erase).
uint8_t next_salt(uint32_t at) {
    if (!read_run<Ee, R0>(at, 1, 100'000u) || R0::last.status != EepromStatus::ok) {
        return 0x5A;
    }
    return static_cast<uint8_t>((in[0] ^ pattern(at, 0)) + 1u);
}

void fill_out(uint32_t at, uint16_t len, uint8_t salt) {
    for (uint16_t i = 0; i < len; ++i) {
        out[i] = pattern(at + i, salt);
    }
}

/// How many of `len` bytes read back differ from out[].
uint16_t wrong(uint16_t len) {
    uint16_t w = 0;
    for (uint16_t i = 0; i < len; ++i) {
        if (in[i] != out[i]) {
            ++w;
        }
    }
    return w;
}

/// The run's own verdicts: answered, ok, every byte moved.
bool judge_done(const char* what, bool answered, uint16_t len) {
    bench.verdict(what, " answered within its budget", answered);
    if (!answered) {
        bench.skip("its status: no answer");
        bench.skip("its bytes moved: no answer");
        return false;
    }
    bench.equals("its status (0 = ok)", static_cast<uint8_t>(R0::last.status),
                 static_cast<uint8_t>(EepromStatus::ok));
    bench.equals("its bytes moved", R0::last.moved, len, "bytes");
    return R0::last.status == EepromStatus::ok && R0::last.moved == len;
}

void quiesce() {
    cli();
    TimeEvents<P>::clear_all();
    while (R0::queue.pop().has_value()) {
    }
    while (R1::queue.pop().has_value()) {
    }
    while (Ee::queue.pop().has_value()) {
    }
    while (Ee400::queue.pop().has_value()) {
    }
    while (Ee1m::queue.pop().has_value()) {
    }
    while (Bus::queue.pop().has_value()) {
    }
    while (RawWriter::queue.pop().has_value()) {
    }
    sei();
    K::init_all();
    answers_seen = 0;
}

// ---- the letters --------------------------------------------------------------

constexpr uint32_t at_a = 0x4008;
constexpr uint32_t at_b = 0x4120;            // mid-page: 32 bytes into page 0x4100
constexpr uint16_t len_b = 3u * 64u + 16u;   // to 0x41F0: three page ends crossed
constexpr uint32_t at_d = 0x4400;            // eight pages
constexpr uint32_t at_e = 0x4800;
constexpr uint32_t at_f = 0x4A00;

void ta_page() {
    print(serial, "a a probe, then a run inside one page", crlf);
    quiesce();
    bench.owes(7);
    const bool probed = read_run<Ee, R0>(0, 0, 100'000u);
    bench.verdict("the probe answered", probed);
    bench.verdict("the probe found the part", probed && R0::last.status == EepromStatus::ok);
    const uint8_t salt = next_salt(at_a);
    fill_out(at_a, 32, salt);
    if (!judge_done("the write of 32 bytes at 0x4008", write_run<Ee, R0>(at_a, 32, 100'000u), 32)) {
        bench.skip_rest("the write failed");
        return;
    }
    print(serial, "  salt ", hex(salt), crlf);
    const bool got = read_run<Ee, R0>(at_a, 32, 100'000u) && R0::last.status == EepromStatus::ok;
    bench.verdict("the read back answered ok", got);
    bench.equals("bytes read back wrong", wrong(32), 0, "bytes");
}

void tb_three_ends() {
    print(serial, "b a run across three page ends, its neighbours unchanged", crlf);
    quiesce();
    bench.owes(8);
    uint8_t before[32];
    const bool lo = read_run<Ee, R0>(at_b - 16u, 16, 100'000u) && R0::last.status == EepromStatus::ok;
    for (uint8_t i = 0; i < 16; ++i) before[i] = in[i];
    const bool hi = read_run<Ee, R0>(at_b + len_b, 16, 100'000u) && R0::last.status == EepromStatus::ok;
    for (uint8_t i = 0; i < 16; ++i) before[16 + i] = in[i];
    bench.verdict("the neighbours read before", lo && hi);
    const uint8_t salt = next_salt(at_b);
    fill_out(at_b, len_b, salt);
    if (!judge_done("the write of 208 bytes at 0x4120", write_run<Ee, R0>(at_b, len_b, 100'000u), len_b)) {
        bench.skip_rest("the write failed");
        return;
    }
    const bool got = read_run<Ee, R0>(at_b, len_b, 100'000u) && R0::last.status == EepromStatus::ok;
    bench.verdict("the run read back ok", got);
    bench.equals("bytes of the run read back wrong", wrong(len_b), 0, "bytes");
    uint8_t changed = 0;
    const bool lo2 = read_run<Ee, R0>(at_b - 16u, 16, 100'000u) && R0::last.status == EepromStatus::ok;
    for (uint8_t i = 0; i < 16; ++i) changed = static_cast<uint8_t>(changed + (in[i] != before[i] ? 1u : 0u));
    const bool hi2 = read_run<Ee, R0>(at_b + len_b, 16, 100'000u) && R0::last.status == EepromStatus::ok;
    for (uint8_t i = 0; i < 16; ++i) changed = static_cast<uint8_t>(changed + (in[i] != before[16 + i] ? 1u : 0u));
    bench.verdict("the neighbours read after", lo2 && hi2);
    bench.equals("neighbour bytes changed", changed, 0, "bytes");
}

void tc_end() {
    print(serial, "c the part's last byte, and one byte past it refused", crlf);
    quiesce();
    bench.owes(7);
    constexpr uint32_t last = Part::bytes - 1u;
    const uint8_t salt = next_salt(last);
    fill_out(last, 1, salt);
    judge_done("the write of the last byte", write_run<Ee, R0>(last, 1, 100'000u), 1);
    const bool got = read_run<Ee, R0>(last, 1, 100'000u) && R0::last.status == EepromStatus::ok;
    bench.verdict("the last byte read back ok", got && in[0] == out[0]);
    const uint8_t entries = twi_entries;
    const bool refused = read_run<Ee, R0>(last, 2, 100'000u);
    bench.verdict("a read one byte past the end answered out_of_range",
                  refused && R0::last.status == EepromStatus::out_of_range && R0::last.moved == 0);
    const bool refused_w = write_run<Ee, R0>(Part::bytes, 1, 100'000u);
    bench.verdict("a write at the end answered out_of_range",
                  refused_w && R0::last.status == EepromStatus::out_of_range);
    bench.equals("TWI vector entries meanwhile", static_cast<uint8_t>(twi_entries - entries), 0);
}

void td_polls() {
    print(serial, "d eight write cycles, their polls against the sheet's tWR", crlf);
    quiesce();
    bench.owes(4);
    static_assert(Ee::poll_period_ticks == 1, "the bound below counts one tick a poll");
    // The fastest tick: OSC32K at 36 kHz, 1024 x 36000 / 32768 = 1125 Hz.
    constexpr uint32_t fast_tps = (1024ul * 36'000u + 32'767u) / 32'768u;
    // bound = ceil(tWR x fast_tps) + 1 = ceil(5 x 1.125) + 1 = 6 + 1 = 7 polls
    // (the file header's "THE POLL BOUND OF d").
    constexpr uint32_t bound = (Part::write_cycle_ms * fast_tps + 999u) / 1000u + 1u;
    static_assert(bound == 7);
    uint8_t ok = 0, max_polls = 0, min_polls = 0xFF;
    uint16_t max_ticks = 0, min_ticks = 0xFFFF;
    const uint8_t salt = next_salt(at_d);
    fill_out(at_d, 512, salt);
    for (uint8_t k = 0; k < 8; ++k) {
        const uint32_t at = at_d + 64u * k;
        // One page per run, from out[] at its own offset. (void): one run at a
        // time into an empty queue; a refusal shows as the run never answered.
        const uint8_t n = static_cast<uint8_t>(R0::count + 1u);
        (void)post<Ee>(EepromWrite{.at = at, .from = lend<Lease::reply>(static_cast<const uint8_t*>(out + 64u * k)),
                                   .len = 64, .reply = reply_to<R0, EepromDone>()});
        if (await<R0>(n, write_budget(1, 100'000u)) && R0::last.status == EepromStatus::ok &&
            R0::last.moved == 64) {
            ++ok;
            const uint8_t p = Ee::last_polls();
            const uint16_t t = Ee::last_cycle_ticks();
            max_polls = p > max_polls ? p : max_polls;
            min_polls = p < min_polls ? p : min_polls;
            max_ticks = t > max_ticks ? t : max_ticks;
            min_ticks = t < min_ticks ? t : min_ticks;
        }
    }
    bench.equals("page writes answered ok", ok, 8);
    bench.at_most("most polls in a cycle", max_polls, bound);
    print(serial, "  polls per cycle ", min_polls, " to ", max_polls, "; each cycle seen over after ",
          min_ticks, " to ", max_ticks, " ticks from the STOP (one poll period of resolution)", crlf);
    const bool got = read_run<Ee, R0>(at_d, 512, 100'000u) && R0::last.status == EepromStatus::ok;
    bench.verdict("the eight pages read back ok in one run", got);
    bench.equals("bytes of the eight pages read back wrong", wrong(512), 0, "bytes");
}

uint8_t raw_tx[2 + 64];

void te_busy() {
    print(serial, "e a part busy at a run's start: a raw page write, then the driver's read", crlf);
    quiesce();
    bench.owes(4);
    const uint8_t salt = next_salt(at_e);
    fill_out(at_e, 64, salt);
    raw_tx[0] = static_cast<uint8_t>(at_e >> 8);
    raw_tx[1] = static_cast<uint8_t>(at_e & 0xFFu);
    for (uint8_t i = 0; i < 64; ++i) {
        raw_tx[2 + i] = out[i];
        in[i] = 0;
    }
    RawWriter::status = 0xFF;
    RawWriter::into = in;
    RawWriter::at = static_cast<uint16_t>(at_e);
    const uint8_t waits = Ee::busy_waits();
    const uint8_t n = static_cast<uint8_t>(R0::count + 1u);
    // (void): the bus's queue is empty after quiesce(); a refusal would show
    // as the raw write's status left at 0xFF.
    (void)post<Bus>(Host::Request{board::I2cEeprom::address, lend<Lease::reply>(static_cast<const uint8_t*>(raw_tx)), 66,
                                  {}, 0, reply_to<RawWriter, I2cDone>(), I2cSpeed::standard_100k});
    const bool answered = await<R0>(n, write_budget(1, 100'000u) + read_budget(64, 100'000u));
    bench.equals("the raw page write's status", RawWriter::status, i2c_ok);
    bench.verdict("the driver's read answered ok", answered && R0::last.status == EepromStatus::ok &&
                                                      R0::last.moved == 64);
    bench.equals("tenures that met the part busy and waited it out",
                 static_cast<uint8_t>(Ee::busy_waits() - waits), 1);
    bench.equals("bytes of the page read back wrong", wrong(64), 0, "bytes");
}

template <typename E>
void two_requesters(uint32_t hz, bool judged) {
    const uint8_t salt = next_salt(at_f);
    fill_out(at_f, 64, salt);
    for (uint16_t i = 0; i < 64; ++i) {
        in[i] = 0;
    }
    const uint8_t n0 = static_cast<uint8_t>(R0::count + 1u);
    const uint8_t n1 = static_cast<uint8_t>(R1::count + 1u);
    // (void): two posts into an empty queue; a refusal shows as an answer missing.
    (void)post<E>(EepromWrite{.at = at_f, .from = lend<Lease::reply>(static_cast<const uint8_t*>(out)),
                              .len = 64, .reply = reply_to<R0, EepromDone>()});
    (void)post<E>(EepromRead{.at = at_f, .into = lend<Lease::reply>(in), .len = 64,
                             .reply = reply_to<R1, EepromDone>()});
    const bool both = wait_ticks<P>([n0, n1] {
        pump();
        return R0::count >= n0 && R1::count >= n1;
    }, write_budget(1, hz) + read_budget(64, hz));
    const bool order = R0::order < R1::order;
    const uint16_t bad = wrong(64);
    if (judged) {
        bench.verdict("both answered", both);
        bench.verdict("the write answered ok", both && R0::last.status == EepromStatus::ok);
        bench.verdict("the read answered ok", both && R1::last.status == EepromStatus::ok);
        bench.verdict("answered in the order posted, the write first", both && order);
        bench.equals("bytes the read saw wrong", bad, 0, "bytes");
    } else {
        print(serial, "  1 MHz: both answered ", both ? "yes" : "NO", ", statuses ",
              static_cast<uint8_t>(R0::last.status), " and ", static_cast<uint8_t>(R1::last.status),
              ", in order ", order ? "yes" : "NO", ", bytes wrong ", bad, crlf);
    }
}

void tf_two() {
    print(serial, "f two requesters at once: a write then a read of one page", crlf);
    quiesce();
    bench.owes(5);
    two_requesters<Ee400>(400'000u, true);
    print(serial, "  (printed, not judged: 1 MHz on this board's pull-ups and traces)", crlf);
    two_requesters<Ee1m>(1'000'000u, false);
}

// ---- g: the core's cost of a page and of a poll, on the cycle counter ----------
//
// The release listing counts the object's own work (docs/devices/
// eeprom24.md, "The core"): a write piece about 150 cycles plus the copy's
// 7 a byte (456 for a page), a poll about 145. Here one page is written at
// 100 kHz with the kernel pumped by hand, every turn of the loop that
// dispatches the object alone - its queue the only one not empty, so the
// turn's dispatch is its own - timed on TCB2 and TCB3 cascaded at CLK_PER
// (the ruler's own two reads, measured first, taken off). The turns are
// printed in order: the first is the run's arrival and its piece cut and
// posted, the second the tenure's answer arming the polls, then two a
// poll (the period's firing sending it, its answer taken back). What a
// turn holds beyond the object's own - the kernel's dispatch and the
// event's match - is in the figure, which the listing leaves out: the
// figures are printed beside the listing's, and the verdicts judge the
// run (answered ok, its bytes read back).
using GWatch = CascadedCounter<Tcb<2>, Tcb<3>>;
using GCarry = EventChannel<2>;
using GSnap = EventChannel<3>;
uint32_t g_now() {
    P::CriticalSection cs;   // nothing else reads the cascade; a habit that costs its few loads
    return GWatch::read();
}
constexpr uint32_t at_g = 0x4C00;

bool only_ee_ready() {
    return !Ee::queue.empty() && R0::queue.empty() && R1::queue.empty() && RawWriter::queue.empty() &&
           Ee400::queue.empty() && Ee1m::queue.empty() && Bus::queue.empty();
}

void tg_cost() {
    print(serial, "g the core's cycles for a page and for a poll (the listing's count beside them)", crlf);
    quiesce();
    bench.owes(3);
    GWatch::init(TcbClock::div1, GCarry{}, GSnap{});
    GWatch::reset();
    uint32_t ruler = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < 8; ++i) {
        const uint32_t a = g_now();
        const uint32_t b = g_now();
        if (b - a < ruler) ruler = b - a;
    }
    const uint8_t salt = next_salt(at_g);
    fill_out(at_g, 64, salt);
    constexpr uint8_t most = 24;
    uint32_t turns[most] = {};
    uint8_t n_turns = 0;
    const uint8_t n = static_cast<uint8_t>(R0::count + 1u);
    (void)post<Ee>(EepromWrite{.at = at_g, .from = lend<Lease::reply>(static_cast<const uint8_t*>(out)),
                               .len = 64, .reply = reply_to<R0, EepromDone>()});
    const bool answered = wait_ticks<P>([&] {
        TimeEvents<P>::process();
        if (only_ee_ready()) {
            const uint32_t t0 = g_now();
            (void)K::step();
            const uint32_t t1 = g_now();
            if (n_turns < most) turns[n_turns++] = t1 - t0 - ruler;
        } else {
            (void)K::step();
        }
        return R0::count >= n;
    }, write_budget(1, 100'000u));
    Tcb<2>::disable(); Tcb<3>::disable(); GCarry::off(); GSnap::off();
    const uint8_t polls = Ee::last_polls();
    print(serial, "  the object's turns, in CLK_PER cycles (the ruler's ", ruler, " taken off):");
    for (uint8_t i = 0; i < n_turns; ++i) print(serial, " ", turns[i]);
    print(serial, crlf);
    uint32_t poll_sum = 0;
    for (uint8_t i = 2; i < n_turns; ++i) poll_sum += turns[i];
    const uint32_t polls_seen = n_turns > 2 ? (n_turns - 2u) / 2u : 0u;
    print(serial, "  the page: its arrival and piece ", n_turns > 0 ? turns[0] : 0u,
          " (listing: about 150 + 456 for the copy), the tenure's answer ", n_turns > 1 ? turns[1] : 0u,
          "; ", polls, " poll(s), ", polls_seen, " seen in pairs: ",
          polls_seen ? poll_sum / polls_seen : 0u, " cycles a poll (listing: about 145)", crlf);
    bench.verdict("the timed page write answered ok, 64 bytes",
                  answered && R0::last.status == EepromStatus::ok && R0::last.moved == 64);
    bench.verdict("every turn of the object was timed (at most 24)", n_turns >= 2u && n_turns < most);
    const bool got = read_run<Ee, R0>(at_g, 64, 100'000u) && R0::last.status == EepromStatus::ok;
    bench.verdict("and the page reads back whole", got && wrong(64) == 0u);
}

void register_tests() {
    bench.letter('a', "a probe and a run inside one page", ta_page);
    bench.letter('b', "a run across three page ends", tb_three_ends);
    bench.letter('c', "the last byte, and past it", tc_end);
    bench.letter('d', "the write cycle's polls", td_polls);
    bench.letter('e', "a part busy at a run's start", te_busy);
    bench.letter('f', "two requesters, 400 kHz and 1 MHz", tf_two);
    bench.letter('g', "the core's cycles for a page and a poll", tg_cost);
}

void help() {
    print(serial, "test_avr_i2c_eeprom: the CAT24C256 at 0x50 on TWI1 (PF2/PF3) through "
                  "devices/eeprom24.hpp; z = every letter", crlf);
    bench.menu();
}

}  // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }

ISR(TWI1_TWIM_vect) {
    twi_entries = static_cast<uint8_t>(twi_entries + 1u);
    if (Host::isr()) {
        twi_done = static_cast<uint8_t>(twi_done + 1u);
        brio::post<Bus>(brio::TransferDone{Host::status()});
    }
}

ISR(RTC_PIT_vect) { Ticker::pit(); }

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();
    const bool twi = Host::init(clock);
    K::init_all();
    sei();

    print(serial, crlf, "test_avr_i2c_eeprom - the 24Cxx driver on the board's CAT24C256 (clk=",
          xtal ? "XTAL" : "OSCHF", ", TWI1 ", twi ? "up" : "NOT UP", ")", crlf);
    print(serial, "  poll period ", Ee::poll_period_ticks, " tick, bound ", Ee::max_polls,
          " polls, read chunk ", Ee::read_chunk, ", write chunk ", Ee::write_chunk, crlf);
    register_tests();
    help();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            help();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
