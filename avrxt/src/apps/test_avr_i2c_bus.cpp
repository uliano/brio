// test_avr_i2c_bus - the board's standard I2C bus as a program meets it, with
// no wire added: TWI1 on its default route, PF2 (SDA) and PF3 (SCL), the
// board's pull-ups and the CAT24C256 EEPROM at 0x50 on it
// (boards/db64/board.hpp, docs/boards/avr128db64.md). One host, one client,
// and no third tap: the bus-state cases that need a foreign START or STOP
// are test_avr_twi's, on a board with an injector on its bus node.
//
// What it asks:
//   a  WHAT REACHES THE HOST'S BUS-ERROR BRANCH on such a bus. A read of
//      the EEPROM's last page, set to zeros, is cut by recover() - the
//      verb a timed arbiter calls (util/bus_master.hpp) - at eight points
//      of a data byte, so the EEPROM is left driving a zero bit with no
//      clock; the next request then goes through Host::start() and the
//      vector. Every vector entry's MSTATUS is logged, and BUSERR is
//      looked for both in the vector and by polling MSTATUS from the main
//      loop (a BUSERR that raises no WIF enters no vector). Printed: which
//      flags each cut met. Judged: each request answered at most once and
//      nothing on the vector after its answer; and, unstick() and
//      recover() spent after each cut, the cells read back as zeros. A
//      request with no answer is printed, not judged: a tenure parked on
//      a wire a client holds is the timed arbiter's to answer.
//
// THE CELLS: the last page (0x7FC0, 64 bytes) is written to zeros only when
// a read finds it holding anything else, so a run on a board already set
// wears nothing (docs/boards/avr128db64.md has the part's figures).
//
// Console on USART2 ALT1 (PF4/PF5) at 460800. The kernel's tick (the RTC
// PIT, avrxt/ticker.hpp) times every wait (util/test_wait.hpp's
// wait_ticks). Commands: ? for the menu, z = every letter.
//
// build: boards = db64
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include <avr/io.h>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "kernel/borrowed.hpp"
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

void verdict(const char* name, bool ok) { bench.verdict(name, ok); }

static_assert(board::i2c_bus && board::i2c_eeprom,
              "test_avr_i2c_bus needs the board's standard bus and its EEPROM (board.hpp)");
static_assert(board::i2c_twi == 1, "the vector bound below is TWI1's");
using Host = I2cHost<board::i2c_twi, board::i2c_route>;
using T = Host::Resource;
using Sda = Pin<'F', 2>;
using Scl = Pin<'F', 3>;

constexpr uint8_t eeprom = board::I2cEeprom::address;
using Part = board::I2cEeprom::Part;   // its traits (devices/eeprom24_parts.hpp)
constexpr uint16_t page = static_cast<uint16_t>(Part::bytes - Part::page);
constexpr uint8_t page_bytes = static_cast<uint8_t>(Part::page);
static_assert(Part::address_bytes == 2 && Part::bytes <= 0x10000u && page_bytes <= 64u,
              "two address bytes, and a page this suite's buffers hold");

// ---- the vector's record -------------------------------------------------------

volatile uint8_t entries = 0;    ///< host vector entries since the last clear
volatile uint8_t answers = 0;    ///< of them, the ones that ended a request (isr() true)
volatile uint8_t last_answer = 0;
constexpr uint8_t log_size = 12;
volatile uint8_t log_st[log_size];   ///< MSTATUS at each entry, before the body
volatile uint8_t logged = 0;

void record_clear() {
    cli();
    entries = 0;
    answers = 0;
    logged = 0;
    sei();
}

/// One request through Host::start() and the vector: its answer, or 0xFE when
/// none came within `ms` - a whole page read at 100 kHz is 6 ms.
uint8_t run(const Host::Request& r, uint16_t ms = 20) {
    const uint8_t a0 = answers;
    if (Host::start(r)) {
        return Host::status();
    }
    const bool done = brio::wait_ticks<P>([a0] { return answers != a0; }, brio::ticks_from_ms<P>(ms));
    return done ? last_answer : 0xFEu;
}

uint8_t ptr[2 + 64];
uint8_t got[64];

/// `n` bytes of the last page from its first byte, through the vector.
uint8_t read_page(uint8_t n) {
    ptr[0] = static_cast<uint8_t>(page >> 8);
    ptr[1] = static_cast<uint8_t>(page & 0xFFu);
    return run({eeprom, lend<Lease::reply>(static_cast<const uint8_t*>(ptr)), 2,
                lend<Lease::reply>(got), n, {}});
}

bool zeros(uint8_t n) {
    for (uint8_t i = 0; i < n; ++i) {
        if (got[i] != 0u) return false;
    }
    return true;
}

/// The last page set to zeros if a read finds anything else: one page write,
/// then the address polled (an empty write) until the internal cycle ends -
/// 5 ms at most by the part's data sheet, polled for 20.
bool page_zero(bool& written) {
    written = false;
    if (read_page(page_bytes) != i2c_ok) return false;
    if (zeros(page_bytes)) return true;
    ptr[0] = static_cast<uint8_t>(page >> 8);
    ptr[1] = static_cast<uint8_t>(page & 0xFFu);
    for (uint8_t i = 0; i < page_bytes; ++i) ptr[2 + i] = 0u;
    if (run({eeprom, lend<Lease::reply>(static_cast<const uint8_t*>(ptr)), static_cast<uint8_t>(2u + page_bytes),
             {}, 0, {}}) != i2c_ok) {
        return false;
    }
    written = true;
    (void)brio::wait_ticks<P>(
        [] { return run({eeprom, {}, 0, {}, 0, {}}, 2) == i2c_ok; }, brio::ticks_from_ms<P>(20));
    return read_page(page_bytes) == i2c_ok && zeros(page_bytes);
}

// ---- a: the bus-error branch, looked for ----------------------------------------

struct Cut {
    bool sda_low;          ///< SDA read low just after recover(): the EEPROM driving a zero
    uint8_t answer;        ///< the next request's answer, 0xFE none
    uint8_t answered;      ///< how many answers it had
    uint8_t after;         ///< vector entries after its answer, in 10 ms more
    uint8_t first_st;      ///< MSTATUS at its first entry (0 none)
    bool buserr_vector;    ///< an entry found BUSERR
    bool buserr_polled;    ///< the main loop's poll found BUSERR
    bool arblost;          ///< an entry found ARBLOST
    uint8_t pulses;        ///< unstick()'s answer after it
    bool clean;            ///< then a read of the page: i2c_ok and zeros
};

/// One cut at `phase_us` into the fifth data byte of a 32-byte read, then the
/// next request, then the bus made whole. At 100 kHz a frame is 90 us: the
/// main loop sees the vector's count reach the fourth data byte's entry (the
/// address, two pointer bytes and the repeated START's address come first),
/// then spins `phase_us` more - in steps of 10 us, a bit each - and cuts.
Cut cut_at(uint8_t phase_us) {
    Cut c{};
    record_clear();
    ptr[0] = static_cast<uint8_t>(page >> 8);
    ptr[1] = static_cast<uint8_t>(page & 0xFFu);
    const bool engaged = !Host::start({eeprom, lend<Lease::reply>(static_cast<const uint8_t*>(ptr)), 2,
                                       lend<Lease::reply>(got), 32, {}});
    // Four entries before the data (the write's address, two pointer bytes, the
    // read's address) and four data bytes: entry 8. 20 ms against the 0.8 ms
    // those take.
    const bool reached =
        engaged && brio::wait_ticks<P>([] { return entries >= 8u; }, brio::ticks_from_ms<P>(20));
    for (uint8_t k = 0; k < phase_us / 10u; ++k) {
        delay_us(clock, 10);
    }
    Host::recover();
    c.sda_low = reached && !Sda::read();
    record_clear();

    // The next request, through the vector: the page's first four bytes.
    ptr[0] = static_cast<uint8_t>(page >> 8);
    ptr[1] = static_cast<uint8_t>(page & 0xFFu);
    bool polled_buserr = false;
    if (Host::start({eeprom, lend<Lease::reply>(static_cast<const uint8_t*>(ptr)), 2,
                     lend<Lease::reply>(got), 4, {}})) {
        c.answer = Host::status();
        c.answered = 1;
    } else {
        const bool done = brio::wait_ticks<P>(
            [&polled_buserr] {
                if (T::bus_error()) polled_buserr = true;
                return answers != 0u;
            },
            brio::ticks_from_ms<P>(20));
        c.answer = done ? last_answer : 0xFEu;
        const uint8_t at_answer = entries;
        (void)brio::wait_ticks<P>(
            [&polled_buserr] {
                if (T::bus_error()) polled_buserr = true;
                return false;   // a span, not a condition: it always runs out
            },
            brio::ticks_from_ms<P>(10));
        c.answered = answers;
        c.after = done ? static_cast<uint8_t>(entries - at_answer) : 0u;
    }
    c.buserr_polled = polled_buserr;
    const uint8_t n = logged;
    c.first_st = n != 0u ? log_st[0] : 0u;
    for (uint8_t i = 0; i < n && i < log_size; ++i) {
        if ((log_st[i] & TWI_BUSERR_bm) != 0u) c.buserr_vector = true;
        if ((log_st[i] & TWI_ARBLOST_bm) != 0u) c.arblost = true;
    }

    // The bus made whole: the wire's verb, then the peripheral's, then a read.
    c.pulses = Host::unstick();
    Host::recover();
    record_clear();
    c.clean = read_page(4) == i2c_ok && zeros(4);
    return c;
}

void ta_bus_error() {
    print(serial, "a the host's bus-error branch on a bus of one host and one client", crlf);
    const bool up = Host::init(clock);
    verdict("TWI1 host init on the board's bus", up);
    bool written = false;
    const bool set = up && page_zero(written);
    print(serial, "  the last page at ", hex(page), ": ", set ? "zeros" : "NOT SET",
          written ? " (written this run)" : " (already)", crlf);
    verdict("the stage: the last page holds zeros, so a read cut mid-byte leaves the EEPROM "
            "driving a zero",
            set);
    if (!set) {
        T::release();
        return;
    }
    uint8_t held = 0, buserr_v = 0, buserr_p = 0, arb = 0, unanswered = 0, once = 0, clean = 0;
    for (uint8_t phase = 0; phase < 80u; phase = static_cast<uint8_t>(phase + 10u)) {
        const Cut c = cut_at(phase);
        print(serial, "  cut at +", phase, " us: SDA ", c.sda_low ? "low" : "high", "; next request ",
              c.answer, " (answers ", c.answered, ", entries after it ",
              c.after, "), first MSTATUS ", hex(c.first_st), ", BUSERR ",
              c.buserr_vector ? "in the vector" : (c.buserr_polled ? "polled only" : "never"),
              c.arblost ? ", ARBLOST" : "", "; unstick() ", c.pulses, ", then the page ",
              c.clean ? "clean" : "NOT CLEAN", crlf);
        held = static_cast<uint8_t>(held + (c.sda_low ? 1u : 0u));
        buserr_v = static_cast<uint8_t>(buserr_v + (c.buserr_vector ? 1u : 0u));
        buserr_p = static_cast<uint8_t>(buserr_p + ((c.buserr_polled && !c.buserr_vector) ? 1u : 0u));
        arb = static_cast<uint8_t>(arb + (c.arblost ? 1u : 0u));
        unanswered = static_cast<uint8_t>(unanswered + (c.answer == 0xFEu ? 1u : 0u));
        once = static_cast<uint8_t>(once + ((c.answered <= 1u && c.after == 0u) ? 1u : 0u));
        clean = static_cast<uint8_t>(clean + (c.clean ? 1u : 0u));
    }
    print(serial, "  of 8 cuts: SDA held low after ", held, ", BUSERR in the vector ", buserr_v,
          ", BUSERR seen by polling alone ", buserr_p, ", ARBLOST ", arb, ", the next request unanswered ",
          unanswered, crlf);
    print(serial, "  (printed, not judged: which flags a held wire raises is the measurement; a "
                  "request left unanswered is the timed arbiter's)", crlf);
    verdict("every request answered at most once, nothing on the vector after its answer", once == 8u);
    verdict("after each cut, unstick() and recover() make the bus whole: the page reads back zeros",
            clean == 8u);
    T::release();
}

void register_tests() {
    bench.letter('a', "the host's bus-error branch on the board's bus", ta_bus_error);
}

void help() {
    print(serial, "test_avr_i2c_bus: the board's standard I2C bus, TWI1 on PF2/PF3, and its EEPROM "
                  "at 0x50; z = every letter", crlf);
    bench.menu();
}

}  // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }

ISR(TWI1_TWIM_vect) {
    const uint8_t st = T::host_status();
    const uint8_t k = logged;
    if (k < log_size) {
        log_st[k] = st;
        logged = static_cast<uint8_t>(k + 1u);
    }
    entries = static_cast<uint8_t>(entries + 1u);
    if (Host::isr()) {
        last_answer = Host::status();
        answers = static_cast<uint8_t>(answers + 1u);
    }
}

ISR(RTC_PIT_vect) { Ticker::pit(); }

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();
    sei();
    print(serial, crlf, "test_avr_i2c_bus - the board's standard I2C bus (clk=", xtal ? "XTAL" : "OSCHF",
          ", silicon rev ", hex(SYSCFG.REVID), ")", crlf);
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
