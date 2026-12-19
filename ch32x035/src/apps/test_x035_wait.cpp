// test_x035_wait - the bench suite for a busy-wait asked where no time can
// be promised, on the CH32X035: qingke/delay.hpp's delay_us() over
// ch32x035/clock.hpp's DynamicClock, and the two waits the bus drivers make
// on the clock init() bound them to - the SPI host's select setup (a
// Request's cs_setup_us, ch32x035/spi.hpp) and the I2C host's unstick() half
// bit (ch32x035/i2c.hpp). Each is refused, never served short.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// WHAT THIS PART LEAVES TO STAGE. It has one root, the 48 MHz HSI (RM 3.3):
// no crystal to fail, and a Stop or a Standby keeps the tree the record
// names (RM 2.3.3, 2.3.4), so neither a fall under a wait nor a wake's
// window exists. The rate moves under a wait in one way alone, a clock
// round of a preempting dispatch: test_x035_rubato_clock's letter.
//
// NOTHING TO WIRE. The console is USART2 on PA2/PA3. The SPI host is SPI1
// on its default column (SCK PA5, MISO PA6, MOSI PA7) with its select on
// PA1 and its D/C on PA0, two pads with no wire; the I2C host is I2C1 on
// PC16/PC17, whose wire no letter needs pulled up: letter b asks for a
// refusal and tells it from every other answer.
//
// What is exercised, letter by letter:
//   a  THE SETUP REFUSED WITH THE COUNTER STOPPED: start() answers
//      spi_rejected before the D/C or the select moves; the same request
//      with the counter running, spi_ok
//   b  UNSTICK REFUSED WITH THE COUNTER STOPPED: i2c_unstick_untimed, and
//      another answer with it running
//   c  A HANDLER'S delay_us() INSIDE A SWITCH refused, outside one served
//      (util/test_rate.hpp's switch_refusal_letter)
//   d  A SETUP OF A TICK OR MORE at the ladder's bottom rung refused, the
//      longest the tick holds admitted (asked of the judge, no time spent)
// and `z` runs them all.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/i2c.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/spi.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/usart.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using Base = Ch32x035Platform<>;
using Serial = Uart<2, Base>;
constexpr Serial serial;

using Host = SpiHost<1>;
using CsPin = Pin<'A', 1>;
using DcPin = Pin<'A', 0>;
using Wire = I2cHost<1>;

/// The handler letter c asks its wait from: TIM2's update vector, its block
/// never clocked, made pending by software.
struct PendTim2 {
    static void pend() {
        Pfic::set_pending(Irq::tim2_up);
        __asm__ volatile("fence\n nop\n nop");
    }
};
using WaitCheck = WaitProbe<PendTim2>;

using Boot = Clock<ClockSource::internal, 48'000'000>;
using SysClock = DynamicClock<Boot, Ticker, Serial, Host, Wire, WaitCheck>;
constexpr SysClock clock;
/// The ladder's rungs by index: HPRE 1, 8 and 256.
constexpr uint8_t top_index = 0;
constexpr uint8_t low_index = 7;
static_assert(SysClock::rate_hz(top_index) == 48'000'000u && SysClock::rate_hz(low_index) == 6'000'000u);

using P = Managed<Base, SysClock>;
using Round = RateRound<P>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the kernel tick's cycles, converted
/// at the root's rate. At a lower rung a budget lasts longer in wall time,
/// harmless for a time-out; no span is judged on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Boot::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// =============================================================================
// a - the SPI select's setup with the counter stopped
// =============================================================================
//
// THE WITNESS. A refusal made before anything moves and one made after the
// select fell answer the same status and leave the select high alike. The
// D/C tells them apart: the host sets it as a data phase opens and, on every
// way out of a request it began, sets it again - so a D/C the letter leaves
// LOW is still low only if the request was refused before it moved.

alignas(4) const uint8_t one_tx[1] = {0x5A};
alignas(4) uint8_t one_rx[1] = {0};
constexpr uint8_t setup_us = 250u;

/// One frame, polled, behind a setup of `us`, at HCLK / 4.
Host::Request frame_request(uint8_t us) {
    Host::Request r{};
    r.cs = CsPin::ref();
    r.dc = DcPin::ref();
    r.tx = lend<Lease::reply>(one_tx);
    r.rx = lend<Lease::reply>(one_rx);
    r.len = 1;
    r.clock = SpiClock::div4;
    r.mode = SpiMode::mode0;
    r.engine = SpiEngine::polled;
    r.cs_setup_us = us;
    return r;
}

bool host_up() {
    CsPin::output(true);
    DcPin::output(false);
    return Host::init(clock);
}

void host_down() {
    Host::release();
    CsPin::release();
    DcPin::release();
}

void ta_setup_refused() {
    const bool up = host_up();
    const Host::Request r = frame_request(setup_us);
    console_drain();
    one_rx[0] = 0xC3;
    Ticker::hold();   // STK's count stopped, as a clock's switch stops it
    const SpiStart refused = Host::start(r);
    const bool unmoved = !DcPin::read() && CsPin::read();
    const uint8_t kept = one_rx[0];
    Ticker::commit(SysClock::hz());   // the count from zero at the rate in force
    const SpiStart served = Host::start(r);
    const bool moved = DcPin::read() && CsPin::read();
    host_down();
    print(serial, "  the counter stopped: start() status ", refused.status, " (spi_rejected ", spi_rejected,
          "), the D/C ", unmoved ? "never moved" : "MOVED", "; running again: status ", served.status, crlf);
    bench.verdict("the counter stopped, a request with a select setup is answered spi_rejected before the D/C or the "
                  "select moves, nothing received",
                  up && refused.ended && refused.status == spi_rejected && unmoved && kept == 0xC3);
    bench.verdict("the counter running again, the same request is spi_ok",
                  served.ended && served.status == spi_ok && moved);
}

// =============================================================================
// b - the I2C host's unstick
// =============================================================================

void tb_unstick_refused() {
    const bool up = Wire::init(clock);
    console_drain();
    Ticker::hold();
    const uint8_t refused = Wire::unstick();
    Ticker::commit(SysClock::hz());
    const uint8_t served = Wire::unstick();
    Wire::release();
    print(serial, "  the counter stopped: unstick() ", refused, " (i2c_unstick_untimed ", i2c_unstick_untimed,
          "); running: ", served, " (0 a healthy wire, ", i2c_unstick_clock_held, " SCL held low)", crlf);
    bench.verdict("the counter stopped, unstick() answers i2c_unstick_untimed",
                  up && refused == i2c_unstick_untimed);
    bench.verdict("the counter running again, unstick() reads the wire and answers for it", served != i2c_unstick_untimed);
}

// =============================================================================
// c - the refusal in a handler, inside a switch
// =============================================================================

void tc_switch_refusal() { switch_refusal_letter<Round, WaitCheck, Serial>(bench, top_index, low_index); }

// =============================================================================
// d - the cap at the ladder's bottom rung
// =============================================================================
//
// THE ARITHMETIC. At HCLK = 48 MHz / 256 = 187.5 kHz a millisecond's tick is
// 187 cycles (the division's remainder dropped) and the wait's factor one
// cycle a microsecond (rounded up), so a request of 187 us or more is a
// whole tick and is refused and one of 186 is taken. No console at that rate:
// its baud has no divisor, so the port is not a user of this letter's clock
// round and the letter would end in silence - the rung is asked of the judge
// alone, through a clock of its own type at that rate.

/// The bottom rung as a type: what delay_us() and its judge ask of a clock.
struct Bottom {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = 187'500u;
};
static_assert(delay_rate(Bottom::hz).cycles_per_us == 1u);

void td_cap() {
    console_drain();
    Ticker::hold();
    Ticker::commit(Bottom::hz);   // the compare a tick has at that rung, over the root's 48 MHz
    const bool fits = delay_admits(Bottom{}, 186u);
    const bool tick = delay_admits(Bottom{}, 187u);
    const bool most = delay_admits(Bottom{}, 255u);
    Ticker::hold();
    Ticker::commit(SysClock::hz());
    bench.verdict("over the 187-cycle tick of 187.5 kHz, a wait of 186 us is taken and 187 and 255 us refused",
                  fits && !tick && !most);
}

void banner() {
    print(serial, crlf, "test_x035_wait on ", device::part_name, " - a wait asked where no time can be promised", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }
BRIO_CH32_VECTOR(i2c1_ev_handler) { (void)Wire::isr(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { (void)Wire::error_isr(); }

/// The handler letter c asks its wait from.
BRIO_CH32_VECTOR(tim2_up_handler) {
    WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Pfic::enable(brio::Irq::tim2_up);
    brio::enable_interrupts();

    bench.letter('a', "a select's setup with the counter stopped: refused", ta_setup_refused);
    bench.letter('b', "unstick() with the counter stopped: refused", tb_unstick_refused);
    bench.letter('c', "a handler's delay_us() inside a switch refused, outside one served", tc_switch_refusal);
    bench.letter('d', "a wait of a tick or more at the bottom rung: refused", td_cap);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "HSI48" : "FAILED", " tick=", tick_ok ? "STK" : "FAILED",
                    brio::crlf);
    }
    banner();
    bench.prompt();
    for (;;) {
        uint8_t c = 0;
        if (Serial::read_byte(c)) {
            if (c == '\r' || c == '\n') {
                continue;
            }
            brio::print(serial, static_cast<char>(c), brio::crlf);
            if (c == '?') {
                banner();
            } else {
                bench.handle(static_cast<char>(c));
            }
            bench.prompt();
        }
    }
}
