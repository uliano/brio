// test_x035_clock - the reference bench suite for the CLOCK TREE of the
// CH32X035 (RM ch. 3 with the flash's wait states of 20.3.1): the one
// root, the HSI and its trim, the HPRE ladder walked at run time with the
// kernel tick and the console itself committed at every rung, the clock
// output, and the peripheral gates.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// NOTHING TO WIRE. The console is USART2 on PA2/PA3 over the probe's
// serial, and every clock this suite touches is inside the chip.
//
// THE CONSOLE IS THE INSTRUMENT AND THE SUBJECT AT ONCE. Every letter that
// moves the rate moves it through a DynamicClock whose users are the
// ticker and this very port, so a letter whose console dies is a letter
// that failed: a line read clean at a rung is the proof that HCLK landed
// within the UART's tolerance of what the clock type claims. A number in
// hertz is the host's to take - letter d brackets a span of ticks between
// two lines - or a counter's on the clock output, which the QFN20 does
// not bring out.
//
// NOTHING HERE ENTERS STOP OR STANDBY.
//
// What is exercised, letter by letter:
//   a  the tree as the registers hold it after init(): the HSI on and
//      ready, the trim at the centre, the factory calibration, HPRE at 1,
//      the flash's two wait states, the clock output off, the gates the
//      console opened, and RCC_AHBPCENR's own reset-value gates (the USB
//      blocks' clocks are ON out of reset)
//   b  the HPRE ladder, 48 -> 24 -> 16 -> 12 -> 9.6 -> 8 -> 6 -> 3 MHz and
//      back up: at each rung the code, the wait states the rate needs,
//      twenty 500 us waits served in 10 to 12 ticks - the tick and the
//      delay's table committed together - and a console line
//   c  the HSI trim: one step each way, the console still reading, the
//      centre restored
//   d  the rate against the HOST's clock: a bracket of 3000 ticks at
//      every rung of the ladder, down and back up, two lines of one length
//      each sent on its tick's edge, for whoever times the lines; then at
//      48 MHz and at 3 MHz a bracket with the core spinning and one with
//      it asleep between ticks
//   e  the clock output: its source field written and read back for every
//      source, and its pad (PB9) claimed where the package bonds it - on
//      the QFN20 init() answers false, which is the verdict there
//   f  the peripheral gates: every enable of the chapter opened, read back
//      and closed where it was - the three HB gates open out of reset
//      closed and opened again, and the console's own two closed and
//      opened under a drained console - and a reset pulse leaving its
//      gate alone
//   g  the reset flags ONE EVENT AT A TIME: the flags this boot found,
//      judged by what the reset trail (a .noinit word) says the letter
//      before cleared them for - an outside reset (the probe's, a flash
//      or its reset alone) or the software reset - then cleared, and the
//      trail armed for the next outside reset
//   h  the tick's period against TIM1 at every rung: 200 ticks counted by a
//      timer on the same HCLK - the STK's reload against another counter
//   o  ONE I2C INSTANCE, TWO ROLES, ACROSS A CLOCK ROUND: I2C1's host a
//      user of the clock and not up, its client up - a round
//      leaves the client's block as its init() wrote it; then the host up,
//      and the round re-times its own block
//   r  (by name only, NOT in z) the flags cleared, the trail armed, and
//      the SYSTEM RESET through PFIC_CFGR's SYSRST: the next boot's g
//      reads what the software reset alone leaves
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
#include "ch32x035/ticker.hpp"
#include "ch32x035/tim.hpp"
#include "ch32x035/usart.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

namespace {

using namespace brio;

using P = Ch32x035Platform<>;
using Serial = Uart<2, P>;
constexpr Serial serial;

using Boot = Clock<ClockSource::internal, 48'000'000>;
/// Letter o's subject: I2C1's host and its client, both
/// users of the clock, one of them holding the block at a time.
using RoundHost = I2cHost<1>;
using RoundClient = I2cClient<1>;
using SysClock = DynamicClock<Boot, Ticker, Serial, RoundHost, RoundClient>;
using SysClockRounds = brio::RateRound<brio::Managed<brio::Ch32x035Platform<>, SysClock>>;   // its one switch: a clock round
constexpr SysClock clock;

TestBench<Serial> bench;

/// RCC_AHBPCENR as main() found it, before any driver touched it.
uint32_t boot_hb_gates = 0;

/// THE RESET TRAIL: a word a letter leaves in .noinit - which the crt
/// neither loads nor zeroes - for the next boot to read, saying what that
/// letter cleared the flags before and what reset it expects next. A
/// power-on leaves the RAM's own garbage, which the magic tells apart.
struct ResetTrail {
    uint32_t magic;
    uint32_t armed;
};
[[gnu::section(".noinit")]] volatile ResetTrail trail;
constexpr uint32_t trail_magic = 0x5EC7'0A11u;
enum : uint32_t {
    armed_none = 0,
    armed_outside = 1,    ///< flags cleared, the next reset is the probe's (or a supply's)
    armed_software = 2,   ///< flags cleared, the next reset is PFIC_CFGR's SYSRST
};
uint32_t boot_flags = 0;
uint32_t boot_armed = armed_none;

// The ruler of the suite's waits (util/test_wait.hpp): the ticker's
// composed cycle count at the boot rate. The rate is the DynamicClock's,
// so the ruler is exact only at the root's rate; at a lower rung its
// budgets last longer in real time by the divider (a drain's 200 ms
// becomes up to 3.2 s at 3 MHz), which only ever makes a time-out more
// generous. No wait spans a switch: cycles() multiplies the tick count by
// the period of the moment, so a commit moves it by a jump. Nothing timed
// here is read on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Boot::hz; }
};

/// Every console byte off the wire, bounded (util/test_wait.hpp);
/// false when the console did not go idle within 200 ms. In this suite
/// the console is the subject (the file header): where a drain guards a
/// verdict's premise, a console that does not drain fails that verdict.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

/// Wait for the tick count to move: one period at the rung's rate and a
/// period of margin, 2 ms (longer on the ruler below the root's rate);
/// false when no tick came.
bool fresh_tick() {
    const uint32_t t = Ticker::ticks();
    return brio::wait_until<Ruler>([t] { return Ticker::ticks() != t; }, 2'000);
}

bool wait_states_follow(uint32_t hz) {
    return (flash_ctl()->ACTLR & flash_latency_mask) == flash_latency_for(hz);
}

// ---------------------------------------------------------------------------
// a - the tree as the registers hold it
// ---------------------------------------------------------------------------
void ta_tree() {
    print(serial, "  CTLR=", hex(rcc()->CTLR), " CFGR0=", hex(rcc()->CFGR0),
          " AHBPCENR at boot=", hex(boot_hb_gates), " ACTLR=", hex(flash_ctl()->ACTLR), crlf);
    print(serial, "  HSI calibration=", hex(Rcc::hsi_calibration()), " trim=", Rcc::hsi_trim(),
          " HPRE code=", Rcc::hpre_code(), " HCLK=", Rcc::hclk_hz(), " Hz", crlf);
    bench.verdict("the HSI is on and ready", Rcc::hsi_on() && Rcc::hsi_ready());
    bench.verdict("its trim sits at the centre (16)", Rcc::hsi_trim() == 16u);
    bench.verdict("HPRE is 1 after Boot::init(), the ladder's top", Rcc::hpre_code() == 0u);
    bench.verdict("the registers' HCLK is the clock type's", Rcc::hclk_hz() == SysClock::hz());
    bench.verdict("the flash holds two wait states for 48 MHz (RM 20.3.1)",
                  wait_states_follow(48'000'000));
    bench.verdict("the clock output carries nothing", Rcc::mco() == McoSource::none);
    bench.verdict("the console opened USART2's gate and port A's",
                  Rcc::enabled(Bus::pb1, rcc_pb1_usart2) && Rcc::enabled(Bus::pb2, rcc_pb2_gpioa));
    bench.verdict("RCC_AHBPCENR came out of reset as 0x00021004: the SRAM in Sleep, "
                  "the USBFS and the USB PD clocked",
                  boot_hb_gates == 0x00021004UL);
}

// ---------------------------------------------------------------------------
// b - the HPRE ladder
// ---------------------------------------------------------------------------
constexpr uint32_t ladder[] = {48'000'000, 24'000'000, 16'000'000, 12'000'000,
                               9'600'000,  8'000'000,  6'000'000,  3'000'000};
constexpr uint8_t rungs = sizeof(ladder) / sizeof(ladder[0]);

bool rung(uint32_t hz, const char* way) {
    const bool quiet = console_drain();
    const bool set = (SysClockRounds::set(hz) == RateChange::done);
    const bool code = Rcc::hpre_code() == hpre_for(hsi_hz, hz);
    const bool waits = wait_states_follow(hz);
    // Twenty 500 us waits against the tick: the ticker and the delay's
    // table, both committed by set(), must agree. The bound, 10 to 12 ticks:
    // the waits are never early, and at 9.6 MHz the table rounds up to 10
    // cycles a microsecond, so they span at least 10 ms and at most 10.42
    // ms, plus each wait's lateness: its path is 55 instructions in the
    // release listing (33 before the first count, a turn of nine, the return
    // and the call), and at 3 MHz, whose flash has no wait state, two cycles
    // each and some fifty for its taken transfers are 160: 20 x 160 cycles =
    // 1.07 ms at 3 MHz - plus at most one
    // tick's handler at a wait's end per tick, 167 cycles from the edge to
    // the code it interrupted (the same page, letter w): 12 x 56 us = 0.67
    // ms at 3 MHz. At most 11.74 ms (10.9 at 9.6 MHz), so a count begun
    // anywhere in a period reads 10 to 12.
    const uint32_t t0 = Ticker::ticks();
    bool served = true;
    for (uint8_t i = 0; i < 20u; ++i) {
        served = delay_us(clock, 500) && served;
    }
    const uint32_t took = Ticker::ticks() - t0;
    print(serial, "  ", way, " ", hz, " Hz: HPRE ", Rcc::hpre_code(), ", ",
          flash_ctl()->ACTLR & flash_latency_mask, " wait state(s), BRR ", Usart<2>::brr(),
          " -> ", Serial::actual_baud(hz), " baud; 20 x 500 us = ", took, " ticks", crlf);
    return quiet && set && code && waits && served && took >= 10u && took <= 12u;
}

void tb_ladder() {
    bool down = true;
    for (uint8_t i = 0; i < rungs; ++i) {
        down = rung(ladder[i], "down") && down;
    }
    bench.verdict("down the ladder: every rung set, its code and its wait states, twenty "
                  "500 us waits served in 10 to 12 ticks - and this line read clean",
                  down);
    bool up = true;
    for (uint8_t i = rungs; i > 0; --i) {
        up = rung(ladder[i - 1u], "up") && up;
    }
    bench.verdict("and back up to 48 MHz the same way", up);
    bench.verdict("a rate no divider reaches is refused, nothing changed",
                  SysClockRounds::set(7'000'000) == RateChange::refused && SysClock::hz() == 48'000'000);
}

// ---------------------------------------------------------------------------
// c - the HSI trim
// ---------------------------------------------------------------------------
void tc_trim() {
    const uint8_t centre = Rcc::hsi_trim();
    console_drain();
    Rcc::hsi_trim(static_cast<uint8_t>(centre + 1u));
    const uint8_t up = Rcc::hsi_trim();
    print(serial, "  trim ", centre, " -> ", up, ": this line left at the trimmed rate", crlf);
    console_drain();
    Rcc::hsi_trim(static_cast<uint8_t>(centre - 1u));
    const uint8_t down = Rcc::hsi_trim();
    print(serial, "  trim -> ", down, ": and this one too", crlf);
    console_drain();
    Rcc::hsi_trim(centre);
    bench.verdict("one step up takes", up == centre + 1u);
    bench.verdict("one step down takes", down == centre - 1u);
    bench.verdict("and the centre is back", Rcc::hsi_trim() == centre);
}

// ---------------------------------------------------------------------------
// d - the rate against the host's clock
// ---------------------------------------------------------------------------
/// One bracket of `span` ticks for a host to time: two lines of THE SAME
/// LENGTH, each sent on a tick's edge - the first at the edge that opens
/// the span, the second at the one that closes it - so each newline leaves
/// the same time after its edge, at whatever rate the divisor gives, and
/// the interval between the two newlines is the span of ticks itself; the
/// host's stamps (its USB polling) are the instrument's grain.
/// False when the console did not drain or no tick edge came to open it.
/// The span is the tick count the host times, so it stays the bare loop
/// on it, with idle() entered masked as the kernel enters it.
bool bracket(uint32_t span, bool asleep = false) {
    print(serial, "  bracket ", span, " ticks at ", SysClock::hz(), " Hz, the core ",
          asleep ? "asleep between ticks (idle())" : "spinning", crlf);
    if (!console_drain() || !fresh_tick()) {
        return false;
    }
    const uint32_t t0 = Ticker::ticks();
    print(serial, "  open ", SysClock::hz(), asleep ? " z" : " s", crlf);
    while (Ticker::ticks() - t0 < span) {
        if (asleep) {
            P::CriticalSection cs;
            P::idle();
        }
    }
    print(serial, "  done ", SysClock::hz(), asleep ? " z" : " s", crlf);
    return console_drain();
}

void td_bracket() {
    // Down the ladder and back up: a rate's own figure is the same both
    // ways, a drift in time is not.
    bool all = true;
    for (uint8_t i = 0; i < 2u * rungs; ++i) {
        const uint8_t r = i < rungs ? i : static_cast<uint8_t>(2u * rungs - 1u - i);
        all = console_drain() && all;
        all = (SysClockRounds::set(ladder[r]) == RateChange::done) && all;
        all = bracket(3000) && all;
    }
    // The same oscillator at one rate, the core spinning and the core
    // asleep between ticks: what the core does is the only difference.
    for (const uint32_t hz : {48'000'000UL, 3'000'000UL}) {
        all = console_drain() && all;
        all = (SysClockRounds::set(hz) == RateChange::done) && all;
        all = bracket(3000, false) && all;
        all = bracket(3000, true) && all;
    }
    all = console_drain() && all;
    const bool back = (SysClockRounds::set(48'000'000) == RateChange::done);
    bench.verdict("the brackets ran at every rung of the ladder and asleep, and the tree is back",
                  all && back && SysClock::hz() == 48'000'000);
}

// ---------------------------------------------------------------------------
// h - the tick's period against a timer, at every rung
// ---------------------------------------------------------------------------
/// TIM1 at PSC 0 counts HCLK, as the STK does: over 200 ticks it must
/// count 200 x HCLK / 1000 exactly - the STK's period, CMPLR + 1, against
/// another counter of the same clock. The ticks are seen by fresh_tick()'s
/// poll, TIM1 read at the first and the last edge: each read is late by
/// the tick's own vector and up to one turn of the poll, the same at both
/// ends to within that turn - a tick read and the ruler's composed read,
/// about 110 cycles at 48 MHz and fewer at a lower rate, where the flash
/// has no wait states. The bound, 200 counts, holds a period error of one
/// cycle a tick (200 counts) out at 48 MHz and four times over at the
/// slower rungs. Zero when an edge did not come, which the bound refuses.
uint32_t tim_counts_over_ticks(uint32_t n) {
    using T1 = Tim<1>;
    T1::init();
    (void)T1::configure({.prescaler = 0, .period = 0xFFFF});
    T1::enable(true);
    uint32_t total = 0;
    if (fresh_tick()) {
        uint16_t last = T1::count();
        uint32_t k = 0;
        for (; k < n && fresh_tick(); ++k) {
            const uint16_t now = T1::count();
            total += static_cast<uint16_t>(now - last);
            last = now;
        }
        total = k == n ? total : 0u;
    }
    T1::release();
    return total;
}

void th_tick_period() {
    bool all = true;
    for (uint8_t i = 0; i < rungs; ++i) {
        all = console_drain() && all;
        const bool set = (SysClockRounds::set(ladder[i]) == RateChange::done);
        const uint32_t got = tim_counts_over_ticks(200);
        const uint32_t want = 200u * (ladder[i] / 1000u);
        const uint32_t off = got > want ? got - want : want - got;
        print(serial, "  ", ladder[i], " Hz: TIM1 counted ", got, " over 200 ticks, ", want, " asked (",
              got >= want ? "+" : "-", off, "); CMPLR ", stk()->CMPLR, crlf);
        all = all && set && off <= 200u;
    }
    all = console_drain() && all;
    const bool back = (SysClockRounds::set(48'000'000) == RateChange::done);
    bench.verdict("at every rung the tick's period is HCLK / 1000 exactly, counted by TIM1 over 200 ticks to "
                  "within 200 counts", all && back);
}

// ---------------------------------------------------------------------------
// e - the clock output
// ---------------------------------------------------------------------------
void te_mco() {
    Rcc::mco(McoSource::sysclk);
    const bool sysclk = Rcc::mco() == McoSource::sysclk;
    Rcc::mco(McoSource::hsi);
    const bool hsi = Rcc::mco() == McoSource::hsi;
    Rcc::mco(McoSource::none);
    const bool none = Rcc::mco() == McoSource::none;
    bench.verdict("the source field takes SYSCLK, the HSI and nothing, and reads each back",
                  sysclk && hsi && none);
    const bool claimed = Mco::init(McoSource::hsi);
    print(serial, "  this package ", Mco::has_pad ? "bonds" : "does not bond",
          " PB9; Mco::init() answered ", claimed, crlf);
    if constexpr (Mco::has_pad) {
        bench.verdict("the pad is claimed and the HSI is on it", claimed && Mco::source() == McoSource::hsi);
    } else {
        bench.verdict("with no PB9 on this package, init() answers false", !claimed);
    }
    Mco::off();
    bench.verdict("and off() leaves the output carrying nothing", Mco::source() == McoSource::none);
}

// ---------------------------------------------------------------------------
// f - the peripheral gates
// ---------------------------------------------------------------------------
struct Gate {
    Bus bus;
    uint32_t mask;
    const char* name;
};

constexpr Gate gates[] = {
    {Bus::hb, rcc_hb_dma1, "DMA1"},       {Bus::pb2, rcc_pb2_afio, "AFIO"},
    {Bus::pb2, rcc_pb2_gpiob, "IOPB"},    {Bus::pb2, rcc_pb2_gpioc, "IOPC"},
    {Bus::pb2, rcc_pb2_adc1, "ADC1"},     {Bus::pb2, rcc_pb2_tim1, "TIM1"},
    {Bus::pb2, rcc_pb2_spi1, "SPI1"},     {Bus::pb2, rcc_pb2_usart1, "USART1"},
    {Bus::pb1, rcc_pb1_tim2, "TIM2"},     {Bus::pb1, rcc_pb1_tim3, "TIM3"},
    {Bus::pb1, rcc_pb1_wwdg, "WWDG"},     {Bus::pb1, rcc_pb1_usart3, "USART3"},
    {Bus::pb1, rcc_pb1_usart4, "USART4"}, {Bus::pb1, rcc_pb1_i2c1, "I2C1"},
    {Bus::pb1, rcc_pb1_pwr, "PWR"},
};

void tf_gates() {
    bool all = true;
    // The three HB gates open out of reset - SRAMEN (the SRAM's clock in
    // Sleep; nothing here sleeps), the USB host/device controller's and the
    // USB PD's - closed, read back and opened again.
    for (const Gate& g : {Gate{Bus::hb, rcc_hb_sram, "SRAM"}, Gate{Bus::hb, rcc_hb_usbfs, "USBFS"},
                          Gate{Bus::hb, rcc_hb_usbpd, "USBPD"}}) {
        const bool was = Rcc::enabled(g.bus, g.mask);
        Rcc::disable(g.bus, g.mask);
        const bool off = !Rcc::enabled(g.bus, g.mask);
        Rcc::enable(g.bus, g.mask);
        const bool on = Rcc::enabled(g.bus, g.mask);
        if (!was) {
            Rcc::disable(g.bus, g.mask);
        }
        print(serial, "  ", g.name, " (open at boot ", was, "): closes ", off, ", opens ", on, crlf);
        all = all && was && on && off;
    }
    bench.verdict("the three HB gates on out of reset close and open again, read back", all);
    // THE CONSOLE'S OWN TWO: USART2's and port A's, closed with the console
    // drained and nothing printed until both are open again - the next line
    // is the proof that a gate closed and opened leaves the port and its
    // pads as they were.
    bool console_gates = console_drain();
    if (console_gates) {
        InterruptGuard guard;
        for (const Gate& g : {Gate{Bus::pb1, rcc_pb1_usart2, "USART2"}, Gate{Bus::pb2, rcc_pb2_gpioa, "IOPA"}}) {
            Rcc::disable(g.bus, g.mask);
            const bool off = !Rcc::enabled(g.bus, g.mask);
            Rcc::enable(g.bus, g.mask);
            console_gates = console_gates && off && Rcc::enabled(g.bus, g.mask);
        }
    }
    print(serial, "  USART2's and port A's gates closed and opened under the console: this line", crlf);
    bench.verdict("the console's two gates close and open, and the console speaks after", console_gates);
    all = true;
    for (const Gate& g : gates) {
        const bool was = Rcc::enabled(g.bus, g.mask);
        Rcc::enable(g.bus, g.mask);
        const bool on = Rcc::enabled(g.bus, g.mask);
        Rcc::disable(g.bus, g.mask);
        const bool off = !Rcc::enabled(g.bus, g.mask);
        if (was) {
            Rcc::enable(g.bus, g.mask);
        }
        print(serial, "  ", g.name, ": opens ", on, ", closes ", off, crlf);
        all = all && on && off;
    }
    bench.verdict("every gate of the chapter opens and closes, read back", all);
    // The pulse's subject is I2C1, a block nothing here uses. NEVER the
    // power controller's: a pulse on PWRRST left this part unreachable by
    // its debug port until its supply was cycled (clock.md), and the
    // driver refuses it now - which the third verdict checks.
    Rcc::enable(Bus::pb1, rcc_pb1_i2c1);
    const bool pulsed = Rcc::reset(Bus::pb1, rcc_pb1_i2c1);
    bench.verdict("a reset pulse leaves its gate where it was",
                  pulsed && Rcc::enabled(Bus::pb1, rcc_pb1_i2c1));
    Rcc::disable(Bus::pb1, rcc_pb1_i2c1);
    bench.verdict("and the power controller's reset line is REFUSED, nothing written",
                  !Rcc::reset(Bus::pb1, rcc_pb1_pwr));
}

// ---------------------------------------------------------------------------
// g - the reset flags one event at a time; r - the software reset
// ---------------------------------------------------------------------------
void print_flags(uint32_t flags) {
    print(serial, hex(flags), " =", (flags & rcc_lpwrrstf) != 0u ? " LPWRRSTF" : "",
          (flags & rcc_wwdgrstf) != 0u ? " WWDGRSTF" : "", (flags & rcc_iwdgrstf) != 0u ? " IWDGRSTF" : "",
          (flags & rcc_sftrstf) != 0u ? " SFTRSTF" : "", (flags & rcc_porrstf) != 0u ? " PORRSTF" : "",
          (flags & rcc_pinrstf) != 0u ? " PINRSTF" : "", (flags & rcc_oparstf) != 0u ? " OPARSTF" : "",
          flags == 0u ? " none" : "");
}

/// The flags this boot found, judged by what the trail said the last
/// letter cleared them before; then cleared, and the trail armed for an
/// outside reset - the probe's (a flash, or its reset alone).
void tg_reset_flags() {
    print(serial, "  the flags at this boot: ");
    print_flags(boot_flags);
    print(serial, crlf, "  the trail: ",
          boot_armed == armed_outside    ? "cleared before an OUTSIDE reset (the probe's)"
          : boot_armed == armed_software ? "cleared before the SOFTWARE reset (PFIC_CFGR's SYSRST)"
                                         : "none (a power-on, or no letter before)",
          crlf);
    if (boot_armed == armed_software) {
        bench.verdict("PFIC_CFGR's SYSRST alone, after a clear: SFTRSTF and nothing else",
                      boot_flags == rcc_sftrstf);
    } else if (boot_armed == armed_outside) {
        bench.verdict("the probe's reset alone, after a clear: SFTRSTF and nothing else",
                      boot_flags == rcc_sftrstf);
    } else {
        bench.verdict("a boot with no trail: some flag stands (they accumulate until RMVF)", boot_flags != 0u);
    }
    Rcc::clear_reset_flags();
    const uint32_t after = Rcc::reset_flags();
    trail.armed = armed_outside;
    trail.magic = trail_magic;
    bench.verdict("cleared now, the trail armed for the next reset", after == 0u);
}

/// By name, NOT in z: the flags cleared, the trail armed, and the system
/// reset through PFIC_CFGR - SYSRST with KEY3 (RM 7.5.2.10) - so the next
/// boot's letter g reads what the software reset alone leaves. NOT the
/// power controller's reset line (letter f says why).
void tr_software_reset() {
    Rcc::clear_reset_flags();
    trail.armed = armed_software;
    trail.magic = trail_magic;
    bench.deliberate_end("the flags cleared, PFIC_CFGR's SYSRST next: send g after the boot");
    console_drain();
    pfic()->CFGR = 0xBEEF'0000u | (1u << 7);
    for (;;) {
    }
}

// ---------------------------------------------------------------------------
// o - one I2C instance, two roles, across a clock round
// ---------------------------------------------------------------------------
// THE STAGE, nothing addressing the pads: I2C1's client up at 48 MHz with
// its own address, ACK set; the host not up - never brought up on a boot's
// first run of the letter, released by the control below on every later
// one, and either way the block it would re-time holds the client's
// address; a round to 24 MHz, the block read there, and back. The host's commit() re-times
// only a block it holds - its gate open and no target configured in it
// (RM 15.9.3, 15.9.4, 15.9.1: OADDR1, OADDR2's ENDUAL and CTLR1's ENGC,
// all zero from the RCC reset a host's init() starts from) - so at 24 MHz
// the client's CTLR1, CKCFGR and OADDR1 read as its init() wrote them; the
// client's own commit() moves FREQ, which times a target's data, and nothing
// else. A host that re-timed any enabled block would have written its own
// row for 24 MHz with PE cleared over the client's: FREQ 24 and the
// standard-mode CKCFGR for 24 MHz in place of the client's for 48 (the
// static_assert below: the two words differ), every run. Then the control:
// the client released, the host up, the round re-times the host's own
// block - FREQ and CKCFGR its row at each rung. Every verdict an equality
// on register words; the figures are taken at 24 MHz and printed at 48.

constexpr auto row48 = i2c_timing_for(48'000'000u, I2cSpeed::standard_100k);
constexpr auto row24 = i2c_timing_for(24'000'000u, I2cSpeed::standard_100k);
static_assert(row48 && row24 && row48->ckcfgr != row24->ckcfgr && row48->freq_mhz == 48u &&
              row24->freq_mhz == 24u);

/// I2C1's words a round could move.
struct I2cWords {
    uint16_t ctlr1;
    uint16_t ctlr2;
    uint16_t ckcfgr;
    uint16_t oaddr1;
};
I2cWords i2c_words() {
    auto& r = I2c<1>::regs();
    return {static_cast<uint16_t>(r.CTLR1), static_cast<uint16_t>(r.CTLR2), static_cast<uint16_t>(r.CKCFGR),
            static_cast<uint16_t>(r.OADDR1)};
}
void print_words(const char* what, const I2cWords& w) {
    print(serial, "  ", what, ": CTLR1 ", hex(w.ctlr1), ", FREQ ", w.ctlr2 & i2c_freq_mask, ", CKCFGR ",
          hex(w.ckcfgr), ", OADDR1 ", hex(w.oaddr1), crlf);
}

void to_i2c_round() {
    {
        constexpr uint8_t own_addr = 0x3A;
        const bool client_up = RoundClient::init(clock, I2cAddressConfig{.own = own_addr});
        const I2cWords before = i2c_words();
        console_drain();
        const bool down = SysClockRounds::set(24'000'000u) == RateChange::done;
        const I2cWords at24 = i2c_words();
        const bool up = SysClockRounds::set(48'000'000u) == RateChange::done;
        const I2cWords back = i2c_words();
        RoundClient::release();
        print_words("the client at 48 MHz", before);
        print_words("at 24 MHz, the host not up", at24);
        print_words("back at 48 MHz", back);
        bench.verdict("the client up at 48 MHz: PE and ACK set, FREQ 48, its CKCFGR the standard row, its address",
                      client_up && (before.ctlr1 & (i2c_pe | i2c_ack)) == (i2c_pe | i2c_ack) &&
                          (before.ctlr2 & i2c_freq_mask) == 48u && before.ckcfgr == row48->ckcfgr &&
                          before.oaddr1 == static_cast<uint16_t>(own_addr << 1));
        bench.verdict("A HOST THAT DOES NOT HOLD THE BLOCK RE-TIMES NOTHING: at 24 MHz and back, the client's "
                      "CTLR1, CKCFGR and OADDR1 as its init() wrote them, FREQ alone moved, by the client",
                      down && up && at24.ctlr1 == before.ctlr1 &&
                          at24.ctlr2 == ((before.ctlr2 & ~i2c_freq_mask) | 24u) &&
                          at24.ckcfgr == before.ckcfgr && at24.oaddr1 == before.oaddr1 &&
                          back.ctlr1 == before.ctlr1 && back.ctlr2 == before.ctlr2 &&
                          back.ckcfgr == before.ckcfgr);

        // The control: the host's own block follows the round.
        const bool host_up = RoundHost::init(clock);
        const I2cWords h48 = i2c_words();
        console_drain();
        const bool hdown = SysClockRounds::set(24'000'000u) == RateChange::done;
        const I2cWords h24 = i2c_words();
        const bool hup = SysClockRounds::set(48'000'000u) == RateChange::done;
        const I2cWords h48b = i2c_words();
        RoundHost::release();
        print_words("the host at 48 MHz", h48);
        print_words("the host at 24 MHz", h24);
        bench.verdict("and the host up: its own block re-timed to its row at each rung (FREQ 48, 24, 48 and their "
                      "CKCFGR), PE kept",
                      host_up && hdown && hup && (h48.ctlr2 & i2c_freq_mask) == 48u && h48.ckcfgr == row48->ckcfgr &&
                          (h24.ctlr2 & i2c_freq_mask) == 24u && h24.ckcfgr == row24->ckcfgr &&
                          (h24.ctlr1 & i2c_pe) != 0u && (h48b.ctlr2 & i2c_freq_mask) == 48u &&
                          h48b.ckcfgr == row48->ckcfgr);
    }
}

void banner() {
    print(serial, crlf, "test_x035_clock on ", device::part_name, " - the clock tree", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
/// Letter o's host, whose init() enables I2C1's two lines: its bodies.
BRIO_CH32_VECTOR(i2c1_ev_handler) { (void)RoundHost::isr(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { (void)RoundHost::error_isr(); }

BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }

int main() {
    boot_hb_gates = brio::rcc()->AHBPCENR;
    boot_flags = brio::Rcc::reset_flags();
    boot_armed = trail.magic == trail_magic ? trail.armed : armed_none;
    trail.magic = 0;
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the tree as the registers hold it", ta_tree);
    bench.letter('b', "the HPRE ladder, down and up, the users committed", tb_ladder);
    bench.letter('c', "the HSI trim", tc_trim);
    bench.letter('d', "the rate against the host's clock", td_bracket);
    bench.letter('e', "the clock output", te_mco);
    bench.letter('f', "the peripheral gates", tf_gates);
    bench.letter('g', "the reset flags one event at a time", tg_reset_flags);
    bench.letter('h', "the tick's period against TIM1, at every rung", th_tick_period);
    bench.letter('o', "one I2C instance, two roles, across a clock round", to_i2c_round);
    bench.letter('r', "the software reset (PFIC_CFGR's SYSRST), then g", tr_software_reset, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "HSI48" : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", brio::crlf);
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
