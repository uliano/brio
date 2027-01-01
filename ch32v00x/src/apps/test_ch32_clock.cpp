// test_ch32_clock - the reference bench suite for the CH32V00x's RCC
// chapter: the tree as it stands, the LSI, the HSI trim, the DynamicClock
// walking the HPRE ladder with the ticker and the console committed at
// every rung, the system clock monitor, the MCO, the peripheral gates.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// NOTHING TO WIRE for `z`. The rate ladder's proof is the console
// itself: at every rung the USART is committed to the new HCLK and prints
// a line, and a line that reads clean means HCLK landed within the
// UART's tolerance of what the clock type claims. A counter on PC4
// (the MCO) would put a number on it - that is a desk job for a scope.
//
// What is exercised, letter by letter:
//   a  the tree at boot: the PLL as the root, HPRE at 1, HSI on with
//      its factory calibration and centred trim, the LSI off, the gates
//      the console opened
//   b  the LSI: on, ready within a bounded wait (timed), off again
//   c  the HSI trim: one step up and down takes and the console still
//      reads, then the centre restored
//   d  the DynamicClock ladder: 48 -> 24 -> 16 -> 12 -> 6 -> 3 MHz and
//      back up, the ticker and the console committed at each rung, ten
//      500-us waits still ten ticks, the wait states following the rate
//   e  the system clock monitor and the MCO
//   f  the peripheral gates: a clock opened, seen, reset, closed
//   h  THE CRYSTAL AS SYSCLK ITSELF, in its own image (on the CH32V006K8
//      the second group image, booted on the HSE at 24 MHz with no PLL):
//      the tree as the boot left it - SWS the HSE, the PLL never on, the
//      wait states for 24 MHz - and the console alive at 115200 on it;
//      an image booted on the PLL says so and claims nothing
//   k  (by name) a bracket of 30 000 ticks between two console lines, for
//      a host that time-stamps them: the root's rate against the host's
//      clock
//   o  ONE I2C INSTANCE, TWO ROLES, ACROSS A CLOCK ROUND (the CH32V006):
//      I2C1's host a user of the clock and not up, its client
//      up - a round leaves the client's block as its init() wrote it; then
//      the host up, and the round re-times its own block
//
// A BOARD WITH NO CRYSTAL (board.hpp: WeAct's) roots the same suite
// on the HSI's PLL, and the two letters about the crystal - g and h - are
// not registered there: on that board they are implemented and not
// verified on the bench.
//
// build: boards = v006k8,v006f8,v003f4
// build: groups.v006k8 = abcgdefko,hk
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/i2c.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/usart.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

#include "board.hpp"

using P = brio::Ch32v00xPlatform<>;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;

// The dynamic clock: the PLL's 48 MHz as the root, the ticker and the
// console as the users it commits. The root's source is the 24 MHz
// crystal the module and the CH32V003 board carry on PA1/PA2 (docs/boards/;
// the HSI on a board with none, the header), so every
// letter runs on the HSE through the PLL and the console alive at
// 115200 is the crystal clock's first proof; the other apps of the
// project stay on the HSI, which every board has. AN IMAGE THAT CARRIES
// LETTER h AND NOT a boots on the crystal ITSELF, 24 MHz with no PLL -
// the root letter h is about; every other image on the PLL.
constexpr bool hse_image = board::has_crystal && brio::test_letters != nullptr &&
                           brio::selection_carries(brio::test_letters, 'h') &&
                           !brio::selection_carries(brio::test_letters, 'a');
/// On a board with no crystal the root is the HSI through the PLL (the
/// header).
using PllBoot = std::conditional_t<board::has_crystal, Clock<ClockSource::pll, 48'000'000, 24'000'000>,
                                   Clock<ClockSource::pll, 48'000'000>>;
using HseBoot = Clock<ClockSource::crystal, 24'000'000, 24'000'000>;
using Boot = std::conditional_t<hse_image, HseBoot, PllBoot>;
/// Letter o's subject, on the CH32V006 alone (the CH32V003's 16 KB keep
/// the suite without it): I2C1's host and its client, both users of the
/// clock, one of them holding the block at a time.
constexpr bool i2c_round_letter = device::part == Ch32Part::v006;
using RoundHost = I2cHost<1>;
using RoundClient = I2cClient<1>;
using SysClock = std::conditional_t<i2c_round_letter, DynamicClock<Boot, Ticker, Serial, RoundHost, RoundClient>,
                                    DynamicClock<Boot, Ticker, Serial>>;
using SysClockRounds = brio::RateRound<brio::Managed<brio::Ch32v00xPlatform<>, SysClock>>;   // its one switch: a clock round
constexpr SysClock clock;

TestBench<Serial> bench;

// The ruler of the suite's waits (util/test_wait.hpp): the ticker's
// composed cycle count at the boot rate. The rate is the DynamicClock's,
// so the ruler is exact only at the root's rate; at a lower rung of
// letter d's ladder its budgets last longer in real time by the divider
// (a drain's 200 ms becomes up to 3.2 s at 3 MHz), which only ever makes
// a time-out more generous. Nothing timed here is read on it below the
// root's rate.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Boot::hz; }
};

/// Every console byte off the wire, bounded (util/test_wait.hpp);
/// false when the console did not go idle within 200 ms.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

// ---------------------------------------------------------------------------
// a - the tree at boot
// ---------------------------------------------------------------------------
void ta_tree() {
    print(serial, "  CTLR=", hex(rcc()->CTLR), " CFGR0=", hex(rcc()->CFGR0),
          " RSTSCKR=", hex(rcc()->RSTSCKR), crlf);
    print(serial, "  HSI cal=", Rcc::hsi_calibration(), " trim=", Rcc::hsi_trim(),
          " PLL on=", Rcc::pll_on(), " ready=", Rcc::pll_ready(),
          " SWS=", hex(Rcc::sysclk_source()), " HPRE=", Rcc::hpre_code(), crlf);
    bench.verdict("the PLL is the system clock", Rcc::sysclk_source() == rcc_sws_pll);
    bench.verdict("HPRE is 1 (the boot rate is the root's)", Rcc::hpre_code() == 0u);
    bench.verdict("the HSI is on and ready", Rcc::hsi_on() && Rcc::hsi_ready());
    if constexpr (Boot::uses_hse) {
        print(serial, "  HSE on=", Rcc::hse_on(), " ready=", Rcc::hse_ready(), " PLLSRC=", Rcc::pll_from_hse(),
              " PCFR1=", hex(afio_pcfr1()), crlf);
        bench.verdict("the HSE is on and ready, and the PLL's source (PLLSRC)",
                      Rcc::hse_on() && Rcc::hse_ready() && Rcc::pll_from_hse());
        bench.verdict("the crystal pads are the oscillator's (AFIO's PA1/PA2 bit, each part's sense)",
                      !Afio::pa1_pa2_are_gpio());
    } else {
        bench.verdict("the PLL's source is the HSI (PLLSRC clear)", !Rcc::pll_from_hse());
    }
    bench.verdict("its trim sits at the centre (16)", Rcc::hsi_trim() == 16u);
    bench.verdict("the PLL is on and locked", Rcc::pll_on() && Rcc::pll_ready());
    bench.verdict("the LSI is off at boot", !Rcc::lsi_on());
    bench.verdict("the part's wait states stand for 48 MHz", (flash_ctl()->ACTLR & 0x3u) == flash_latency_for(48'000'000));
    bench.verdict("the console opened USART1's and PD's gates",
                  Rcc::clock(Bus::pb2, rcc_pb2_usart1 | rcc_pb2_gpiod));
    bench.verdict("SYSCLK has not failed", !Rcc::clock_failed());
}

// ---------------------------------------------------------------------------
// b - the LSI
// ---------------------------------------------------------------------------
void tb_lsi() {
    Rcc::lsi(true);
    // 10 ms: the bench's parts report ready after about 20 us.
    const std::optional<uint32_t> ready = brio::cycles_until<Ruler>([] { return Rcc::lsi_ready(); }, 10'000);
    const uint32_t ready_cycles = ready.value_or(0u);
    print(serial, "  LSI ready after ", ready_cycles, " cycles (", ready_cycles / (Ruler::hz() / 1'000'000u),
          " us)", ready ? "" : ": NOT READY within 10 ms", crlf);
    bench.verdict("the LSI starts and reports ready", Rcc::lsi_on() && Rcc::lsi_ready());
    bench.verdict("within a bounded wait (10 ms)", ready.has_value());
    Rcc::lsi(false);
    (void)delay_us(clock, 100);   // three LSI cycles is 23 us
    bench.verdict("and stops: ready drops after LSION is cleared",
                  !Rcc::lsi_on() && !Rcc::lsi_ready());
}

// ---------------------------------------------------------------------------
// c - the HSI trim
// ---------------------------------------------------------------------------
void tc_trim() {
    const uint8_t centre = Rcc::hsi_trim();
    Rcc::hsi_trim(static_cast<uint8_t>(centre + 1u));
    const uint8_t up = Rcc::hsi_trim();
    console_drain();
    print(serial, "  trim ", centre, " -> ", up,
          Boot::uses_hse ? ": this line was sent at the same rate - the root is the crystal"
                         : ": this line was sent a step off - the root is the HSI itself, within the UART's tolerance",
          crlf);
    console_drain();
    Rcc::hsi_trim(static_cast<uint8_t>(centre - 1u));
    const uint8_t down = Rcc::hsi_trim();
    print(serial, "  trim ", up, " -> ", down, ": and this one at the other", crlf);
    console_drain();
    Rcc::hsi_trim(centre);
    bench.verdict("the trim takes a step up and a step down", up == centre + 1u && down == centre - 1u);
    bench.verdict("and is back at the centre", Rcc::hsi_trim() == centre);
}

// ---------------------------------------------------------------------------
// d - the ladder
// ---------------------------------------------------------------------------
bool rung(uint32_t hz) {
    console_drain();
    const bool switched = SysClockRounds::set(hz) == RateChange::done;
    if (!switched) {
        return false;
    }
    // Twenty 500-us waits are ten ticks whatever the rate: the ticker and
    // the delay table were both committed. The bound, 10 to 12 ticks: the
    // waits are never early; each is late by its own path, in the release
    // listing 74 instructions on the CH32V006 and, with the multiply
    // routine, 134 on the CH32V003, under 1.5 cycles each (delay_us(100) is
    // some 60 cycles late over the plain form's 40 instructions on the
    // CH32V003, docs/ch32v00x/platform.md), so 220 cycles; a tick's handler
    // can lengthen a wait only at its end, 78 cycles. At the slowest rung, 3
    // MHz: 20 x 220 + 12 x 78 cycles = 1.78 ms, so 11.78 ms at the most, and
    // a count begun anywhere in a period reads 10 to 12.
    const uint32_t t0 = Ticker::ticks();
    bool served = true;
    for (uint8_t i = 0; i < 20u; ++i) {
        served = delay_us(clock, 500) && served;
    }
    const uint32_t took = Ticker::ticks() - t0;
    const uint32_t latency = flash_ctl()->ACTLR & 0x3u;
    print(serial, "  ", hz / 1000u, " kHz: HPRE code ", Rcc::hpre_code(), ", ",
          latency, " wait state(s), 20 x 500 us = ", took, " ticks, baud ",
          Serial::actual_baud(SysClock::hz()), crlf);
    return served && took >= 10u && took <= 12u &&
           latency == flash_latency_for(hz) && SysClock::hz() == hz &&
           SysClock::rate_hz(SysClock::rate_index()) == hz;
}

void td_ladder() {
    bool ok = true;
    for (const uint32_t hz : {24'000'000u, 16'000'000u, 12'000'000u, 6'000'000u, 3'000'000u,
                              6'000'000u, 12'000'000u, 24'000'000u, 48'000'000u}) {
        ok = rung(hz) && ok;
    }
    bench.verdict("every rung of the ladder switched, timed and printed clean", ok);
    bench.verdict("a rate no divider reaches is refused, nothing changed",
                  SysClockRounds::set(10'000'000u) == RateChange::refused && SysClock::hz() == 48'000'000u);
    bench.verdict("back at 48 MHz with the part's wait states",
                  Rcc::hpre_code() == 0u && (flash_ctl()->ACTLR & 0x3u) == flash_latency_for(48'000'000));
}

// ---------------------------------------------------------------------------
// o - one I2C instance, two roles, across a clock round (the CH32V006)
// ---------------------------------------------------------------------------
// THE STAGE, nothing addressing the pads: I2C1's client up at 48 MHz with
// its own address, ACK set; the host not up - never brought up on a boot's
// first run of the letter, released by the control below on every later
// one, and either way the block it would re-time holds the client's
// address; a round to 24 MHz, the block read there, and back. The host's commit() re-times
// only a block it holds - its gate open and no target configured in it
// (RM 15.10.3, 15.10.4, 15.10.1: OADDR1, OADDR2's ENDUAL and CTLR1's ENGC,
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
    if constexpr (i2c_round_letter) {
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

// ---------------------------------------------------------------------------
// e - the monitor and the MCO
// ---------------------------------------------------------------------------
void te_monitor() {
    if constexpr (Rcc::has_monitor) {
        Rcc::clear_clock_failed();
        Rcc::monitor(true);
        (void)delay_us(clock, 500);
        bench.verdict("the system clock monitor turns on", Rcc::monitor());
        bench.verdict("and sees no failure on a running clock", !Rcc::clock_failed());
        Rcc::monitor(false);
        bench.verdict("and off", !Rcc::monitor());
    } else {
        Rcc::monitor(true);
        bench.verdict("this part has no system clock monitor: the verb writes nothing and reads false",
                      !Rcc::monitor() && !Rcc::clock_failed());
    }

    Rcc::mco(rcc_mco_sysclk);
    bench.verdict("the MCO selects SYSCLK (PC4, a scope's job to see)", Rcc::mco() == rcc_mco_sysclk);
    Rcc::mco(rcc_mco_hsi);
    bench.verdict("and the HSI", Rcc::mco() == rcc_mco_hsi);
    Rcc::mco(0);
    bench.verdict("and off again", Rcc::mco() == 0u);
}

// ---------------------------------------------------------------------------
// f - the gates
// ---------------------------------------------------------------------------
void tf_gates() {
    constexpr uint32_t tim2 = 1UL << 0;   // RCC_PB1PCENR.TIM2EN
    Rcc::clock(Bus::pb1, tim2, true);
    bench.verdict("TIM2's clock opens on PB1", Rcc::clock(Bus::pb1, tim2));
    Rcc::reset(Bus::pb1, tim2);
    bench.verdict("its reset pulses and clears", (rcc()->PB1PRSTR & tim2) == 0u);
    Rcc::clock(Bus::pb1, tim2, false);
    bench.verdict("and the gate closes", !Rcc::clock(Bus::pb1, tim2));
    bench.verdict("the SRAM's HB gate is open (the reset value)",
                  Rcc::clock(Bus::hb, 1UL << 2));
}

// ---------------------------------------------------------------------------
// g - the HSE
// ---------------------------------------------------------------------------
void tg_hse() {
    // The crystal feeds the PLL that runs this suite (letter a reads the
    // tree); what is left to measure is the clock security system on it.
    Rcc::clear_css_failed();
    Rcc::css(true);
    (void)delay_us(clock, 500);
    const bool armed = Rcc::css();
    const bool quiet = !Rcc::css_failed();
    Rcc::css(false);
    print(serial, "  CSS armed=", armed, " CSSF=", !quiet, " (a crystal that fails would switch SYSCLK to the HSI, turn the "
          "HSE and the PLL off and raise the NMI)", crlf);
    bench.verdict("the clock security system arms on a ready HSE and reports no failure", armed && quiet);
    bench.verdict("and disarms", !Rcc::css());
    // The HSE's part is the register's: PLLSRC, and the crystal pads
    // handed to the oscillator.
    bench.verdict("the PLL's source is the HSE and the crystal pads are the oscillator's",
                  Rcc::pll_from_hse() && !Afio::pa1_pa2_are_gpio());
}

// ---------------------------------------------------------------------------
// h - the crystal as SYSCLK itself
// ---------------------------------------------------------------------------
void th_hse_sysclk() {
    if constexpr (!hse_image) {
        bench.skip("this image boots on the PLL; the crystal as SYSCLK is the image built for letter h");
    } else {
        print(serial, "  CTLR=", hex(rcc()->CTLR), " CFGR0=", hex(rcc()->CFGR0), " ACTLR=", hex(flash_ctl()->ACTLR),
              crlf);
        bench.verdict("SYSCLK is the HSE itself (SWS), HPRE 1: HCLK is the crystal's 24 MHz",
                      Rcc::sysclk_source() == rcc_sws_hse && Rcc::hpre_code() == 0u);
        bench.verdict("the HSE is on and ready, its pads the oscillator's, no bypass",
                      Rcc::hse_on() && Rcc::hse_ready() && !Rcc::hse_bypass() && !Afio::pa1_pa2_are_gpio());
        bench.verdict("the PLL was never turned on", !Rcc::pll_on());
        bench.verdict("the wait states stand for 24 MHz", (flash_ctl()->ACTLR & 0x3u) == flash_latency_for(24'000'000));
        bench.verdict("SYSCLK has not failed", !Rcc::clock_failed());
    }
}

// ---------------------------------------------------------------------------
// k - a bracket of ticks for the host
// ---------------------------------------------------------------------------
/// 30 000 ticks - 30 s on the tick the root clocks - between two console
/// lines: a host that time-stamps the lines as they arrive has the root's
/// rate against its own clock (NTP-disciplined), to the arrival jitter of
/// the probe's bridge over 30 s.
void tk_bracket() {
    bench.figures_only("a bracket for a host to time: the host judges it");
    constexpr uint32_t span = 30'000;
    print(serial, "  bracket ", span, " ticks at ", Boot::hz / 1'000'000u, " MHz: the host's time between this "
                  "line and the next", crlf);
    console_drain();
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < span) {
    }
    print(serial, "  bracket done", crlf);
    console_drain();
}

void banner() {
    print(serial, crlf, "test_ch32_clock - ", device::part_name,
          hse_image             ? " (the 24 MHz crystal as SYSCLK, no PLL, DynamicClock over HPRE)"
          : Boot::uses_hse      ? " (PLL 48 MHz root from the 24 MHz crystal, DynamicClock over HPRE)"
                                : " (PLL 48 MHz root from the HSI - this board has no crystal - DynamicClock over HPRE)",
          crlf);
    bench.menu();
}

} // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
/// Letter o's host, whose init() enables I2C1's two lines: its bodies, on
/// the part that carries the letter (a template, so that the CH32V003's
/// image compiles no host into its vectors).
template <bool on = i2c_round_letter>
void round_host_event() {
    if constexpr (on) {
        (void)RoundHost::isr();
    }
}
template <bool on = i2c_round_letter>
void round_host_error() {
    if constexpr (on) {
        (void)RoundHost::error_isr();
    }
}
BRIO_CH32_VECTOR(i2c1_ev_handler) { round_host_event<>(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { round_host_error<>(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the tree at boot", ta_tree);
    bench.letter('b', "the LSI", tb_lsi);
    bench.letter('c', "the HSI trim", tc_trim);
    if constexpr (board::has_crystal) {
        bench.letter('g', "the HSE: the crystal as the PLL's source, the clock security system on it", tg_hse);
    }
    bench.letter('d', "the DynamicClock ladder", td_ladder);
    bench.letter('e', "the system clock monitor and the MCO", te_monitor);
    bench.letter('f', "the peripheral gates", tf_gates);
    if constexpr (board::has_crystal) {
        bench.letter('h', "the crystal as SYSCLK itself, no PLL (its own image)", th_hse_sysclk);
    }
    bench.letter('k', "a bracket of 30 000 ticks for a host to time (by name)", tk_bracket, false);
    if constexpr (i2c_round_letter) {
        bench.letter('o', "one I2C instance, two roles, across a clock round", to_i2c_round);
    }

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? (hse_image ? "HSE24" : "PLL48") : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", brio::crlf);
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
