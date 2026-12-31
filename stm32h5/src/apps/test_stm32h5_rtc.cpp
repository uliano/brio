// test_stm32h5_rtc - the reference bench suite of the STM32H5's BACKUP
// DOMAIN (stm32h5/rtc.hpp's RtcDomain and BackupSram): its lock, the LSE,
// the domain reset, the backup SRAM, and what of them survives a reset. The
// RTC and the TAMP that live in the domain are blocks of their own versions
// and have a suite of their own, test_st_rtc_v2.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10. Every time is read
// on the DWT's cycle counter at the board file's 250 MHz from the 8 MHz
// HSE crystal, and the LSE's rate is weighed against it: the bound is the two crystals' tolerances, 50 ppm each (the widest a
// commodity crystal's data sheet states over its temperature range; the
// WeAct schematic gives neither), plus the measurement's own ends. Do not
// touch PC13 - the user key on the H562 boards, the LED on the H523's: on
// these packages a toggling PC13 disturbs the LSE (ES0565 2.2.1, ES0621
// 2.2.1), and no letter drives the LED.
//
// What is exercised, letter by letter:
//   a  the boot story: the domain as this boot found it (RCC_BDCR, RTCSEL,
//      the LSE, INITS, the mode, TAMP's state, the debug freeze bit, the
//      ICSR bits the header calls ALRAWF/ALRBWF), nothing armed that blocks
//      the backup registers
//   l  the LSE: running at the suite's drive, the refusals of
//      Rcc::lse_enable() (another drive, a cast-in 00, the bypass over a
//      running crystal), and its rate against the HSE-PLL core clock over
//      32768 periods (stm32h5/clock.hpp's LseRuler)
//   p  the domain's lock: DBP clear, every write into the domain dropped or
//      refused; DBP set, everything landing again
//   g  the backup SRAM (4 Kbytes on the H562, 2 on the H523), its
//      retention regulator, and what TAMP's BKBLOCK takes of it, with and
//      without RPCFG0
//   d  the domain reset, the LSE's clock-security system armed before it
//      (no detection over the healthy crystal, no disarm without one, the
//      reset its way out); RtcDomain::reset() wipes the domain and, DBP set
//      for the pulse, SRAM2 with it (ES0565 2.2.14), returning once the
//      erase is over (the erratum's step 3: SRAMBUSY clear, the verb's
//      length the erase's, a store after it kept); reset_raw(), 2.2.20's
//      sequence, the same; the LSE restarted after
//
//   e  (by name only) TAMP's ERASE command, BKERASE: the backup SRAM is
//      kept while it is not a protected secret.
//      Not in `z`: it also erases SRAM2, the instruction cache's content and
//      the CRC's registers (RM0481 table 569).
//   v  (by name only) A REAL RESET. The letter writes the backup registers
//      and the backup SRAM, notes the calendar and resets the board through
//      Reset::software(); the next boot finds its token in TAMP_BKP0R and
//      judges what survived. Not in `z`: `z` is one console session a tool
//      judges from a single capture. Run it with
//          brio run <board> v --app test_stm32h5_rtc --timeout 30
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

extern "C" uint32_t __bss_end[];   // the linker script's end of .bss

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The ruler of every span and time-out: the DWT's cycle counter at HCLK.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr uint32_t lse_hz = board::lse_hz;
constexpr uint32_t hz = SysClock::hz;

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// ---- the domain -------------------------------------------------------------

bool boot_dbp = false;
bool boot_lse_ready = false;
uint32_t boot_bdcr = 0;
uint32_t boot_flags = 0;

/// The suite's domain: DBP, the bank's clock, the backup SRAM's clock, the
/// LSE at the suite's drive, RTCSEL on the LSE (the domain reset first if
/// another source stands), RTCEN. Waits up to 4 s for the crystal.
bool domain_ready() {
    RtcDomain::unlock(true);
    RtcDomain::apb_clock(true);
    BackupSram::clock(true);
    if (RtcDomain::selected() != RtcClockSource::lse && RtcDomain::selected() != RtcClockSource::none &&
        !RtcDomain::reset()) {
        return false;
    }
    if (!Rcc::lse_enable(LseDrive::medium_high)) {
        return false;
    }
    if (!brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 4'000'000)) {
        return false;
    }
    if (!RtcDomain::select(RtcClockSource::lse)) {
        return false;
    }
    RtcDomain::enable(true);
    return RtcDomain::enabled();
}

/// TAMP as the letters want it: the backup registers readable, no flag.
void tamp_quiet() {
    Tamp::block(false);
    Tamp::clear_flags(TampFlag::all);
}

/// The opening of every letter but a and v: the domain ready and quiet, or
/// a failed verdict and false.
bool open_letter() {
    if (!domain_ready()) {
        bench.verdict("the backup domain opens on the LSE crystal (DBP, RTCAPBEN, LSERDY within 4 s, "
                      "RTCSEL, RTCEN)",
                      false);
        return false;
    }
    tamp_quiet();
    return true;
}

constexpr RtcSetup bcd_reset_setup{};   // 127 / 255: 256 Hz ck_apre, 1 Hz
constexpr RtcDateTime noon{.hour = 12, .minute = 0, .second = 0, .day = 1, .month = 6, .year = 26, .weekday = 1};

void print_time(const RtcDateTime& d) {
    print(serial, d.year, "-", d.month, "-", d.day, " (wd ", d.weekday, ") ", d.hour, ":", d.minute, ":",
          d.second);
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    RtcDomain::apb_clock(true);
    print(serial, "  at boot: RCC_BDCR ", hex(boot_bdcr), " DBP ", boot_dbp ? 1 : 0, " LSERDY ",
          boot_lse_ready ? 1 : 0, " reset flags ", hex(boot_flags), crlf);
    print(serial, "  now: RTCSEL ", static_cast<uint8_t>(RtcDomain::selected()), " RTCEN ",
          RtcDomain::enabled() ? 1 : 0, " LSEDRV ", Rcc::lse_drive_code(), " ICSR ", hex(Rtc::icsr()), " CR ",
          hex(Rtc::cr()), " PRER ", hex(Rtc::prer()), " CALR ", hex(Rtc::calr()), crlf);
    print(serial, "  TAMP CR1 ", hex(Tamp::config1()), " CR2 ", hex(Tamp::config2()), " CR3 ",
          hex(Tamp::config3()), " SR ", hex(Tamp::status()), " counter ", Tamp::counter(), "; debug freeze ",
          Rtc::debug_freeze() ? 1 : 0, "; backup SRAM ", BackupSram::bytes, " bytes, retained ",
          BackupSram::retained() ? 1 : 0, crlf);
    bench.verdict("a system reset leaves DBP clear (RM0481 10.11.8: the domain is write-protected after "
                  "a reset)",
                  !boot_dbp);
    bench.verdict("no tamper pin is armed (this driver arms none)", !Tamp::any_armed());
    bench.verdict("no tamper flag stands (one would hold the backup registers at 0, 52.7.19)",
                  (Tamp::status() & TampFlag::all) == 0u);
    bench.verdict("the backup register count is the header's 32", Tamp::backup_count == 32u);
    bench.verdict("the LSE's drive is not the forbidden 00 when it runs (ES0565 2.2.17)",
                  !Rcc::lse_enabled() || Rcc::lse_drive_code() != 0u);
}

// =============================================================================
// l - the LSE
// =============================================================================
void tl_lse() {
    if (!open_letter()) {
        return;
    }
    print(serial, "  the LSE was ", boot_lse_ready ? "already running" : "not running", " at this boot; drive ",
          Rcc::lse_drive_code(), ", ", Rcc::lse_mode() == LseMode::crystal ? "crystal" : "bypass", crlf);
    bench.verdict("the LSE runs as a crystal at medium-high drive (code 2)",
                  Rcc::lse_ready() && Rcc::lse_mode() == LseMode::crystal && Rcc::lse_drive_code() == 2u);
    bench.verdict("lse_enable() at the drive in force answers true", Rcc::lse_enable(LseDrive::medium_high));
    bench.verdict("lse_enable() at another drive over a running LSE is refused (11.8.45: written only "
                  "while it is off)",
                  !Rcc::lse_enable(LseDrive::high));
    bench.verdict("a drive code of 0 cast into LseDrive is refused (ES0565 2.2.17)",
                  !Rcc::lse_enable(static_cast<LseDrive>(0)));
    bench.verdict("the digital bypass over a running crystal is refused", !Rcc::lse_enable_bypass());
    bench.verdict("and the LSE still runs at drive 2 after the refusals",
                  Rcc::lse_ready() && Rcc::lse_drive_code() == 2u);
    bench.verdict("the clock-security system cannot be disarmed when it never fired (11.8.45)",
                  !RtcDomain::lse_css(false));

    // 32768 LSE periods (1 s) counted in HCLK cycles, interrupts masked for
    // the span (the kernel's time put back after).
    console_drain();
    const uint32_t cycles = LseRuler::cycles_over(lse_hz);
    Ticker::advance(1000u);
    const uint32_t err = cycles > hz ? cycles - hz : hz - cycles;
    const uint32_t ppm = static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / hz);
    print(serial, "  32768 LSE periods = ", cycles, " cycles at ", hz, " Hz nominal: ", cycles >= hz ? "+" : "-",
          ppm, " ppm (the core against the LSE)", crlf);
    // Bound: the two crystals' 50 ppm each; each end found by a polling loop
    // of a few cycles (LseRuler), under 20 cycles together against 250
    // million (0.1 ppm): 101 ppm.
    bench.verdict("the core clock against the LSE: within 101 ppm (two crystals of 50 ppm, the ends' "
                  "polls)",
                  cycles != 0u && ppm <= 101u);
}

// =============================================================================
// p - the lock
// =============================================================================
void tp_protection() {
    if (!open_letter()) {
        return;
    }
    (void)Tamp::backup(7, 0x77777777u);
    (void)BackupSram::word(7, 0x0BADF00Du);

    // DBP clear: every domain write dropped.
    RtcDomain::unlock(false);
    (void)Tamp::backup(7, 0x12121212u);
    const bool bkp_dropped = Tamp::backup(7) == 0x77777777u;
    // A raw store here is a bus error (the driver's word() says so); the
    // verb refuses it with DBP clear and writes nothing.
    const bool sram_refused = !BackupSram::word(7, 0x34343434u);
    const bool sram_dropped = sram_refused && BackupSram::word(7) == 0x0BADF00Du;
    RtcDomain::enable(false);
    const bool rtcen_kept = RtcDomain::enabled();
    RtcDomain::unlock(true);
    RtcDomain::enable(true);   // in case the clear landed: the letters after need the RTC's clock
    print(serial, "  with DBP clear: BKP7R ", hex(Tamp::backup(7)), ", backup SRAM ",
          hex(BackupSram::word(7)), crlf);
    bench.verdict("DBP clear: a backup register store is dropped", bkp_dropped);
    bench.verdict("DBP clear: BackupSram::word() refuses the store (the silicon's answer is a bus error)",
                  sram_dropped);
    bench.verdict("DBP clear: RCC_BDCR's RTCEN ignores the clear", rtcen_kept);
    (void)Tamp::backup(7, 0x56565656u);
    bench.verdict("DBP set again: the stores land", Tamp::backup(7) == 0x56565656u && RtcDomain::enabled());
}

// =============================================================================
// g - the backup SRAM, no reset
// =============================================================================
uint32_t pattern(uint32_t i) { return (i * 0x01010101u) ^ 0xA5C3965Au; }

void tg_storage() {
    if (!open_letter()) {
        return;
    }
    bool sram = true;
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        (void)BackupSram::word(i, pattern(i));
    }
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        sram = sram && BackupSram::word(i) == pattern(i);
    }
    // The size the data sheet states, against the one the driver takes
    // from the device header: 4 Kbytes on the H562/H563 (DS14258 3.5),
    // 2 Kbytes on the H523 (DS14540 3.5).
    constexpr uint32_t sheet_words = board::is("h523ce") ? 512u : 1024u;
    bench.verdict(board::is("h523ce") ? "the backup SRAM's 512 words hold a pattern"
                                      : "the backup SRAM's 1024 words hold a pattern",
                  sram && BackupSram::words == sheet_words);
    const uint32_t r0 = CycleCounter::now();
    const bool ret = BackupSram::retention(true);
    const uint32_t r1 = CycleCounter::now();
    print(serial, "  BREN set: BRRDY after ", r1 - r0, " cycles", crlf);
    bench.verdict("the retention regulator reports ready (BRRDY)", ret && BackupSram::retained());
    bench.verdict("and switches off", BackupSram::retention(false) && !BackupSram::retained());

    (void)Tamp::backup(3, ~pattern(3));
    Tamp::block(true);
    const bool blocked = Tamp::blocked() && Tamp::backup(3) == 0u;
    const bool sram_free = BackupSram::word(3) == pattern(3);
    Tamp::backup_sram_protected(true);
    const bool sram_blocked_after = BackupSram::word(3) == 0u;
    Tamp::block(false);
    // The other order: RPCFG0 first, then BKBLOCK.
    Tamp::block(true);
    const bool sram_blocked = BackupSram::word(3) == 0u;
    print(serial, "  RPCFG0 set under BKBLOCK: SRAM ", sram_blocked_after ? "blocked" : "readable",
          "; BKBLOCK set under RPCFG0: SRAM ", sram_blocked ? "blocked" : "readable", crlf);
    Tamp::backup_sram_protected(false);
    Tamp::block(false);
    print(serial, "  BKBLOCK: BKP3R ", hex(Tamp::backup(3)), " after; the backup SRAM blocked with RPCFG0: ",
          sram_blocked ? 1 : 0, crlf);
    bench.verdict("BKBLOCK holds the backup registers at 0", blocked);
    bench.verdict("and leaves the backup SRAM alone while RPCFG0 is clear", sram_free);
    // RPCFG0 names the backup SRAM a secret a confirmed tamper erases
    // (52.7.18); BKBLOCK does not take it, in either order (measured).
    bench.verdict("BKBLOCK leaves the backup SRAM readable with RPCFG0 set too, either order",
                  !sram_blocked && !sram_blocked_after);
    bench.verdict("BKBLOCK cleared: the registers are back, unerased", Tamp::backup(3) == ~pattern(3));
}

// =============================================================================
// d - the domain reset
// =============================================================================
/// Eight words at the top of SRAM2 (its base and size the device header's,
/// stm32h5/device_tables.hpp), which this image's .bss stops far below
/// (checked) and its stack, at the top of SRAM3, never reaches.
volatile uint32_t* const sram2_probe = reinterpret_cast<volatile uint32_t*>(sram2_base + sram2_bytes - 0x100u);

void td_domain() {
    if (!open_letter()) {
        return;
    }
    const bool sram2_free = reinterpret_cast<uintptr_t>(__bss_end) <= sram2_base;
    bench.verdict("the image's .bss ends below SRAM2 (the probe words are free)", sram2_free);
    if (!sram2_free) {
        return;
    }
    for (uint32_t i = 0; i < 8u; ++i) {
        sram2_probe[i] = pattern(i);
    }
    // The LSE's clock-security system ARMED (11.4.10): one-way until a
    // failure or a domain reset, so it is armed here, right before the
    // reset that is its way out. 200 ms armed over the healthy crystal: no
    // detection (LSECSSD clear), the RTC still counting on the LSE.
    const bool css_armed = RtcDomain::lse_css(true) && RtcDomain::lse_css();
    const uint32_t ss0 = Rtc::subsecond();
    brio::spin_us<Ruler>(200'000);
    const bool css_quiet = !RtcDomain::lse_css_failed() && Rcc::lse_ready() && Rtc::subsecond() != ss0;
    const bool css_kept = RtcDomain::lse_css();
    const bool css_refused_off = !RtcDomain::lse_css(false);
    print(serial, "  the LSE's CSS armed ", css_armed ? 1 : 0, "; 200 ms later LSECSSD ", RtcDomain::lse_css_failed(),
          ", LSECSSON ", css_kept ? 1 : 0, crlf);
    bench.verdict("lse_css(true) arms the clock-security system over the running LSE (LSECSSON reads 1)", css_armed);
    bench.verdict("200 ms armed over the healthy crystal: no detection, the LSE ready, the RTC counting", css_quiet);
    bench.verdict("armed, it cannot be disarmed without a detection (11.8.45): lse_css(false) refused, still on",
                  css_kept && css_refused_off && RtcDomain::lse_css());
    (void)Tamp::backup(9, 0x99999999u);
    (void)BackupSram::word(9, 0x9A9A9A9Au);
    const bool dbp_before = RtcDomain::unlocked();
    // RAMCFG's bus clock held open around the verb, so its SRAMBUSY can be
    // read after it (reset() puts the clock back as it found it).
    Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, true);
    const uint32_t r0 = CycleCounter::now();
    const bool reset_ok = RtcDomain::reset();
    const uint32_t r1 = CycleCounter::now();
    const bool busy_after = RtcDomain::sram2_erasing();
    sram2_probe[1] = 0x5A5A5A5Au;   // a store the erase would take if it still ran
    const bool sram_gone = brio::wait_until<Ruler>([] { return BackupSram::word(9) == 0u; }, 50'000);
    bool sram2_kept = true;
    for (uint32_t i = 2; i < 8u; ++i) {
        sram2_kept = sram2_kept && sram2_probe[i] == pattern(i);
    }
    const uint32_t reset_cycles = r1 - r0;
    print(serial, "  after reset(): RCC_BDCR ", hex(RtcDomain::bdcr()), " BKP9R ", hex(Tamp::backup(9)),
          " backup SRAM ", hex(BackupSram::word(9)), " SRAM2 probe ", hex(sram2_probe[0]), "; reset() took ",
          reset_cycles, " cycles", crlf);
    bench.verdict("reset(): RTCSEL none, RTCEN off, the LSE off", RtcDomain::selected() == RtcClockSource::none &&
                                                                      !RtcDomain::enabled() && !Rcc::lse_enabled());
    bench.verdict("reset(): the LSE's clock-security system disarmed (LSECSSON 0)", !RtcDomain::lse_css());
    if constexpr (!rtc_shadow_read_sound) {
        // The reset clears RTC_CR, BYPSHAD with it: before an init() sets it
        // again, read() refuses a reading through the shadows (ES0621 2.12.2).
        RtcReading shadow{};
        const bool shadow_read = Rtc::read(shadow);
        bench.verdict("ES0621 2.12.2: BYPSHAD cleared by the reset, read() refuses the shadows",
                      !Rtc::bypass_shadow() && !shadow_read);
    }
    bench.verdict("reset(): the backup register wiped", Tamp::backup(9) == 0u);
    bench.verdict("reset(): the backup SRAM wiped (6.3.1 table 43)", sram_gone);
    bench.verdict("reset() ERASES SRAM2 - DBP is set for the pulse (ES0565 2.2.14)", !sram2_kept);
    // ES0565 2.2.14's step 3: reset() returns once the erase is over. The
    // erase is one AHB clock per word of SRAM2 (RM0481 6.3.4): 65536 / 4 =
    // 16384 cycles on the H562/H563's SRAM2, 81920 / 4 = 20480 on the
    // H523's, begun by the VSWRST store inside the verb. So the verb lasts at
    // least that, less 64 cycles for the skew of the two DWT reads around
    // it, and at most 1024 more for the pulse's four RCC accesses, the
    // gates and one poll of RAMCFG (about 24 cycles while the erase runs).
    constexpr uint32_t erase_cycles = SRAM2_SIZE / 4u;
    bench.verdict("reset() answers true and returns with SRAMBUSY clear (ES0565 2.2.14's step 3)",
                  reset_ok && !busy_after);
#if SRAM2_SIZE == 0x10000
    bench.verdict("reset() lasted the erase: 16384 AHB clocks (RM0481 6.3.4), -64 / +1024",
                  reset_cycles >= erase_cycles - 64u && reset_cycles <= erase_cycles + 1024u);
#else
    bench.verdict("reset() lasted the erase: 20480 AHB clocks (RM0481 6.3.4), -64 / +1024",
                  reset_cycles >= erase_cycles - 64u && reset_cycles <= erase_cycles + 1024u);
#endif
    // A store right after the return outlives the time an erase would have
    // taken: the erase is not still running behind the verb.
    brio::spin_us<Ruler>(2u * erase_cycles / (SysClock::hz / 1'000'000u) + 1u);   // two erases
    bench.verdict("a store into SRAM2 right after reset() is kept", sram2_probe[1] == 0x5A5A5A5Au);
    bench.verdict("reset(): DBP put back as it was", RtcDomain::unlocked() == dbp_before);

    // ES0565 2.2.20's literal sequence.
    for (uint32_t i = 0; i < 8u; ++i) {
        sram2_probe[i] = pattern(i);
    }
    const uint32_t s0 = CycleCounter::now();
    const bool raw_ok = RtcDomain::reset_raw();
    const uint32_t s1 = CycleCounter::now();
    const bool raw_busy = RtcDomain::sram2_erasing();
    sram2_probe[1] = 0xA5A5A5A5u;
    bool erased = true;
    for (uint32_t i = 2; i < 8u; ++i) {
        erased = erased && sram2_probe[i] == 0u;
    }
    brio::spin_us<Ruler>(2u * erase_cycles / (SysClock::hz / 1'000'000u) + 1u);   // two erases
    print(serial, "  after reset_raw() with DBP set: SRAM2 probe ", hex(sram2_probe[0]), " (", s1 - s0,
          " cycles in the verb)", crlf);
    bench.verdict("reset_raw(), 2.2.20's literal sequence, erases SRAM2 as well", erased);
    bench.verdict("reset_raw() waits for the erase too: true, SRAMBUSY clear, the store after it kept",
                  raw_ok && !raw_busy && sram2_probe[1] == 0xA5A5A5A5u);
    Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, false);

    // Back to the suite's domain: the LSE from cold, about 2 s.
    const uint32_t l0 = CycleCounter::now();
    const bool back = domain_ready();
    const uint32_t l1 = CycleCounter::now();
    print(serial, "  the LSE ready again ", (l1 - l0) / (hz / 1000u), " ms after its restart", crlf);
    bench.verdict("the domain opens again on the LSE (within 4 s)", back);
    bench.verdict("and the calendar starts again", back && Rtc::init(bcd_reset_setup, noon) && Rtc::calendar_set());
}

// =============================================================================
// e - the erase command (by name)
// =============================================================================
void te_erase() {
    if (!open_letter()) {
        return;
    }
    (void)Tamp::backup(4, 0x44444444u);
    (void)BackupSram::word(4, 0x45454545u);
    Tamp::backup_sram_protected(false);
    Tamp::erase();
    const bool regs_gone = brio::wait_until<Ruler>([] { return Tamp::backup(4) == 0u; }, 50'000);
    print(serial, "  after BKERASE: BKP4R ", hex(Tamp::backup(4)), " backup SRAM ", hex(BackupSram::word(4)), crlf);
    bench.verdict("BKERASE erases the backup registers", regs_gone);
    bench.verdict("and leaves the backup SRAM while RPCFG0 is clear", BackupSram::word(4) == 0x45454545u);
    (void)Tamp::backup(4, 0x46464646u);
    bench.verdict("the registers take stores again after the erase", Tamp::backup(4) == 0x46464646u);
}

// =============================================================================
// v - a real reset (by name)
// =============================================================================
constexpr uint32_t token_magic = 0xB10C0000u;
constexpr uint32_t token_mask = 0xFFFF0000u;
constexpr RtcDateTime before_reset{.hour = 12, .minute = 34, .second = 56, .day = 1, .month = 6, .year = 26,
                                   .weekday = 1};

void tv_reset() {
    if (!open_letter()) {
        return;
    }
    const bool init_ok = Rtc::init(bcd_reset_setup, before_reset);
    for (uint8_t n = 2; n < Tamp::backup_count; ++n) {
        (void)Tamp::backup(n, pattern(n));
    }
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        (void)BackupSram::word(i, ~pattern(i));
    }
    bench.verdict("the calendar set at 12:34:56, the backup registers and SRAM written", init_ok);
    (void)Tamp::backup(1, (static_cast<uint32_t>(bench.passed()) << 16) | bench.failed());
    (void)Tamp::backup(0, token_magic | 1u);
    print(serial, "  resetting through Reset::software() ...", crlf);
    // The reset declared (TestBench::deliberate_leg()): the next boot
    // resumes only after it (TestBench::resumes()); the record lives in
    // SRAM, which a software reset keeps.
    bench.deliberate_leg("a software reset");
    console_drain();
    Reset::software();
}

/// After the reset: called from main() instead of the banner.
void tv_resume() {
    const uint32_t tally = Tamp::backup(1);
    bench.resume_letter('v', static_cast<uint16_t>(tally >> 16), static_cast<uint16_t>(tally & 0xFFFFu));
    print(serial, crlf, "v (continued after the reset)", crlf);
    print(serial, "  at this boot: RCC_BDCR ", hex(boot_bdcr), " DBP ", boot_dbp ? 1 : 0, " LSERDY ",
          boot_lse_ready ? 1 : 0, " reset flags ", hex(boot_flags), crlf);
    bench.verdict("the reset was the software's (SFTRSTF)", (boot_flags & ResetFlag::software) != 0u);
    bench.verdict("DBP came back clear", !boot_dbp);
    bench.verdict("the LSE was running at boot, nobody having started it (the domain is outside the reset)",
                  boot_lse_ready);
    bench.verdict("RTCSEL and RTCEN kept", (boot_bdcr & RCC_BDCR_RTCSEL_Msk) == (1u << RCC_BDCR_RTCSEL_Pos) &&
                                               (boot_bdcr & RCC_BDCR_RTCEN) != 0u);
    const bool synced = Rtc::wait_sync();
    RtcReading r{};
    const bool read_ok = Rtc::read(r);
    print(serial, "  the calendar: ");
    print_time(r.time);
    print(serial, crlf);
    // The letter set 12:34:56 and reset within a few milliseconds of it; the
    // boot to this line is under a second at 250 MHz: 12:34:56..12:34:58.
    bench.verdict("the calendar kept running through the reset (INITS, 12:34:56..58 on 1 June 26)",
                  synced && read_ok && Rtc::calendar_set() && r.time.hour == 12 && r.time.minute == 34 &&
                      r.time.second >= 56u && r.time.second <= 58u && r.time.day == 1 && r.time.month == 6);
    bool regs = true;
    for (uint8_t n = 2; n < Tamp::backup_count; ++n) {
        regs = regs && Tamp::backup(n) == pattern(n);
    }
    bench.verdict("all 30 patterned backup registers survived", regs);
    BackupSram::clock(true);
    bool sram = true;
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        sram = sram && BackupSram::word(i) == ~pattern(i);
    }
    bench.verdict(board::is("h523ce") ? "the backup SRAM's 512 words survived"
                                      : "the backup SRAM's 1024 words survived",
                  sram);
    RtcDomain::unlock(true);
    (void)Tamp::backup(0, 0u);
    bench.end_letter();
}

void banner() {
    print(serial, crlf, "test_stm32h5_rtc - the backup domain, the LSE and the backup SRAM", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    // Sampled before anything opens the domain: DBP and the LSE as the reset
    // left them (the bank's clock is not in the domain and opens nothing).
    boot_flags = brio::Reset::flags();
    boot_dbp = brio::RtcDomain::unlocked();
    boot_bdcr = brio::RtcDomain::bdcr();
    boot_lse_ready = brio::Rcc::lse_ready();
    brio::RtcDomain::apb_clock(true);

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M33 implements CYCCNT (stm32h5/dwt.hpp)
    const bool lse = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story: the backup domain as this boot found it", ta_boot);
    bench.letter('l', "the LSE: its drive, the refusals, its rate against the core", tl_lse);
    bench.letter('p', "the domain's lock, DBP", tp_protection);
    bench.letter('g', "the backup SRAM, its retention, BKBLOCK", tg_storage);
    bench.letter('d', "the domain reset: the domain and SRAM2 wiped (ES0565 2.2.14); the LSE restarted", td_domain);
    bench.letter('e', "the erase command BKERASE (erases SRAM2 too; by name)", te_erase, false);
    bench.letter('v', "A REAL RESET: what survives it (reboots the board; by name)", tv_reset, false);

    // A pending token means letter v reset the board: resume it - only
    // after the reset it declared; a token found after a hang and a
    // programmer's reset is dropped, and the first letter run reports the
    // hang.
    if ((brio::Tamp::backup(0) & token_mask) == token_magic && !bench.resumes('v')) {
        brio::RtcDomain::unlock(true);
        (void)brio::Tamp::backup(0, 0u);
    }
    const bool pending = (brio::Tamp::backup(0) & token_mask) == token_magic;
    if (serial_ok && pending) {
        tv_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " lse=", lse ? "starting" : "REFUSED", brio::crlf);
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
