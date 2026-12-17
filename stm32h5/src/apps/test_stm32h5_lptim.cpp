// test_stm32h5_lptim - the reference bench suite for the STM32H5's
// LOW-POWER TIMERS (RM0481 ch. 48): the reserve against the silicon, the
// write handshakes and what they cost, the counter's rate on the LSE, the
// capture of the LSE, the LSI and the HSI with no pad, a PWM timed on its
// pad, the encoder on two pull-walked inputs, and the errata acted on.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it. The kernel timebase built on LPTIM1 is test_stm32h5_tickless's.
//
// NOTHING TO WIRE: LPTIM1's input capture 2 reaches the LSE and the LSI,
// LPTIM2's the HSI/1024, with no pad (tables 536, 537); the PWM on PB4 is
// timestamped by its own EXTI line (stm32h5/exti.hpp, 27 cycles of entry
// warm); the encoder's inputs PA1/PA2 are walked by their own pulls, a pad
// in alternate mode being an input whatever drives it.
//
// THE PADS, free on the three WeAct boards (the same cells in DS14258 and
// DS14540):
//   PA1 LPTIM1_IN1 (AF5)   PA2 LPTIM1_IN2 (AF5)   PB4 LPTIM1_CH2 (AF4)
// PB4 is NJTRST out of reset; the probe speaks SWD and does not use it.
//
// The STM32H523 has LPTIM1 and LPTIM2 alone: there letter a judges the two
// and letter c counts LPTIM1 and LPTIM2, each line on LPTIM3..6 printed as
// compiled out.
//
// What is exercised, letter by letter:
//   a  the block: the instances and their reduced LPTIM4, the kernel-clock
//      field read back, the three sides' refusals, the wake lines unmasked
//      at reset
//   b  THE HANDSHAKES on the LSE: ARROK, CMP1OK, REPOK and DIEROK in
//      cycles and counter clocks, the start's latency, and ES0565 2.11.3
//      (a DIER write clears the flag it touches) reproduced
//   c  THE RATE: LPTIM1, then LPTIM3 to LPTIM6, counting the LSE for 4096
//      counts against HCLK; LPTIM2 on the LSI
//   d  THE CAPTURE with no pad: the LSE and the LSI on LPTIM1's channel 2
//      with the kernel on PCLK3 /16, the HSI/1024 on LPTIM2's
//   e  A PWM on PB4: LPTIM1 channel 2 on the LSE, high time and period on
//      the pad's EXTI line against the crystal
//   f  THE ENCODER: LPTIM1 in sub-mode 3, quadrature walked by pulls, x4
//      both ways, the UP and DOWN flags
//   g  THE 32-BIT COUNT: LptimCounter on LPTIM2, read under a mask across a
//      wrap whose interrupt cannot run there - never a step back, the lap
//      carried, and counted once when the vector runs at the unmask
//   i  the errata as code: disable() is a reset (2.11.1), LPTIM2's
//      channel-1 output masks EXTI line 49 (2.2.32)
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }
void settle_us(uint32_t us) { (void)delay_us(clock, us); }

using L1 = Lptim<1>;
using L2 = Lptim<2>;

/// HCLK cycles per LSE period: 250e6 / 32768.
constexpr double cycles_per_lse = static_cast<double>(SysClock::hz) / 32768.0;

/// The LSE started in main(): DS14258's tSU(LSE) is about 2 s, so a letter
/// run right after the boot waits up to 3 s for it.
bool lse_ok() { return wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000); }

// The PWM's EXTI log (letter e).
using Line4 = ExtInt<Pin<'B', 4>>;
volatile uint32_t rise_at[4] = {}, fall_at[4] = {};
volatile uint32_t rises = 0, falls = 0;

void spin_nops(uint32_t cycles) {
    const uint32_t t0 = CycleCounter::now();
    while (CycleCounter::now() - t0 < cycles) {
        __asm volatile(".rept 64\n\tnop\n\t.endr" ::: "memory");
    }
}

// =============================================================================
// a - the block
// =============================================================================
void ta_block() {
#if defined(LPTIM6_BASE)
    bench.verdict("LPTIM1..6 on this part, LPTIM4 with no channel and no encoder (table 527)",
                  lptim_present(6) && Lptim<4>::channels == 0u && !Lptim<4>::has_encoder && L1::channels == 2u);
#else
    bench.verdict("LPTIM1 and LPTIM2 alone on this part, LPTIM1 with two channels",
                  lptim_present(2) && !lptim_present(3) && !lptim_present(6) && L1::channels == 2u);
#endif
    bench.verdict("wake lines 38 (LPTIM1) and 39 (LPTIM2) unmasked out of reset (18.7.29)",
                  L1::wake_line() && L2::wake_line());
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    const uint8_t code = L1::kernel_clock_code();
    bench.verdict("LPTIM1SEL reads back the LSE (CCIPR2, code 3)", code == 3u);
    bench.verdict("disabled: DIER, ARR and the compare are refused (48.7.9, .12, .13)",
                  !L1::interrupts(LptimFlag::arrm, true) && !L1::set_arr(10) && !L1::set_compare(0, 5));
    bench.verdict("disabled: the start is refused (48.4.7)", !L1::start_continuous());
    const bool cfg = L1::configure({.prescaler = LptimPrescaler::div1});
    L1::enable();
    bench.verdict("configured disabled; enabled: CFGR refused (48.7.10)", cfg && !L1::configure({}));
    bench.verdict("a channel is configured in one store, a second refused while it is enabled (48.7.17)",
                  L1::channel(0, {.capture = false, .enable = true}) && !L1::channel(0, {.capture = true}));
#if defined(LPTIM4_BASE)
    bench.verdict("an encoder interrupt is refused on LPTIM4's reduced set at compile time",
                  !lptim_config_valid(4, {.encoder = true}));
#else
    print(serial, "  LPTIM4's reduced set: compiled out, no LPTIM4 on this part", crlf);
#endif
    L1::release();
}

// =============================================================================
// b - the handshakes
// =============================================================================
void tb_handshakes() {
    if (!lse_ok()) {
        bench.verdict("the LSE runs", false);
        return;
    }
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    (void)L1::configure({});
    L1::enable();
    // Each write timed from its store to its flag, on the DWT.
    auto timed = [](auto store, auto ok) {
        const uint32_t t0 = CycleCounter::now();
        store();
        while (!ok() && CycleCounter::now() - t0 < 2'500'000u) {
        }
        return CycleCounter::now() - t0;
    };
    L1::clear_flags(LptimFlag::all);
    const uint32_t dier = timed([] { (void)L1::interrupts(LptimFlag::arrm, true); }, [] { return L1::dier_ok(); });
    const uint32_t arr = timed([] { (void)L1::set_arr(0xFFFF); }, [] { return L1::arr_ok(); });
    const uint32_t cmp = timed([] { (void)L1::set_compare(0, 100); }, [] { return L1::cmp_ok(0); });
    const uint32_t rep = timed([] { (void)L1::set_repetition(0); }, [] { return L1::rep_ok(); });
    // The start: CNTSTRT stored, the first count seen.
    const uint32_t s0 = CycleCounter::now();
    (void)L1::start_continuous();
    while (L1::count_raw() == 0u && CycleCounter::now() - s0 < 2'500'000u) {
    }
    const uint32_t start = CycleCounter::now() - s0;
    print(serial, "  in HCLK cycles (LSE periods): DIEROK ", dier, " (", static_cast<uint32_t>(dier / cycles_per_lse),
          "), ARROK ", arr, " (", static_cast<uint32_t>(arr / cycles_per_lse), "), CMP1OK ", cmp, " (",
          static_cast<uint32_t>(cmp / cycles_per_lse), "), REPOK ", rep, " (", static_cast<uint32_t>(rep / cycles_per_lse),
          "), start to the first count ", start, " (", static_cast<uint32_t>(start / cycles_per_lse), ")", crlf);
    // 48.4.16 gives REPOK's path as four APB clocks plus three kernel clocks,
    // and ARR and CCR1 cross the same synchronizer: three LSE periods
    // (22888 cycles) plus the store's phase within a period, so under four
    // (30518). DIER's path is not given by the chapter: its figure is
    // measured and printed, and judged against the driver's own bound on
    // every handshake wait (write_spins, 2,000,000 turns of a poll of at
    // least 4 cycles: at least 32 ms), here a quarter of it: 2,000,000
    // cycles, 8 ms.
    bench.verdict("ARROK, CMP1OK and REPOK land within four LSE periods (three kernel clocks and the phase)",
                  arr < 30'600u && cmp < 30'600u && rep < 30'600u);
    bench.verdict("DIEROK lands within 8 ms, a quarter of the driver's handshake bound", dier < 2'000'000u);
    // 48.4.7's note: three kernel clocks between CNTSTRT and the counter's
    // start, and the first count one period later: four to five periods.
    bench.verdict("the counter's first count four to five LSE periods after CNTSTRT",
                  start >= 3u * 7629u && start <= 5u * 7630u + 100u);

    // ES0565 2.11.3: ARRM standing, the ARRM enable written: the flag goes.
    (void)L1::set_arr(3);
    (void)L1::wait_arr_ok();
    settle_us(200);   // six counts: the 0..3 counter wraps at least once
    const bool standing = (L1::status() & LptimFlag::arrm) != 0u;
    (void)L1::interrupts(LptimFlag::arrm, false);
    (void)L1::wait_dier_ok();
    const bool after_write = (L1::status() & LptimFlag::arrm) != 0u;
    print(serial, "  ARRM standing ", standing ? "yes" : "no", ", after its enable bit was written ",
          after_write ? "still set" : "cleared", crlf);
    bench.verdict("ES0565 2.11.3 reproduced: writing ARRMIE cleared the standing ARRM flag", standing && !after_write);

    // COUNTRST and RSTARE kept apart (48.4.14's warning: nothing in the
    // LPTIM does it). The counter runs 0..3 on the LSE.
    const bool rstare_on = L1::reset_on_read(true);
    const bool countrst_refused = !L1::reset_count();
    const bool rstare_off = L1::reset_on_read(false);
    const bool countrst_taken = L1::reset_count();
    // COUNTRST stays set until the reset lands, three kernel clocks
    // (48.7.11): 92 us on the LSE, far longer than the next store.
    const bool rstare_refused = !L1::reset_on_read(true);
    const bool countrst_landed =
        wait_until<Ruler>([] { return !L1::count_reset_pending(); }, 1'000);
    const bool rstare_after = L1::reset_on_read(true) && L1::reset_on_read(false);
    print(serial, "  RSTARE on ", rstare_on ? "yes" : "no", ", COUNTRST refused under it ",
          countrst_refused ? "yes" : "no", "; COUNTRST taken ", countrst_taken ? "yes" : "no",
          ", RSTARE refused while it is pending ", rstare_refused ? "yes" : "no", crlf);
    bench.verdict("COUNTRST refused while RSTARE is set (48.4.14)", rstare_on && countrst_refused && rstare_off);
    bench.verdict("RSTARE refused while a COUNTRST is pending, taken once it has landed (48.7.11)",
                  countrst_taken && rstare_refused && countrst_landed && rstare_after);
    L1::release();
}

// =============================================================================
// c - the rate
// =============================================================================
/// Instance L counting the LSE for 4096 counts against HCLK: its set-up and
/// the ppm. `name` suffixes the verdicts (empty for LPTIM1).
template <class L>
void lse_rate(const char* label, const char* name) {
    console_drain();
    L::init();
    L::kernel_clock(LptimClock::lse);
    const bool ok = lptim_bring_up<L>({}, 0u, 0xFFFFu) && L::start_continuous();
    // From one count's edge to the edge 4096 counts later (125 ms), each end
    // found by a polling loop on two agreeing reads.
    // A count that never moves ends the first wait at 10 ms (some 330 counts), a
    // count that stops short the second at 250 ms.
    uint16_t c0 = L::count_raw();
    (void)wait_until<Ruler>([&c0] { return L::count_raw() != c0; }, 10'000u);
    const uint32_t t0 = CycleCounter::now();
    c0 = L::count_raw();
    (void)wait_until<Ruler>([&c0] { return static_cast<uint16_t>(L::count_raw() - c0) >= 4096u; }, 250'000u);
    const uint32_t cycles = CycleCounter::now() - t0;
    L::release();
    const double want = 4096.0 * cycles_per_lse;   // 31250000
    const int32_t ppm = static_cast<int32_t>((static_cast<double>(cycles) - want) * 1e6 / want);
    print(serial, "  ", label, ": 4096 LSE counts in ", cycles, " cycles (", ppm, " ppm against 31250000)", crlf);
    bench.verdict("the instance on the LSE set up", name, ok);
    // The crystal bound of the platform suite (two crystals of 50 ppm each,
    // 110) plus the two ends, each one turn of a loop reading CNT over APB3
    // (wait_until()'s turn, a few tens of cycles, under 1 ppm of 31.25
    // million): 112 ppm. A count that stopped short ends the wait at 250 ms,
    // twice the 125 ms expected, far outside the bound.
    bench.verdict("the LSE counted against HCLK within 112 ppm", name, ppm >= -112 && ppm <= 112);
}

void tc_rate() {
    if (!lse_ok()) {
        bench.verdict("the LSE runs", false);
        return;
    }
    lse_rate<L1>("LPTIM1", "");
    // LPTIM3 to LPTIM6, which no other letter drives (LPTIM4 the reduced
    // set), the same count: their gates, resets, base addresses and
    // CCIPR2's kernel fields on the silicon.
#if defined(LPTIM6_BASE)
    lse_rate<Lptim<3>>("LPTIM3", " (LPTIM3)");
    lse_rate<Lptim<4>>("LPTIM4", " (LPTIM4)");
    lse_rate<Lptim<5>>("LPTIM5", " (LPTIM5)");
    lse_rate<Lptim<6>>("LPTIM6", " (LPTIM6)");
#else
    print(serial, "  LPTIM3 to LPTIM6: compiled out, not on this part", crlf);
#endif

    // LPTIM2 on the LSI, against the same ruler.
    Rcc::lsi_enable(true);
    if (wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 1'000)) {   // tSU(LSI) 130 us at most (table 47)
        L2::init();
        L2::kernel_clock(LptimClock::lsi);
        (void)lptim_bring_up<L2>({}, 0u, 0xFFFFu);
        (void)L2::start_continuous();
        uint16_t d0 = L2::count_raw();
        while (L2::count_raw() == d0) {
        }
        const uint32_t u0 = CycleCounter::now();
        d0 = L2::count_raw();
        uint16_t d = d0;
        while (static_cast<uint16_t>(d - d0) < 2048u) {
            d = L2::count_raw();
        }
        const uint32_t lsi_cycles = CycleCounter::now() - u0;
        L2::release();
        const uint32_t lsi_hz = static_cast<uint32_t>(2048.0 * SysClock::hz / lsi_cycles);
        print(serial, "  LPTIM2 on the LSI: 2048 counts in ", lsi_cycles, " cycles, ", lsi_hz, " Hz", crlf);
        bench.verdict("the LSI inside DS14258 table 47's 29.76 .. 33.6 kHz", lsi_hz >= 29'760u && lsi_hz <= 33'600u);
    } else {
        bench.skip("the LSI did not start");
    }
}

// =============================================================================
// d - the capture with no pad
// =============================================================================

/// 64 capture intervals of LptimCapture<L, 1>, summed (the first capture
/// is the origin).
template <class L>
uint32_t capture_sum(bool& ok) {
    using C = LptimCapture<L, 1>;
    C::restart();
    uint32_t sum = 0, got = 0;
    const uint32_t t0 = CycleCounter::now();
    while (got < 64u && CycleCounter::now() - t0 < 250'000'000u) {
        if ((L::status() & C::flag) != 0u) {
            if (const auto d = C::interval()) {
                sum += *d;
                ++got;
            }
        }
    }
    ok = got == 64u && (L::status() & C::overcapture_flag) == 0u;
    return sum;
}

void td_capture() {
    if (!lse_ok()) {
        bench.verdict("the LSE runs", false);
        return;
    }
    console_drain();
    // LPTIM1: the kernel on PCLK3 (250 MHz) /16, 15.625 MHz; channel 2 on
    // the LSE (table 536, IC2SEL 2), a capture every eighth edge: 3814.7
    // counts an interval, 64 of them 244140.6.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool s = LptimCapture<L1, 1>::setup(LptimPrescaler::div16, LptimCapture2Source::lptim1_lse, 3);
    bool ok = false;
    const uint32_t lse_counts = capture_sum<L1>(ok);
    L1::release();
    const double want = 64.0 * 8.0 * 250e6 / 16.0 / 32768.0;
    const int32_t ppm = static_cast<int32_t>((lse_counts - want) * 1e6 / want);
    print(serial, "  LPTIM1 IC2 = LSE: 512 periods in ", lse_counts, " counts of 15.625 MHz (", ppm,
          " ppm against 244141)", crlf);
    bench.verdict("the LSE captured on channel 2, no overcapture", s && ok);
    // The crystal bound, 110 ppm, plus the sum's two ends, each one count of
    // 244141 (4 ppm): 118 ppm.
    bench.verdict("HCLK against the LSE through LPTIM1's capture within 118 ppm", ppm >= -118 && ppm <= 118);

    // The LSI the same way (IC2SEL 1), four edges a capture.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)LptimCapture<L1, 1>::setup(LptimPrescaler::div16, LptimCapture2Source::lptim1_lsi, 2);
    bool okl = false;
    const uint32_t lsi_counts = capture_sum<L1>(okl);
    L1::release();
    const uint32_t lsi_hz = lsi_counts == 0u ? 0u : static_cast<uint32_t>(256.0 * 15'625'000.0 / lsi_counts);
    print(serial, "  LPTIM1 IC2 = LSI: 256 periods in ", lsi_counts, " counts, ", lsi_hz, " Hz", crlf);
    bench.verdict("the LSI captured inside 29.76 .. 33.6 kHz", okl && lsi_hz >= 29'760u && lsi_hz <= 33'600u);

    // LPTIM2: channel 2 on the HSI/1024 (table 537, IC2SEL 1), the internal
    // capture clocks opened (RCC_CCIPR1.TIMICSEL); 62.5 kHz nominal, eight
    // edges a capture.
    tim_internal_capture_clocks(true);
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    (void)LptimCapture<L2, 1>::setup(LptimPrescaler::div16, LptimCapture2Source::lptim2_hsi_div1024, 3);
    bool okh = false;
    const uint32_t hsi_counts = capture_sum<L2>(okh);
    L2::release();
    tim_internal_capture_clocks(false);
    const uint32_t hsi_hz = hsi_counts == 0u ? 0u : static_cast<uint32_t>(512.0 * 1024.0 * 15'625'000.0 / hsi_counts);
    const uint32_t nominal = Rcc::hsi_hz();   // hsi_ker_ck: the HSI after HSIDIV (32 MHz from reset)
    print(serial, "  LPTIM2 IC2 = HSI/1024: 512 periods in ", hsi_counts, " counts: hsi_ker_ck at ", hsi_hz,
          " Hz (HSIDIV gives ", nominal, ")", crlf);
    // The platform suite's HSI bound: DS14258 table 45's 0.47 % at 30
    // degrees, 1 % of temperature drift, 0.12 % over the supply - 1.6 %.
    const uint32_t tol = nominal / 1000u * 16u;
    bench.verdict("hsi_ker_ck within 1.6 % of its divided rate through LPTIM2's capture",
                  okh && hsi_hz >= nominal - tol && hsi_hz <= nominal + tol);
}

// =============================================================================
// e - a PWM on PB4
// =============================================================================
void te_pwm() {
    if (!lse_ok()) {
        bench.verdict("the LSE runs", false);
        return;
    }
    console_drain();
    constexpr PinSel ch2{'B', 4, PinFunction::af4};   // LPTIM1_CH2 (DS14258 table 15)
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    LptimPad<ch2>::claim();
    // ARR 99: a period of 100 LSE counts; duty 25 of 99: CCR2 = 74, the
    // output high while CNT > 74, falling at the ARR match (48.4.19) - 25
    // counts high.
    using Pwm = LptimPwm<L1, 1, 99>;
    const bool ok = Pwm::setup();
    Pwm::duty(25);
    (void)Line4::select();
    (void)Line4::configure(ExtiSense::both);
    (void)Line4::clear();
    (void)Line4::arm(true);
    Nvic::clear_pending(Line4::irq());
    Nvic::enable(Line4::irq());
    (void)Line4::trigger();   // the handler's path into the cache first
    spin_nops(1'000);
    spin_nops(2'000'000);     // the new duty in force (CMP2OK, then an update)
    rises = 0;
    falls = 0;
    spin_nops(3'500'000);     // four periods of 3.05 ms
    Nvic::disable(Line4::irq());
    const uint32_t nr = rises, nf = falls;
    // high: a fall after a rise; period: two rises.
    uint32_t high = 0, period = 0;
    if (nr >= 2u && nf >= 1u) {
        period = rise_at[1] - rise_at[0];
        high = static_cast<int32_t>(fall_at[0] - rise_at[0]) > 0 ? fall_at[0] - rise_at[0] : fall_at[1] - rise_at[0];
    }
    // A duty of 0: CCR2 = top - 1, one count high a period (48.7.13 keeps
    // CCRx below ARR).
    Pwm::duty(0);
    const uint16_t ccr_zero = L1::compare(1);
    const uint16_t duty_zero = Pwm::duty();
    Nvic::enable(Line4::irq());
    spin_nops(2'000'000);     // the new duty in force
    rises = 0;
    falls = 0;
    spin_nops(3'500'000);
    Nvic::disable(Line4::irq());
    Line4::release();
    const uint32_t zr = rises, zf = falls;
    uint32_t high0 = 0;
    if (zr >= 2u && zf >= 1u) {
        high0 = static_cast<int32_t>(fall_at[0] - rise_at[0]) > 0 ? fall_at[0] - rise_at[0] : fall_at[1] - rise_at[0];
    }
    L1::release();
    LptimPad<ch2>::release();
    const double want_high = 25.0 * cycles_per_lse, want_period = 100.0 * cycles_per_lse;
    const int32_t ph = static_cast<int32_t>((high - want_high) * 1e6 / want_high);
    const int32_t pp = static_cast<int32_t>((period - want_period) * 1e6 / want_period);
    print(serial, "  PB4: high ", high, " cycles (", ph, " ppm against 25 LSE periods), period ", period, " cycles (",
          pp, " ppm against 100), ", nr, " rises and ", nf, " falls", crlf);
    bench.verdict("the PWM set up and its edges seen", ok && nr >= 2u && nf >= 1u);
    // The waveform's arithmetic is judged in LSE periods: a count more or
    // less would move an edge by 7629 cycles, while the stamps (the same
    // warm handler, entered from a NOP) and the crystal's own jitter over
    // 25 periods move it by a few tens (measured over fifteen runs: the high
    // time within 25 cycles); the rate itself is letter c's.
    const uint32_t high_periods = static_cast<uint32_t>(high / cycles_per_lse + 0.5);
    const uint32_t period_periods = static_cast<uint32_t>(period / cycles_per_lse + 0.5);
    bench.verdict("25 LSE periods high (CNT 75..99: high while CNT > CCR2, low from the ARR match)",
                  high_periods == 25u);
    bench.verdict("100 LSE periods a period (ARR + 1)", period_periods == 100u);
    const uint32_t high0_periods = static_cast<uint32_t>(high0 / cycles_per_lse + 0.5);
    print(serial, "  duty 0: CCR2 ", ccr_zero, ", high ", high0, " cycles, ", zr, " rises and ", zf, " falls", crlf);
    bench.verdict("duty 0 stores CCR2 = ARR - 1 (98), never ARR (48.7.13), and reads back as 1", ccr_zero == 98u && duty_zero == 1u);
    bench.verdict("and gives one LSE period high a period", zr >= 2u && zf >= 1u && high0_periods == 1u);
}

// =============================================================================
// f - the encoder
// =============================================================================
void tf_encoder() {
    using In1 = Pin<'A', 1>;   // LPTIM1_IN1 (AF5)
    using In2 = Pin<'A', 2>;   // LPTIM1_IN2 (AF5)
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    In1::function(PinFunction::af5, {.pull = PinPull::down});
    In2::function(PinFunction::af5, {.pull = PinPull::down});
    settle_us(100);
    const bool ok = LptimEncoder<L1>::setup(999, LptimClockPolarity::both, LptimFilter::none, true);
    settle_us(500);
    // A quadrature step every 200 us (the inputs no faster than a quarter
    // of the 32 kHz kernel clock, 48.4.15: 122 us at the least), each step a
    // pull moved and four LSE periods to be seen.
    auto set = [](bool a, bool b) {
        In1::pull(a ? PinPull::up : PinPull::down);
        In2::pull(b ? PinPull::up : PinPull::down);
        settle_us(200);
    };
    constexpr bool a_of[4] = {false, true, true, false};
    constexpr bool b_of[4] = {false, false, true, true};
    const uint16_t p0 = LptimEncoder<L1>::position().value_or(0xFFFF);
    L1::clear_flags(LptimFlag::encoder_flags);
    for (int c = 0; c < 10; ++c) {
        for (uint32_t s = 1; s <= 4u; ++s) {
            set(a_of[s % 4u], b_of[s % 4u]);
        }
    }
    const uint16_t p1 = LptimEncoder<L1>::position().value_or(0xFFFF);
    const bool up_or_down_1 = LptimEncoder<L1>::went_up() || LptimEncoder<L1>::went_down();
    L1::clear_flags(LptimFlag::encoder_flags);
    for (int c = 0; c < 10; ++c) {
        for (uint32_t s = 1; s <= 4u; ++s) {
            set(a_of[(4u - s) % 4u], b_of[(4u - s) % 4u]);
        }
    }
    const uint16_t p2 = LptimEncoder<L1>::position().value_or(0xFFFF);
    const bool flag_back = LptimEncoder<L1>::went_up() || LptimEncoder<L1>::went_down();
    L1::release();
    In1::release();
    In2::release();
    const uint16_t moved = static_cast<uint16_t>(p1 - p0) % 1000u;
    print(serial, "  encoder sub-mode 3, ARR 999: ", p0, " -> ", p1, " (forward) -> ", p2, " (back)", crlf);
    bench.verdict("encoder mode set up", ok);
    bench.verdict("ten cycles: forty counts one way (x4)", moved == 40u || moved == 960u);
    bench.verdict("ten back: home", p2 == p0);
    bench.verdict("a direction-change flag on the way back", flag_back);
    (void)up_or_down_1;
}

// =============================================================================
// i - the errata as code
// =============================================================================
void ti_errata() {
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    (void)lptim_bring_up<L1>({.prescaler = LptimPrescaler::div8}, LptimFlag::arrm, 1000u);
    (void)L1::start_continuous();
    const bool was = L1::enabled();
    L1::disable();   // ES0565 2.11.1: an RCC reset, never ENABLE cleared
    const bool forgotten = !L1::enabled() && L1::regs().CFGR == 0u && L1::interrupts() == 0u;
    bench.verdict("disable() is the RCC reset: enabled before, everything forgotten after (2.11.1)", was && forgotten);
    L1::release();

    (void)Exti::interrupt(49, true);   // the reset value, whatever a letter before left
    const bool before = Exti::interrupt(49);
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool ok = LptimPwm<L2, 0, 99>::setup();
    const bool after = Exti::interrupt(49);
    L2::release();
    (void)Exti::interrupt(49, true);   // back to the reset value
    bench.verdict("LPTIM2's channel-1 output masks EXTI line 49 (2.2.32): unmasked before, masked after",
                  ok && before && !after);
}

// =============================================================================
// g - the 32-bit count across a wrap, under a mask
// =============================================================================
using Counter = LptimCounter<L2>;

void tg_count32() {
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    const bool up = Counter::setup(LptimPrescaler::div16);
    Nvic::enable(L2::irq());
    // The top quarter of a lap, with interrupts on: from there the masked
    // window below crosses the wrap and stops a quarter lap after it, half
    // a lap in all - the most count32() is specified for, whatever the
    // kernel clock's rate.
    const bool top = wait_until<Ruler>([] {
        const std::optional<uint16_t> c = L2::count();
        return c.has_value() && *c >= 0xC000u;
    }, 100'000);
    uint32_t first = 0;
    uint32_t last = 0;
    uint32_t readings = 0;
    uint32_t back = 0;
    bool read_ok = up && top;
    uint32_t laps_in = 0;
    uint32_t laps_out = 0;
    if (read_ok) {
        // THE MASK IS THE POINT: the wrap's ARRM vector cannot run inside
        // it, so a count that took the high word alone would fall a whole
        // lap at the wrap. The window is bounded by the cycle counter too,
        // 20 ms, should the counter stop.
        InterruptGuard guard;
        laps_in = Counter::laps();
        const std::optional<uint32_t> v0 = Counter::count32();
        read_ok = v0.has_value();
        first = last = v0.value_or(0u);
        const uint32_t t0 = CycleCounter::now();
        while (read_ok && CycleCounter::now() - t0 < SysClock::hz / 50u) {
            const std::optional<uint32_t> v = Counter::count32();
            if (!v.has_value()) {
                read_ok = false;
                break;
            }
            back += *v < last ? 1u : 0u;
            last = *v;
            ++readings;
            const uint32_t low = *v & 0xFFFFu;
            if (low >= 0x4000u && low < 0x8000u) {
                break;   // past the wrap, a quarter lap on
            }
        }
        laps_out = Counter::laps();
    }
    // The vector runs here, at the unmask, and counts the lap.
    const std::optional<uint32_t> after = Counter::count32();
    const uint32_t laps_after = Counter::laps();
    Nvic::disable(L2::irq());
    L2::release();
    print(serial, "  ", readings, " readings under the mask, ", hex(first), " -> ", hex(last), ", ",
          back, " steps back; laps ", laps_in, " -> ", laps_out, " masked, ", laps_after,
          " after the unmask; the count then ", hex(after.value_or(0u)), crlf);
    // Exact, not a tolerance: a count never runs backwards, the window
    // holds exactly one wrap, and the vector run after it adds the lap the
    // reads had already counted - so the count after the unmask lies ahead
    // of the last masked one by less than half a lap, not by one and a half.
    bench.verdict("under a mask, across the wrap, count32() never steps back and carries the lap "
                  "whose interrupt has not run",
                  read_ok && readings >= 2u && back == 0u && (last >> 16) == (first >> 16) + 1u &&
                      laps_out == laps_in);
    bench.verdict("the lap's interrupt, run at the unmask, is counted once: the count after it is "
                  "less than half a lap ahead",
                  read_ok && after.has_value() && laps_after == laps_out + 1u && *after >= last &&
                      *after - last < 0x8000u);
}

void banner() {
    print(serial, crlf, "test_stm32h5_lptim - the STM32H5's LPTIM: the block, the handshakes, the rate, captures "
          "with no pad, a PWM on its pad, the encoder, the 32-bit count, the errata", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void EXTI4_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    const brio::ExtiPending p = brio::Exti::isr(Line4::mask);
    if (p.rising != 0u && rises < 4u) {
        rise_at[rises] = t;
        rises = rises + 1u;
    }
    if (p.falling != 0u && falls < 4u) {
        fall_at[falls] = t;
        falls = falls + 1u;
    }
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void LPTIM2_IRQHandler() { (void)Counter::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool lse = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the block: instances, kernel clock, refusals, wake lines", ta_block);
    bench.letter('b', "the write handshakes, the start, ES0565 2.11.3", tb_handshakes);
    bench.letter('c', "the rate on the LSE and on the LSI", tc_rate);
    bench.letter('d', "captures with no pad: LSE, LSI, HSI/1024", td_capture);
    bench.letter('e', "a PWM on PB4 timed on its pad", te_pwm);
    bench.letter('f', "the encoder on pull-walked inputs", tf_encoder);
    bench.letter('g', "the 32-bit count across a wrap, under a mask", tg_count32);
    bench.letter('i', "the errata as code", ti_errata);

    if (serial_ok) {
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
