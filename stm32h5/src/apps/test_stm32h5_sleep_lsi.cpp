// test_stm32h5_sleep_lsi - THE TIMED SLEEP SITE ON THE LSI: stm32h5/sleep.hpp's
// Stm32h5TimedSleepSite with the RTC on the internal low-speed oscillator at
// the rate the site states by default, DS14258 table 47's ceiling of
// 33600 Hz - the site's directional rule (state a rate not below the true
// one: never early, late by the shortfall) measured where it matters, on a
// clock whose rate no header knows. test_stm32h5_power's letter t runs the
// same site on the LSE crystal; this image is its second build, on the
// other source.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// THE WALL CLOCK IS LPTIM1 ON THE LSE: the RTC is the subject here, so the
// judge is another clock that runs through a Stop - LPTIM1 counting the
// crystal undivided (RM0481 table 108: the LPTIM is available in Stop at
// every scale; only its wake is SVOS3's), a free-running 16-bit counter
// carried in software, read at least once a lap (2 s) by every loop below.
// The DWT cycle counter, which stops in Stop, measures the LSI's rate in
// Run, against the board's crystal under PLL1.
//
// THE DOMAIN: RTCSEL is written once per backup-domain reset (RM0481
// 11.8.45), so the letter takes the domain over on the LSI with the site's
// `wipe_domain` - the backup registers, the backup SRAM and SRAM2 erased,
// the LSE stopped and started again for LPTIM1 - and hands it back on the
// LSE at its end, the same wipe once more, the RTC left for the next
// image's own init; a letter that fails before its wall runs hands it back
// the same way. A letter CUT SHORT (a hang, a reset in the middle of it)
// leaves RTCSEL on the LSI, the backup registers and the backup SRAM
// wiped, perhaps the wake-up timer running: test_stm32h5_power and
// test_stm32h5_round then refuse their timed site at boot. THE RECOVERY is
// this letter run again to its end, green, or a boot of test_stm32h5_rtc,
// which opens the domain on the LSE with a reset - one of the two before
// either of those suites runs.
//
// THE PRECONDITION is a board no debug session has touched since its last
// flash (stm32h5/pwr.hpp, fact 8): bin/brio clears the debug bits after
// every flash. Nothing to wire.
//
//   t  THE TIMED SITE ON THE LSI: the LSI's rate against the crystal (not
//      above the stated 33600, the rule's premise on this part), the
//      alarm's arithmetic at the stated rate, a 500 ms event through a Stop
//      at SVOS5 never early on the LSE's wall and late by no more than the
//      stated-to-true ratio allows, ten rounds of 150 ms the same, kernel
//      time never ahead of the wall, the LSI's rate again at the end (its
//      wander inside the margin the bounds took), the domain back on the
//      LSE
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

using P = brio::Managed<brio::Stm32h5Platform<>>;   // managed: a power manager runs here, every vote commits
constexpr brio::TimedSleepConfig lsi_cfg{.source = brio::RtcClockSource::lsi, .rtcclk_hz = 0, .wipe_domain = true};
using TimedSite = brio::Stm32h5TimedSleepSite<P, SysClock, lsi_cfg>;
static_assert(TimedSite::rate_hz == 33'600u, "the site's default LSI rate is table 47's ceiling");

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

using L1 = Lptim<1>;

// ---- the wall: LPTIM1 on the LSE, carried in software ----------------------
uint32_t wall_acc = 0;
uint16_t wall_last = 0;

/// Counts of the LSE since the wall started, up. Main context; called at
/// least once a lap (65536 counts, 2 s) or a lap is lost.
uint32_t wall() {
    const std::optional<uint16_t> c = L1::count();
    const uint16_t v = c ? *c : L1::count_raw();
    wall_acc += static_cast<uint16_t>(v - wall_last);
    wall_last = v;
    return wall_acc;
}
uint32_t counts_us(uint32_t counts) { return static_cast<uint32_t>((static_cast<uint64_t>(counts) * 1'000'000u) >> 15); }

/// The LSE started (again, after a wipe), LPTIM1 on it undivided as a
/// free-running counter with no interrupt.
bool wall_start() {
    (void)Rcc::lse_enable(LseDrive::medium_high);
    if (!wait_until<Ruler>([] { return Rcc::lse_ready(); }, 4'000'000u)) {
        return false;
    }
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    if (!lptim_bring_up<L1>({.prescaler = LptimPrescaler::div1}, 0u, 0xFFFFu) || !L1::start_continuous()) {
        return false;
    }
    spin_us<Ruler>(200);   // the counter's start, a few kernel clocks
    wall_acc = 0;
    wall_last = L1::count_raw();
    return true;
}

/// One second of DWT cycles, and how many counts the RTC's binary counter
/// (the LSI) and the wall (the LSE) moved across it.
struct Rates {
    uint32_t lsi = 0;
    uint32_t lse = 0;
};
Rates rates_over_a_second() {
    Rates r;
    const uint32_t s0 = TimedSite::witness();
    const uint32_t w0 = wall();
    const uint32_t c0 = CycleCounter::now();
    while (CycleCounter::now() - c0 < SysClock::hz) {
    }
    r.lsi = s0 - TimedSite::witness();   // a down-counter
    r.lse = wall() - w0;
    return r;
}

// ---- the kernel ------------------------------------------------------------
struct Blip {};
struct Woke {};
volatile bool kernel_running = false;
/// The RTC's vector runs the site's body while the letter's kernel runs.
volatile bool site_owns_rtc = false;

struct Probe : Fsm<Probe, SleepVote, PrepareSleep, Resume, Blip, Woke> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Blip> deadline{Blip{}};
    static inline uint16_t blips = 0;
    static inline uint16_t wakes = 0;
    static inline uint32_t blip_wall = 0;
    static void clear() {
        blips = wakes = 0;
        blip_wall = 0;
    }
    static void init() { start(&only); }
    static Status only(const Event& e);
};

using TimedManager = PowerManager<P, TimedSite, PowerConfig{}, Probe>;
using TimedKernel = Tenuto<P, Probe, TimedManager>;

void answer_manager() { post<TimedManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()}); }

Probe::Status Probe::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Exit) { return handled(); },
        [](SleepVote) { return handled(); },
        [](const PrepareSleep& p) {
            p.reply.send(SleepVote{true});
            return handled();
        },
        [](Resume) {
            ++wakes;
            return handled();
        },
        [](Woke) {
            // The model's convention: a wake path with nothing to say says
            // it with SleepRequested{none}, or the manager never disarms.
            answer_manager();
            return handled();
        },
        [](Blip) {
            ++blips;
            blip_wall = wall();
            answer_manager();
            return handled();
        });
}

/// The kernel pumped until the probe's event, at most `guard_ms` of wall.
/// Each turn reads the wall, and no turn outlasts a lap: the longest Stop
/// here is the 500 ms round's.
void pump_until_blip(uint32_t guard_ms) {
    const uint32_t w0 = wall();
    while (Probe::blips == 0u && counts_us(wall() - w0) / 1000u < guard_ms) {
        TimeEvents<P>::process();
        if (!TimedKernel::step()) {
            TimedKernel::idle_if_empty();
        }
    }
    while (TimedKernel::step()) {
    }
}

/// Tick edges that did not come within 2 ms (the tick is 1 ms): judged
/// zero at the letter's end.
uint32_t tick_stalls = 0;

/// Wait for a fresh tick edge, so a deadline armed now is whole ticks away.
void at_tick_edge() {
    const uint32_t t = Ticker::ticks();
    if (!wait_until<Ruler>([t] { return Ticker::ticks() != t; }, 2'000u)) {
        ++tick_stalls;
    }
}

/// The domain handed back on the LSE, wiped once more (the header's "THE
/// DOMAIN"): the RTC's line closed, LPTIM1 released, the LSE started again
/// after the wipe, up to 4 s. True when RTCSEL reads the LSE and the
/// crystal runs.
bool hand_back() {
    Nvic::disable(Rtc::irq());
    L1::release();
    const bool back = RtcDomain::open(RtcClockSource::lse, true) && Rcc::lse_enable(LseDrive::medium_high) &&
                      wait_until<Ruler>([] { return Rcc::lse_ready(); }, 4'000'000u);
    return back && RtcDomain::selected() == RtcClockSource::lse;
}

/// The ceiling of an event `ms` long on the wall, in us, for an LSI
/// measured at `lsi_low` counts a second (the measurement less the
/// wander margin): the wake-up timer counts its 16-count periods of the
/// stated rate at the true one, so the Stop lasts stated / true times the
/// nominal; the resync converts the counts back at the stated rate, so the
/// residual that matures on SysTick is the same fraction short - the
/// event lands at the deadline times stated / true at most. On top, as
/// test_stm32h5_power's letter t charges on the LSE: 2.3 periods of the
/// timer's own flag (51.6.6; 16 x 2.3 / 29760 = 1.24 ms at table 47's
/// floor), a tick of SysTick, the clock's restore (2 ms) and a margin of
/// 0.76 ms - 5 ms.
uint32_t late_ceiling_us(uint32_t ms, uint32_t lsi_low) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ms) * 1000u * TimedSite::rate_hz + lsi_low - 1u) / lsi_low) +
           5'000u;
}

// =============================================================================
// t - the timed site on the LSI
// =============================================================================
void tt_timed_lsi() {
    console_drain();
    const bool site = TimedSite::init();
    const bool lsi_selected = RtcDomain::selected() == RtcClockSource::lsi;
    const bool wall_ok = site && wall_start();
    bench.verdict("the site took the domain on the LSI (wiped), and the wall runs on the LSE through LPTIM1",
                  site && lsi_selected && wall_ok);
    if (!wall_ok) {
        bench.verdict("the domain handed back: RTCSEL the LSE, the crystal running", hand_back());
        return;
    }
    tick_stalls = 0;
    // The rates over one second of the 250 MHz crystal (PLL1 from the 8 MHz
    // HSE): the LSE 32768 within the two crystals' 100 ppm (3.3 counts) and
    // a count of quantization at each end - 32760 .. 32776.
    const Rates r0 = rates_over_a_second();
    print(serial, "  over one second of the core's crystal: the LSI ", r0.lsi, " counts, the LSE ", r0.lse, crlf);
    bench.within("the wall is the LSE: counts in one second of the crystal", r0.lse, 32'760u, 32'776u, "counts");
    // The site states 33600 Hz; the rule needs the true rate not above it.
    // Table 47 promises 29760 .. 33600 Hz over -40 .. 110 C.
    bench.within("the LSI under the stated 33600 Hz (the rule's premise), inside table 47's band", r0.lsi, 29'760u,
                 33'600u, "Hz");
    // The bounds below take the LSI 1 % slower than measured: table 47 has
    // no figure for its wander over seconds at a steady temperature, so the
    // letter measures it again at its end and judges it inside that 1 %.
    const uint32_t lsi_low = r0.lsi - r0.lsi / 100u;

    // The alarm's arithmetic at the stated rate: 500 ticks = 16800 counts =
    // 1050 periods of RTCCLK/16; 40 s = 1 344 000 counts, past the fast
    // clock's 1 048 560, so ck_spre's 2^15 counts: ceil(41.02) = 42.
    TimedKernel::init_all();
    Probe::clear();
    site_owns_rtc = true;
    kernel_running = true;
    Probe::deadline.arm(500u);
    const bool armed = TimedSite::arm(SleepDepth::deep);
    const uint32_t reload = TimedSite::last_reload();
    const bool fast = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    bench.verdict("a 500-tick deadline at the stated 33600 Hz places the wake-up timer at 1050 periods of RTCCLK/16",
                  armed && fast && reload == 1050u);
    Probe::deadline.arm(40'000u);
    (void)TimedSite::arm(SleepDepth::deep);
    const uint32_t reload_slow = TimedSite::last_reload();
    const bool fast_slow = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    bench.verdict("a 40 s deadline goes to the 2^15-count clock, rounded up (42)", !fast_slow && reload_slow == 42u);

    // The round trip: 500 ms through a Stop at SVOS5 (the site's deep rung).
    TimedKernel::init_all();
    Probe::clear();
    console_drain();
    at_tick_edge();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip(3000u);
    const uint32_t to_blip_us = counts_us(Probe::blip_wall - w0);
    const uint32_t kernel_ms = Ticker::millis() - k0;
    const uint32_t ceiling500 = late_ceiling_us(500u, lsi_low);
    print(serial, "  a 500 ms event through a Stop at SVOS5 on the LSI matured after ", to_blip_us, " us of wall (",
          kernel_ms, " ms of kernel tick); the resync put back ", TimedSite::last_advance(), " ticks", crlf);
    // Never early: the deadline armed on a tick edge, 500 ticks of the
    // crystal's tick, less 110 ppm against the LSE (55 us) and the wall's
    // own count at the two readings (30.5 us): 500 000 - 55 - 31 =
    // 499 914 us.
    bench.verdict("the event came", Probe::blips == 1u);
    bench.within("THE EVENT MATURED THROUGH THE STOP, never early, late by the stated-to-true ratio at most",
                 to_blip_us, 499'914u, ceiling500, "us");
    // The tick stood still from the arm to the resync; the resync converts
    // the LSI's counts at the stated rate, so the Stop's 1050 .. 1052.3
    // periods come back as 500 .. 501.1 ticks less the one count, plus the
    // microseconds between the arm and the WFI: more than 400 (a Stop
    // happened) and at most 502.
    bench.within("the sleep was real: the resync handed back the Stop's ticks at the stated rate",
                 TimedSite::last_advance(), 401u, 502u, "ticks");
    bench.verdict("and the round closed by the convention, the clock back",
                  Probe::wakes >= 1u && TimedSite::armed() == SleepDepth::none &&
                      Rcc::sysclk_status() == SysclkSource::pll1);

    // Never early, repeated: ten rounds of 150 ms.
    constexpr uint16_t repeats = 10;
    constexpr uint32_t nominal = 150;
    const uint32_t ceiling150 = late_ceiling_us(nominal, lsi_low);
    uint16_t in_band = 0;
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    uint32_t wall_total = 0, kernel_total = 0;
    for (uint16_t i = 0; i < repeats; ++i) {
        TimedKernel::init_all();
        Probe::clear();
        console_drain();
        at_tick_edge();
        const uint32_t a = wall();
        const uint32_t k = Ticker::millis();
        Probe::deadline.arm(nominal);
        post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        pump_until_blip(1000u);
        const uint32_t kspan = Ticker::millis() - k;
        const uint32_t wspan = counts_us(wall() - a);
        wall_total += wspan;
        kernel_total += kspan;
        if (Probe::blips != 1u) {
            continue;
        }
        const uint32_t us = counts_us(Probe::blip_wall - a);
        lo = us < lo ? us : lo;
        hi = us > hi ? us : hi;
        in_band += (us >= 149'952u && us <= ceiling150) ? 1u : 0u;
    }
    print(serial, "  ", repeats, " rounds of ", nominal, " ms through a Stop: ", lo, " .. ", hi,
          " us of wall (ceiling ", ceiling150, "); over the rounds kernel time ", kernel_total, " ms against ",
          wall_total / 1000u, " ms of wall", crlf);
    // 150 ticks less 110 ppm against the LSE (17 us) and the wall's count
    // (31 us): 149 952 us.
    bench.equals("rounds that matured inside the band, none early", in_band, repeats);
    // Kernel time loses the shortfall across every Stop and never gains:
    // each round's kernel span is at most its wall span (whole ms, one ms
    // of rounding a round).
    bench.at_most("kernel time ahead of the wall over the rounds (ms; ten rounds' rounding allowed)",
                  kernel_total, wall_total / 1000u + repeats, "ms");
    kernel_running = false;
    site_owns_rtc = false;

    // The wander: the LSI's rate again, inside the 1 % the bounds took.
    const Rates r1 = rates_over_a_second();
    print(serial, "  the LSI at the end: ", r1.lsi, " counts a second (", r0.lsi, " at the start)", crlf);
    bench.within("the LSI's rate at the end, within 1 % below the start's (the margin the bounds took) and not above",
                 r1.lsi, lsi_low, r0.lsi + r0.lsi / 100u, "Hz");

    bench.equals("tick edges that did not come within 2 ms", tick_stalls, 0u);
    bench.verdict("the domain handed back: RTCSEL the LSE, the crystal running", hand_back());
}

void banner() {
    print(serial, crlf, "test_stm32h5_sleep_lsi - the timed sleep site with the RTC on the LSI, judged on the LSE",
          crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------

extern "C" void RTC_IRQHandler() {
    if (site_owns_rtc) {
        TimedSite::isr();
    } else {
        (void)brio::Rtc::isr();
        brio::Rtc::clear_wakeup();
    }
    if (kernel_running) {
        brio::post<Probe>(Woke{});
    }
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const uint32_t boot_flags = brio::Reset::take_flags();
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('t', "the timed site on the LSI, judged on the LSE's wall", tt_timed_lsi);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " flags=", brio::hex(boot_flags),
                    brio::crlf);
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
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
