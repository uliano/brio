// test_vx03_sleep - the reference bench suite for the POWER chapter of
// the CH32V203 and the CH32V303 and the two sleep sites over it:
// ch32vx03/pwr.hpp over RM ch. 2 (the three modes, the regulator, the
// supply monitor, the two flags, the wake-up pad, what a Standby keeps),
// ch32vx03/sleep.hpp over util/power.hpp's site contract, and
// ch32vx03/bus_activity.hpp - the count of bus masters other than the
// core, which on this family decides whether a sleep is legal at all.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// WHAT RULER MEASURES A SLEEP. The core's counter stops with HCLK in a
// Stop, so the only clock left running is the RTC's: the crystal over
// thirty-two, a tick of 976 us with the prescaler's own down-counter
// under it, which makes the finest span this silicon can measure while
// its core is stopped ONE RTCCLK PERIOD - thirty microseconds. Every
// span printed below in those units is therefore true to within one of
// them, and where a finer answer was wanted the same sleep is taken
// sixteen times and the difference divided.
//
// EVERY LETTER THAT STOPS OR STANDS BY THE CHIP ARMS THE RTC ALARM AS ITS
// WAY BACK FIRST, and a Standby is entered only once that counter has
// been seen counting: no wake here needs a hand, and none needs a
// watchdog to end it.
//
// NO CURRENT IS MEASURED HERE, and this desk has no meter: what the
// low-power regulator and the RAM's low-voltage mode are worth in
// microamps is the one question this suite cannot ask. What it can ask
// is time, flags, counters and the RAM's own contents.
//
// TWO PADS. Letter h - and the third leg of letter w - want a rising
// edge on PA0, the EXTI line that is also the WKUP pad, from outside the
// board; with nothing driving it they report that no edge came and take
// the RTC's backstop instead. THE PAD IS ALSO USART2's CTS on the
// CH32V203, so an instrument that holds it at a level is one the serial
// suite's flow-control letter will fail against. Letter j wants the
// board's wire from PA6 to PA1 (TIM3's first channel into EXTI line 1),
// detects it first, and says so when it is not there.
//
// What is exercised, letter by letter:
//   a  WHAT THE BOOT FOUND: the debug module's three low-power bits
//      (a probe holding the clocks up makes every timing below a
//      fiction), the two flags and their write-one clears, the mode
//      pair written and read back, the Stop's two prices and their
//      interlock, the retention bits - the driver's kept copy, and what
//      the silicon reads back of them - and the regulator trims
//   b  THE SUPPLY MONITOR: the eight thresholds walked from the bottom
//      up with PVDO read at each - which brackets this board's rail
//      between two of them - and EXTI line 16 delivering the crossing
//   c  SLEEP, AND THE COUNT OF BUS MASTERS: a light sleep ended by the
//      tick, an idle() that RETURNS AT ONCE with a DMA channel enabled
//      (and the transfer running on across it), the same with the USB
//      controller attached, and the count back at zero after each
//   d  STOP: on the main regulator and on the low-power one, woken by
//      the RTC's alarm through EXTI line 17 - the span by the RTC's own
//      counter against the counts asked, the wake's cost as an upper
//      bound, the synchronization a wake owes, the tree coming back on
//      the HSI and the time the task takes to put it back, and the tick
//      the deep branch of the idle path drops
//   e  THE TIMED SITE UNDER A REAL KERNEL: first the alarm a disarm
//      leaves behind - a round that placed one and was disarmed before
//      it fired, then a Stop armed with nothing waiting, the old alarm's
//      count waited out awake: no vector, the Stop still armed, the line
//      closed; then a time event five hundred milliseconds out, the loop
//      idling into a Stop, the alarm placed by the site and its counter
//      read as the witness - the event served on the WALL and never
//      early
//   f  THE VOTE ROUND: one not-ok ends it, a standing lock clamps the
//      depth, the deadline guard refuses a deep round before anyone is
//      asked, and an arm over a running DMA channel - of either
//      controller, where the part has two - is refused by the silicon's
//      own fact
//   h  A STOP ENDED FROM OUTSIDE: the pad's EXTI line against the RTC
//      backstop, and the wake-up pad's own flag
//   j  A SLEEP ENDED BY AN EDGE ON THE WIRE: TIM3's one pulse on PA6,
//      started with the tick paused, reaching PA1's line while the core
//      sleeps - and the time from the edge to the line's handler
//   k  A STOP AT EVERY RATE OF A DYNAMICCLOCK: the crystal's PLL at 96,
//      144 and 48 MHz and the bare HSI, each Stop ended by the alarm, the
//      site's disarm() - the clock's own restore() - putting back the rate
//      IN FORCE, and HCLK measured against the RTC after each
//   i  (the parts with an FPU) THE FLOATING-POINT UNIT ACROSS A STOP: the
//      thirty-two f-registers and fcsr loaded, a Stop, and every bit
//      compared, with mstatus.FS read after the wake
//   w  (by name, ENTERS STANDBY - the board comes back through a reset)
//      the RTC alarm as the Standby exit, SBF and the reset chapter's
//      low-power flag at the next boot, the SRAM the retention bit
//      kept; then the same with the line armed as an EVENT, which
//      table 2-1's note says returns instead
//   p  (by name, A PRESS BY HAND, ENTERS STANDBY) THE KEY AS THE STANDBY
//      EXIT: EWUP armed over PA0 - the board's KEY, which ties the pad high
//      when pressed - the RTC alarm twenty seconds out as the backstop, and
//      at the next boot the time the wake took, WUF, the retained token and
//      EWUP given back; a run nobody pressed in is the backstop's, a skip
//   g  (by name, RESETS THE BOARD) the independent watchdog across a
//      Stop: armed short, a Stop asked for long, and the RTC - which
//      counts through both - saying which of the two arrived first
//   r  (by name, FIVE RESETS) WHAT A STANDBY KEEPS: nearly all of SRAM
//      painted, a control across a software reset, then a Standby for
//      each combination of the retention bits, the survivors counted bank
//      by bank at the next boot - the state carried in the backup
//      registers, since .noinit's survival is the question - and PWR_CTLR's
//      bits 16 to 20 read at each boot, before any store: whether they
//      outlived the reset, as 2.4.1's closing note says, on a die that
//      reads them back
//   x  (by name, RESETS THE BOARD) THE INDEPENDENT WATCHDOG THROUGH A
//      STANDBY: the alarm armed first, two seconds out, then the watchdog
//      at some 200 ms; the reset flags, SBF, WUF and the RTC's count at the
//      next boot say which of the two ended it
//   l  (by name, RESETS THE BACKUP DOMAIN TWICE, the last sleep letter)
//      THE TIMED SITE ON THE LSI: one 500 ms deadline placed by the site's
//      arithmetic on the crystal and on the LSI - the LSI stated at the
//      datasheet's upper bound, its true tick measured against the
//      crystal-timed kernel tick - both spans printed, the LSI's judged
//      ended by its alarm, never early and no later than the slowest LSI
//      allows; a key on the console or the KEY ends a Stop the LSI does
//      not; the domain back on the crystal after, and taken back first by
//      a boot that found it elsewhere
//
// The CH32V203's 32 KB parts build it as four images (the groups line);
// the CH32V203C8 as two, the letters that end in the suite's own boot and
// the ones that reset the board (the groups.v203c8 line), each image above
// a twentieth of the part's flash; the CH32V303CB and VC as one.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcdh,efgij,kwp,lrx
// build: groups.v203c8 = abcdefhjk,gilprwx
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <type_traits>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/pwr.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/sleep.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/usb.hpp"
#include "ch32vx03/usbfs.hpp"
#include "ch32vx03/watchdog.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/test_rate.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using P = brio::Managed<brio::Ch32vx03Platform<>>;   // managed: a power manager runs here, every vote commits

/// The board's high-speed crystal, and a rate the USB divider takes
/// whole - the controller is one of the two bus masters this chapter
/// counts, and letter c attaches it.
inline constexpr uint32_t xtal_hz = 8'000'000;
using SysClock = brio::Clock<brio::ClockSource::pll, 96'000'000, xtal_hz>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token the two by-name letters live in: .noinit, which the crt
// neither loads nor zeroes - and which a Standby keeps only as far as
// the retention bit says, one of the things letter w measures.
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5B74;

struct Token {
    uint16_t magic;
    char letter;
    uint8_t leg;
    uint16_t pass;          ///< the letter's tally before the reset, banked
    uint16_t fail;
    uint8_t skipped;
    uint32_t rtc_at_arm;    ///< the RTC count before a sleep that may end in a reset
    uint32_t rtc_at_wake;   ///< and at a wake that did not
    uint32_t pattern;       ///< what the SRAM held before a Standby
    uint8_t returned;       ///< the deep mode came back without a reset
    uint8_t turns;          ///< how many instructions it took to stay stopped
};
/// What letter r paints before a Standby and counts after it: every
/// word of SRAM the program can spare, which is all of it but the
/// sections the linker placed below and seven kilobytes for the stack.
/// In the SAME .noinit object as the token and after it, so the token
/// keeps the lowest address the section has - inside the first
/// retention bank on every part.
inline constexpr uint32_t paint_words = (brio::device::sram_bytes - 7UL * 1024UL) / 4UL;

struct Kept {
    Token token;
    uint32_t paint[paint_words];
};
[[gnu::section(".noinit")]] inline volatile Kept kept;
inline volatile Token& token = kept.token;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;
using KeyPad = Pin<'A', 0>;      ///< the WKUP pad, and EXTI line 0
using KeyInt = ExtInt<KeyPad>;

TestBench<Serial> bench;

/// The letter's tally so far into the token, so a verdict taken before
/// a reset reaches the letter's closing line after it.
void bank_tally() {
    token.pass = bench.passed();
    token.fail = bench.failed();
    token.skipped = bench.skipped();
}

using Plain = Ch32vx03SleepSite<SysClock>;
using Timed = Ch32vx03TimedSleepSite<P, SysClock>;
/// The part's USB controller: the device controller where there is one,
/// the host/device controller on the CH32V303, which has no other. Only
/// its pull-up's count is used here - letter c attaches it.
using Usb = std::conditional_t<device::has_usbd, Usbd<>, Usbfs<>>;
using Copier = DmaChannel<1, 1>;
/// Its slot is a memory-to-memory block's for the whole image, under the
/// channel's copy tag (docs/design/dma.md, "The ownership rule").
static_assert(dma_claim<DmaSlotId<1, 1>, DmaCopyOwner<1, 1>>);

/// The RTC's tick, and the prescaler under it: the site's own, because
/// the site is what programmed the block.
constexpr uint32_t tr_hz = Timed::tr_hz;
constexpr uint32_t tr_div = Timed::prescaler + 1u;
constexpr uint32_t rtcclk_hz = tr_hz * tr_div;

/// What the boot found, read before this program opened anything.
uint32_t boot_flags = 0;
uint32_t boot_ctlr = 0;
uint32_t boot_csr = 0;
uint32_t boot_sctlr = 0;
uint32_t boot_dbg = 0;
bool boot_pwr_gate = false;
bool site_ready = false;
/// The alarm's line as Timed::init() left it, read in main() before the
/// kernel's first init (the manager's, a disarm, closes it too): letter a
/// judges it closed.
bool line_closed_at_init = false;

/// Which body the alarm's vector runs: the raw recorder of letter d or
/// the timed site's own four acts.
volatile bool timed_round = false;
volatile uint32_t alarm_hits = 0;
volatile uint8_t alarm_sws = 0;
volatile uint32_t exti0_hits = 0;
volatile uint32_t pvd_hits = 0;

// ---------------------------------------------------------------------------
// Rulers
// ---------------------------------------------------------------------------

/// The suite's ruler for the spans of a RUNNING core: HCLK cycles, the
/// kernel tick and STK's position composed (ch32vx03/ticker.hpp), at the
/// suite's 96 MHz. It is right only while the tick handler runs once a
/// period, so it measures no span that a Stop stops, that the tick is
/// paused across, or that a clock task re-run crosses - StkWatch below
/// takes those - and its microseconds are right at 96 MHz alone (letter
/// k's spans at the other rates of its DynamicClock are cycles of the
/// rate standing, never converted with it).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;
/// One period of the kernel tick in cycles of the suite's rate.
constexpr uint32_t tick_period_cycles = SysClock::hz / P::ticks_per_second;

/// STK's own counter as a stopwatch, for the spans the ruler cannot
/// take: right after a Stop (the core back on the HSI, the timebase not
/// yet resynchronized), across the clock task's re-run, and with the tick
/// paused (letter j). STK counts to its reload and starts again, so a span
/// is accumulated poll by poll with one period folded in across each wrap
/// - right for a span polled at least once a period, which each of these
/// is (each is shorter than one).
class StkWatch {
public:
    StkWatch() { start(); }

    void start() {
        last_ = stk()->CNTL;
        acc_ = 0;
    }

    uint32_t cycles() {
        const uint32_t period = stk()->CMPLR + 1u;
        const uint32_t now = stk()->CNTL;
        acc_ += (now >= last_) ? (now - last_) : (now + period - last_);
        last_ = now;
        return acc_;
    }

    uint32_t us(uint32_t hz) { return cycles() / (hz / 1'000'000u); }

private:
    uint32_t last_ = 0;
    uint32_t acc_ = 0;
};

/// RTCCLK periods as microseconds, and as milliseconds: the units every
/// span this suite takes of a stopped core is measured in.
constexpr uint32_t fine_us(uint32_t fine) {
    return static_cast<uint32_t>((static_cast<uint64_t>(fine) * 1'000'000u) / rtcclk_hz);
}
constexpr uint32_t fine_ms(uint32_t fine) { return fine / (rtcclk_hz / 1000u); }

/// Let the console finish before the clocks stop: a Stop would freeze
/// the transmitter mid-character, and the wake comes back with a
/// divisor meant for twelve times the HSI. tx_idle() answers for the
/// shift register too (STATR.TC), so nothing follows the wait; a wedged
/// console shows as missing lines.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

/// Wait, awake, for a predicate - bounded, so a wedge ends a letter and
/// not the session. Microseconds waited, at least one, or zero if it
/// never came: the shared wait, in the units this suite prints.
template <class F>
uint32_t us_until(F ready, uint32_t bound_us) {
    const std::optional<uint32_t> took = brio::cycles_until<Ruler>(ready, bound_us);
    return took ? *took / cycles_per_us + 1u : 0u;
}

/// RTC counts since `since`, never negative: count() can return a stale
/// copy up to three counts below the read before it (ch32vx03/rtc.hpp),
/// and an unsigned difference across such a read is some four billion -
/// a bounded wait ended at once, a span of ten counts closed after one.
uint32_t rtc_since(uint32_t since) { return brio::since_clamped(Rtc::count(), since); }

/// The count as it stands, read until two reads in a row agree: a single
/// read can be one of the stale copies count() returns now and then, up
/// to three counts below the count (ch32vx03/rtc.hpp). Bounded at eight
/// further reads, a microsecond each against a count of almost a
/// millisecond; past that the last read is taken.
uint32_t settled_count() {
    uint32_t last = Rtc::count();
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t now = Rtc::count();
        if (now == last) {
            return now;
        }
        last = now;
    }
    return last;
}

/// Place the alarm `counts` ahead of now, with the two flags and the
/// pending bit cleared first. The count it was placed at, or zero if
/// the block refused the write. "Now" is a settled read: an alarm placed
/// three counts past a read three counts stale would name the count
/// already standing, and the event is raised as the counter LEAVES the
/// value armed - it would never come.
uint32_t place_alarm(uint32_t counts) {
    Rtc::clear(rtc_alrf);
    (void)Exti::clear(Rtc::wake_line);
    Pfic::clear_pending(Irq::rtc_alarm);
    if (!Rtc::synchronize()) {
        return 0;
    }
    const uint32_t at = settled_count() + counts;
    return Rtc::alarm(at) ? at : 0u;
}

/// THE EARLIEST an alarm placed two seconds out (place_alarm(2 * tr_hz))
/// can be seen, in milliseconds from a count read right after the
/// placement: that read lands inside the alarm's own write window (186 us
/// at most, letter a) - one count past the settled count at worst, never
/// below it, a stale copy lagging three RTCCLK periods - and the event
/// comes on the armed count or the one after it (letter d). So 2047 whole
/// counts at least, read synchronized: 2047 x 1000 / 1024 = 1999 ms. How
/// late it is seen holds a wake or a whole boot, the crystal's start
/// among it, and no figure for that is written where this suite can cite
/// it: the windows below judge the earliest and print the rest.
constexpr uint32_t two_s_alarm_earliest_ms = ((2u * tr_hz - 1u) * 1000u) / tr_hz;

// ===========================================================================
// a - what the boot found, the mode pair, the two flags
// ===========================================================================
void ta_found() {
    // THE FIRST THING, because everything timed below depends on it: a
    // debugger that keeps FCLK and HCLK alive in a low-power mode makes
    // a sleep a fiction, and this board is measured with a probe
    // attached.
    print(serial, "  DBGMCU_CR=", hex(boot_dbg), " -> sleep=", Pwr::debug_in_sleep() ? 1 : 0,
          " stop=", Pwr::debug_in_stop() ? 1 : 0, " standby=", Pwr::debug_in_standby() ? 1 : 0,
          crlf);
    bench.verdict("the debug module is NOT holding the clocks up - a probe attached to this "
                  "part leaves DBGMCU_CR's three low-power bits alone, so what the letters "
                  "below time is the silicon's own sleep and not the debugger's",
                  !Pwr::debug_holds_clocks());

    print(serial, "  at this boot: PWR gate ", boot_pwr_gate ? "OPEN" : "shut", ", CTLR=",
          hex(boot_ctlr), " CSR=", hex(boot_csr), " SCTLR=", hex(boot_sctlr), ", SBF=",
          (boot_csr & pwr_sbf) != 0u ? 1 : 0, " WUF=", (boot_csr & pwr_wuf) != 0u ? 1 : 0,
          crlf);
    bench.verdict("the PWR block's bus clock is SHUT out of reset, which is why every verb "
                  "of this driver opens it before it reads - a read that skipped the gate "
                  "would report a state the silicon never held",
                  !boot_pwr_gate);
    bench.verdict("and the mode pair out of reset is Sleep: SLEEPDEEP clear in the core's "
                  "own register and PDDS clear in this block's, which is what makes the "
                  "kernel's plain idle a Sleep and nothing deeper",
                  (boot_sctlr & sctlr_sleepdeep) == 0u && (boot_ctlr & pwr_pdds) == 0u);

    // The pair, written and read back. arm() takes PDDS down for a
    // shallow rung too, which is what makes "nothing armed here reaches
    // Standby" a fact of the registers.
    const bool to_stop = Pwr::arm(PwrMode::stop) && Pwr::mode() == PwrMode::stop;
    const bool to_standby = Pwr::arm(PwrMode::standby) && Pwr::mode() == PwrMode::standby;
    const bool pdds_up = (Pwr::ctlr() & pwr_pdds) != 0u;
    const bool to_sleep = Pwr::arm(PwrMode::sleep) && Pwr::mode() == PwrMode::sleep;
    const bool pdds_down = (Pwr::ctlr() & pwr_pdds) == 0u;
    bench.verdict("the three modes are ONE PAIR of bits and the driver writes and reads "
                  "them together - Stop, Standby and back to Sleep, with PDDS raised by the "
                  "middle one and taken down again by the last",
                  to_stop && to_standby && pdds_up && to_sleep && pdds_down);
    bench.verdict("and a Sleep armed by this driver cannot be a Standby by accident: the "
                  "shallow rung clears PDDS as well as SLEEPDEEP (RM 2.3.2's entry "
                  "conditions, both of them)",
                  pdds_down && (pfic_sctlr() & sctlr_sleepdeep) == 0u);

    // The Stop's two prices, and the interlock on the second.
    const bool lp = Pwr::stop_config(StopConfig{StopRegulator::low_power, false}) &&
                    Pwr::stop_config().regulator == StopRegulator::low_power;
    const bool ramlv_refused = !Pwr::stop_config(StopConfig{StopRegulator::main, true});
    const bool untouched = Pwr::stop_config().regulator == StopRegulator::low_power &&
                           !Pwr::stop_config().ram_low_voltage;
    const bool back = Pwr::stop_config(StopConfig{}) &&
                      Pwr::stop_config().regulator == StopRegulator::main;
    bench.verdict("LPDS is set and read back, and RAMLV WITHOUT it is refused with nothing "
                  "written - the chapter's own note on the bit, enforced here rather than "
                  "trusted to the caller",
                  lp && ramlv_refused && untouched && back);

    // What a Standby keeps, per class. On the D6 the first pair governs
    // the whole array and the second does not exist; on the D8 classes
    // the first pair is a 2 KB bank and the second a 30 KB one.
    Pwr::retain_ram(true);
    const bool kept = Pwr::retain_ram();
    Pwr::retain_ram_on_vbat(true);
    const bool kept_vbat = Pwr::retain_ram_on_vbat();
    Pwr::retain_upper_ram(true);
    const bool upper = Pwr::retain_upper_ram();
    Pwr::retain_upper_ram_on_vbat(true);
    const bool upper_vbat = Pwr::retain_upper_ram_on_vbat();
    const uint32_t all_four = Pwr::retention_readback();
    Pwr::retain_ram_on_vbat(false);
    Pwr::retain_upper_ram_on_vbat(false);
    Pwr::retain_upper_ram(false);
    const bool dropped = !Pwr::retain_ram_on_vbat() && !Pwr::retain_upper_ram_on_vbat() &&
                         !Pwr::retain_upper_ram();
    print(serial, "  retention: the first bank covers ", Pwr::ram_retention_bytes,
          " B of this part's ", device::sram_bytes, " B; the second bank ",
          Pwr::has_upper_ram_retention ? "exists" : "is the CH32V203RB's alone",
          "; the four bits set together READ ", hex(all_four), " on the silicon (the driver "
          "keeps its own copy and carries it in every store)", crlf);
    bench.verdict("the retention verbs take a write and answer it back, and the upper bank's "
                  "two answer as the device class has them - false and nothing written where "
                  "2.4.1 reserves them, set where it does not - and every one of them comes "
                  "down again",
                  kept && kept_vbat && (upper == Pwr::has_upper_ram_retention) &&
                      (upper_vbat == Pwr::has_upper_ram_retention) && dropped);

    print(serial, "  the regulator's trims (EXTEN, not this block): LDOTRIM=",
          Pwr::core_voltage(), " ULLDOTRIM=", Pwr::low_power_voltage(), crlf);
    bench.verdict("the core regulator's trim reads its documented reset code of 2 (1.1 V), "
                  "which is the one fact about it this chapter states",
                  Pwr::core_voltage() == 2u);

    // WUF, AND WHAT RAISES IT. 2.4.2 gives the flag two sources - the
    // wake-up pad and the RTC alarm - and the alarm is the one that
    // needs no wire. Whether an alarm that arrives while the core is
    // AWAKE raises it is the question; the pad's half is letter h's and
    // a Standby exit's is letter w's.
    if (site_ready) {
        Pwr::clear_flags();
        const bool clear_before = !Pwr::wakeup_flag();
        // The site's init left the alarm's line closed (it opens it only
        // for an alarm of its own), so the letter opens it, as every
        // letter that places a raw alarm does; the vector's body clears
        // ALRF - so what says the alarm arrived is the handler's own count
        // and not the flag it acknowledged.
        bench.verdict("the timed site's init() leaves the alarm's line closed, its interrupt and its event "
                      "both (read in main() before any kernel init)",
                      line_closed_at_init);
        timed_round = false;
        alarm_hits = 0;
        (void)Rtc::arm_wake(true);
        const uint32_t at = place_alarm(3);
        const uint32_t took = us_until([] { return alarm_hits != 0u; }, 20'000u);
        const bool raised = Pwr::wakeup_flag();
        (void)at;
        Rtc::clear(rtc_alrf);
        (void)Exti::clear(Rtc::wake_line);
        Pfic::clear_pending(Irq::rtc_alarm);
        print(serial, "  an alarm three counts out arrived after ", took,
              " us with the core AWAKE: WUF ", raised ? "SET" : "clear", crlf);
        bench.verdict("AN ALARM THAT ARRIVES WITH THE CORE AWAKE DOES NOT RAISE WUF: 2.4.2 "
                      "gives the flag two sources, and the alarm's half of it is a WAKE and "
                      "not an alarm - what a program reads WUF for is how it came back, and "
                      "the two letters that stop the core are where it is read",
                      clear_before && took != 0u && !raised);
        bench.verdict("and the two clear bits read back as zero always, so a "
                      "read-modify-write of PWR_CTLR acknowledges nothing by accident",
                      (Pwr::ctlr() & (pwr_cwuf | pwr_csbf)) == 0u);

        // The window the alarm's own write costs, against the count it
        // is placed in: what makes a floor of four counts a margin.
        brio::Stopwatch<Ruler> aw;
        aw.start();
        const bool wrote = Rtc::alarm(Rtc::count() + 1000u);
        const uint32_t alarm_us = aw.elapsed() / cycles_per_us;
        print(serial, "  Rtc::alarm() takes ", alarm_us, " us to land, against a count of ",
              1'000'000u / tr_hz, " us", crlf);
        // THE BOUND: alarm() waits for RTOFF before its window and again
        // after it, and a write crosses into RTCCLK in three of its periods
        // (ch32vx03/rtc.hpp, sync_spins) - 6 x 30.52 = 183.1 us at most -
        // plus the stores, the polls' last turns and one kernel tick
        // handler, under 3 us at 96 MHz: 186 us, a fifth of one 976 us count.
        bench.verdict("the alarm's write window is a fraction of ONE count of the ruler it "
                      "is placed on - 186 us at most, two crossings of three RTCCLK periods - "
                      "which is what makes the site's floor of four counts a margin and not "
                      "a guess",
                      wrote && alarm_us <= 186u);
        Rtc::clear(rtc_alrf);
    }
}

// ===========================================================================
// b - the supply monitor
// ===========================================================================
void tb_pvd() {
    print(serial, "  FEATURE_SIGN=", hex(feature_sign()), " -> this die is specified from ",
          Pwr::supply_level() == PwrSupplyLevel::from_2v4 ? "2.4 V" : "1.8 V",
          ", so level0 is ", Pwr::pvd_rising_mv(PvdLevel::level0), " mV rising and level7 ",
          Pwr::pvd_rising_mv(PvdLevel::level7), " mV", crlf);
    bench.verdict("the PVD's millivolts are a fact of the DIE and not of the part number, "
                  "and 33.2.3's inversion test says whether the word may be believed - the "
                  "driver reads it and answers one of the two tables",
                  pvd_rising_mv(PvdLevel::level7, PwrSupplyLevel::from_2v4) >
                      pvd_rising_mv(PvdLevel::level0, PwrSupplyLevel::from_2v4));

    // EXTI line 16 armed as an interrupt on both edges: the crossing of
    // the threshold is what the line delivers, and the sweep below is
    // what crosses it.
    pvd_hits = 0;
    (void)Exti::clear(Pwr::pvd_exti_line);
    Pfic::clear_pending(Irq::pvd);
    Pfic::enable(Irq::pvd);
    (void)Pwr::arm_pvd(true);

    bool monotonic = true;
    bool low_seen = false;
    uint16_t last_not_low = 0;
    uint16_t first_low = 0;
    for (uint8_t code = 0; code < pvd_level_count; ++code) {
        const PvdLevel level = static_cast<PvdLevel>(code);
        (void)Pwr::pvd(true, level);
        (void)delay_us(clock, 200);
        if (Pwr::supply_low()) {
            if (!low_seen) {
                first_low = Pwr::pvd_rising_mv(level);
            }
            low_seen = true;
        } else {
            if (low_seen) {
                monotonic = false;
            }
            last_not_low = Pwr::pvd_rising_mv(level);
        }
    }
    const uint32_t edges = pvd_hits;
    (void)Pwr::pvd(false);
    (void)Pwr::arm_pvd(false);
    Pfic::disable(Irq::pvd);

    print(serial, "  the ladder: not low up to ", last_not_low, " mV");
    if (low_seen) {
        print(serial, ", low from ", first_low, " mV - the rail is between them", crlf);
    } else {
        print(serial, ", never low: the whole ladder is under this board's rail", crlf);
    }
    print(serial, "  the sweep raised ", edges, " crossing(s) on EXTI line 16", crlf);
    bench.verdict("PVDO is a LEVEL and not a latch, and walked from the bottom up it never "
                  "reads low here - which places this board's rail ABOVE the highest "
                  "threshold of the die's own table, and leaves the crossing itself to a "
                  "supply this desk cannot vary",
                  monotonic && !low_seen && last_not_low == Pwr::pvd_rising_mv(PvdLevel::level7));

    // The line the detector's output is wired to, proved where the
    // analogue crossing cannot be: 9.5.1's software trigger reaches the
    // same flag and the same vector, and an armed line is what it needs
    // (a line enabled nowhere raises nothing here - exti.hpp's fact 5).
    pvd_hits = 0;
    (void)Pwr::pvd(true, pvd_level_lowest);
    (void)Pwr::arm_pvd(true);
    Pfic::enable(Irq::pvd);
    const bool triggered = Exti::trigger(Pwr::pvd_exti_line);
    const uint32_t forced = us_until([] { return pvd_hits != 0u; }, 10'000u);
    (void)Pwr::pvd(false);
    (void)Pwr::arm_pvd(false);
    Pfic::disable(Irq::pvd);
    print(serial, "  the software trigger on line 16 reached the PVD's own vector in ",
          forced, " us", crlf);
    bench.verdict("and the detector's output is wired to EXTI line 16, which reaches a "
                  "vector of its own: the line armed and raised by the software trigger "
                  "delivered, and the driver's handler body cleared the flag - the path a "
                  "real supply excursion would take",
                  triggered && forced != 0u && !Exti::pending(Pwr::pvd_exti_line));
    bench.verdict("with the detector disarmed the line is quiet again and PVDE reads clear",
                  !Pwr::pvd());
}

// ===========================================================================
// c - Sleep, and the count of bus masters
// ===========================================================================

/// The two cells the memory-to-memory block moves between. Neither end
/// increments, so 65535 items are milliseconds of work and two bytes of
/// RAM - which is what a 10 KB part can afford.
volatile uint8_t source_cell = 0;
volatile uint8_t sink_cell = 0;

DmaTransfer long_copy() {
    return DmaTransfer{
        .peripheral = &source_cell,
        .memory = &sink_cell,
        .count = 65535u,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = true,
                   .peripheral_increment = false,
                   .memory_increment = false,
                   .peripheral_width = DmaWidth::byte,
                   .memory_width = DmaWidth::byte,
                   .priority = DmaPriority::low},
    };
}

/// Eight idle() calls in a row, the cycles they cost and the ticks they
/// covered: the shape of the question "did the loop sleep?".
struct IdleCost {
    uint32_t cycles;
    uint32_t ticks;
};

IdleCost eight_idles() {
    const uint32_t t0 = Ticker::ticks();
    brio::Stopwatch<Ruler> w;
    w.start();
    for (uint8_t i = 0; i < 8u; ++i) {
        P::CriticalSection cs;
        P::idle();
    }
    const uint32_t cycles = w.elapsed();
    return IdleCost{cycles, Ticker::ticks() - t0};
}

void tc_sleep() {
    bench.verdict("with nothing but the core on the bus the count of active masters is "
                  "zero - which is the only value at which a sleep of any depth is legal "
                  "on this family",
                  P::bus_masters_active() == 0u);

    const bool light = Plain::arm(SleepDepth::light);
    bench.verdict("the ladder's shallow rung is the plain Sleep, and armed() answers NONE "
                  "for it: between Sleep and Stop this family has nothing, so light maps "
                  "to what the kernel's idle does anyway and the site says so",
                  light && Plain::armed() == SleepDepth::none && Pwr::mode() == PwrMode::sleep);

    console_drain();
    const uint32_t t1 = Ticker::ticks();
    uint8_t calls = 0;
    brio::Stopwatch<Ruler> w;
    w.start();
    while (Ticker::ticks() == t1 && calls < 20u) {
        {
            P::CriticalSection cs;
            P::idle();
        }
        ++calls;
    }
    const uint32_t slept_us = w.elapsed() / cycles_per_us;
    Plain::disarm();
    print(serial, "  armed light: ", calls, " idle() call(s) and ", slept_us,
          " us to the next tick", crlf);
    bench.verdict("a light sleep is ended by the kernel's own tick, inside one tick period, "
                  "and the tick went on counting through it - the core clock is gated and "
                  "nothing else is",
                  calls >= 1u && calls < 20u && Ticker::ticks() > t1);

    // A DMA channel is a bus master, and in a sleep of any depth here it
    // would get no cycle at all. So the channel counts itself, and the
    // idle path reads the count.
    Dma<1>::open();
    Copier::stop();
    source_cell = 0xA5;
    sink_cell = 0;
    const bool quiet_before = P::bus_masters_active() == 0u;
    const bool loaded = Copier::load(long_copy());
    const uint8_t with_dma = P::bus_masters_active();
    const uint16_t left0 = Copier::remaining();
    const IdleCost dma_idle = eight_idles();
    const uint16_t left1 = Copier::remaining();
    const uint32_t done_us = us_until([] { return (Copier::flags() & DmaFlag::complete) != 0u; },
                                      200'000u);
    const uint8_t moved = sink_cell;
    const uint16_t left2 = Copier::remaining();
    const uint8_t still_counted = P::bus_masters_active();
    Copier::stop();
    const uint8_t after_stop = P::bus_masters_active();

    print(serial, "  a memory-to-memory block of 65535 items: the count reads ", with_dma,
          ", eight idle() calls cost ", dma_idle.cycles, " HCLK cycles over ",
          dma_idle.ticks, " tick(s), and the channel went from ", left0, " to ", left1,
          " items left", crlf);
    print(serial, "  the block finished in ", done_us, " us with ", left2,
          " left and the sink holding ", hex(moved), "; EN still up counts ", still_counted,
          ", stop() brings it to ", after_stop, crlf);
    bench.verdict("A CHANNEL COUNTS ITSELF: with EN up the platform reports one active bus "
                  "master, and it is the transition that is counted, in the one verb every "
                  "engine and every task goes through",
                  quiet_before && loaded && with_dma == 1u);
    // THE BOUND is the claim's own: a sleeping idle() returns at the next
    // tick, so eight of them span seven ticks at least; eight that return
    // at once span under one tick period (SysClock::hz /
    // P::ticks_per_second cycles), with at most one tick landing inside.
    // Their own cost - the handful of cycles each - is printed above.
    bench.verdict("and idle() RETURNS AT ONCE over it - eight calls together cost less than "
                  "the one tick period a single tick-ended sleep can cost, the loop spins, "
                  "and the transfer ran on across them",
                  dma_idle.cycles < tick_period_cycles && dma_idle.ticks <= 1u &&
                      left1 < left0);
    bench.verdict("the block completed with its data moved - which is what a sleep taken "
                  "over it would have broken and not merely slowed",
                  done_us != 0u && left2 == 0u && moved == 0xA5u);
    bench.verdict("A CHANNEL ITS OWNER HAS NOT TAKEN DOWN STILL COUNTS, because EN stays "
                  "set when a block completes here - the count says what the registers "
                  "say - and stop() is what releases it",
                  still_counted == 1u && after_stop == 0u);

    // The other master on this part: the USB device controller, from the
    // pull-up to the detach. The controller is not brought up here - the
    // count is held by the pull-up itself, which is what a host sees.
    const bool usb_quiet = P::bus_masters_active() == 0u;
    Usb::template connect<P>(true);
    const uint8_t with_usb = P::bus_masters_active();
    const IdleCost usb_idle = eight_idles();
    Usb::template connect<P>(false);
    const uint8_t after_detach = P::bus_masters_active();
    print(serial, "  the USB pull-up: the count reads ", with_usb,
          ", eight idle() calls cost ", usb_idle.cycles, " cycles, the detach leaves ",
          after_detach, crlf);
    bench.verdict("AN ATTACHED CONTROLLER HOLDS ONE COUNT from its pull-up to its detach, "
                  "and while it does the idle path does not sleep - which is what turns "
                  "the old rule 'a program with USB never idles' into a mechanism the "
                  "program does not have to keep",
                  usb_quiet && with_usb == 1u && usb_idle.cycles < tick_period_cycles &&
                      usb_idle.ticks <= 1u && after_detach == 0u);
}

// ===========================================================================
// d - Stop, on both regulators
// ===========================================================================

/// One Stop, measured on the only ruler that survives it.
struct StopRun {
    bool ok = false;
    uint32_t counts = 0;      ///< asked for
    uint32_t span = 0;        ///< arm to the synchronized read at the wake, in RTCCLK periods
    uint32_t overshoot = 0;   ///< past the alarm's own boundary, same units
    uint32_t sync_us = 0;     ///< what the first synchronize() after the wake cost
    uint8_t sws = 0xFF;       ///< SYSCLK as the wake found it
    uint32_t ticks = 0;       ///< what the kernel's own timebase counted across it
    uint8_t turns = 0;        ///< idle() calls it took, the stale latched event included
};

/// The count and the phase of the tick in progress, read together: two
/// registers of one clock domain, so the phase is read on both sides and
/// a reload between them is a re-read.
struct RtcNow {
    uint32_t count;
    uint32_t phase;
};

RtcNow rtc_now() {
    for (uint8_t i = 0; i < 4u; ++i) {
        const uint32_t d1 = Rtc::divider();
        const uint32_t c = Rtc::count();
        const uint32_t d2 = Rtc::divider();
        if (d2 <= d1) {
            return RtcNow{c, tr_div - 1u - d2};
        }
    }
    return RtcNow{Rtc::count(), 0};
}

/// Arm `depth`, stop, and measure. The clock is NOT put back: a burst
/// leaves the tree on the HSI so that every repeat pays the same, and
/// the caller restores when it wants to print.
StopRun one_stop(SleepDepth depth, uint32_t counts) {
    StopRun r{};
    r.counts = counts;
    Rtc::clear(rtc_alrf);
    (void)Exti::clear(Rtc::wake_line);
    Pfic::clear_pending(Irq::rtc_alarm);
    if (!Rtc::synchronize()) {
        return r;
    }
    const RtcNow at_arm = rtc_now();
    const uint32_t at = at_arm.count + counts;
    if (!Rtc::alarm(at)) {
        return r;
    }
    const uint32_t t0 = Ticker::ticks();
    // Both counters, because what ends the wait is either of them and a
    // letter that ran before this one must not decide it.
    alarm_hits = 0;
    exti0_hits = 0;
    alarm_sws = 0xFF;
    if (!Plain::arm(depth)) {
        return r;
    }
    // THE FIRST WFE MAY NOT SLEEP AT ALL, and that is the idiom and not
    // a fault: this core's idle path latches events, so an interrupt
    // that turned pending between the decision to sleep and the
    // instruction ends the wait at once - the console's own byte is
    // usually the one. The loop is what a kernel does anyway: it idles
    // again until the thing it is waiting for has happened.
    while (alarm_hits == 0u && exti0_hits == 0u && r.turns < 40u) {
        {
            P::CriticalSection cs;
            P::idle();   // the Stop; the handler runs as this returns
        }
        ++r.turns;
    }
    // Back, on the HSI, with the STK counting its cycles again - HSI
    // cycles, the timebase not committed: STK's own count, not the ruler.
    StkWatch w;
    const bool synced = Rtc::synchronize();
    r.sync_us = w.us(brio::hsi_hz);
    const RtcNow at_wake = rtc_now();
    r.ticks = Ticker::ticks() - t0;
    r.sws = alarm_sws;
    // The count differences clamped at zero (rtc_since()'s reason): a
    // stale read at the wake is a short span, never four billion.
    const uint32_t whole = brio::since_clamped(at_wake.count, at_arm.count) * tr_div + at_wake.phase;
    r.span = whole > at_arm.phase ? whole - at_arm.phase : 0u;
    r.overshoot = brio::since_clamped(at_wake.count, at) * tr_div + at_wake.phase;
    r.ok = synced && (alarm_hits != 0u || exti0_hits != 0u);
    return r;
}

/// The same, sixteen times, adding the overshoots: a wake that costs
/// less than one period of the ruler is still visible in the sum.
uint32_t stop_burst(SleepDepth depth, uint8_t times, uint32_t counts, bool& ok) {
    uint32_t total = 0;
    ok = true;
    for (uint8_t i = 0; i < times; ++i) {
        const StopRun r = one_stop(depth, counts);
        ok = ok && r.ok;
        total += r.overshoot;
    }
    return total;
}

void td_stop() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    // The alarm's own vector is what ends a Stop, and in this letter it
    // records rather than restores.
    timed_round = false;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);

    // FIRST, THE SAME ALARM TAKEN AWAKE. Everything below is measured
    // from the count the alarm names, and the block's own lag to that
    // count is not the wake's: one alarm served with the core running
    // is what separates them, on the same ruler.
    alarm_hits = 0;
    (void)Rtc::synchronize();
    const RtcNow before = rtc_now();
    const uint32_t awake_at = before.count + 4u;
    (void)Rtc::alarm(awake_at);
    // Judged below: an alarm that never came leaves no lag to measure
    // and fails the bound.
    (void)us_until([] { return alarm_hits != 0u; }, 20'000u);
    const RtcNow after = rtc_now();
    const uint32_t awake_lag = brio::since_clamped(after.count, awake_at) * tr_div + after.phase;
    print(serial, "  an alarm served AWAKE arrives ", fine_us(awake_lag),
          " us past the count it names - ", awake_lag >= tr_div / 2u ? "one count" : "on the count",
          " of the ruler, which is this block's own lag and not a sleep's", crlf);
    bench.verdict("the alarm event is raised on the value written or one count of the ruler "
                  "after it, never before - measured awake, and subtracted from every span "
                  "below so that what is left is the sleep's own",
                  awake_lag < tr_div * 2u);

    console_drain();
    const StopRun main_run = one_stop(SleepDepth::standby, 205);
    const uint8_t sws_at_wake = main_run.sws;
    StkWatch rw;       // across the clock task's re-run: STK's own count
    Plain::disarm();   // the clock task re-run: this is the restore
    const uint32_t restore_cycles = rw.cycles();
    const bool back = Rcc::sysclk_status() == SysClock::sysclk_source;

    const uint32_t wake_cost =
        main_run.overshoot > awake_lag ? main_run.overshoot - awake_lag : 0u;
    print(serial, "  a Stop on the MAIN regulator asked for ", main_run.counts,
          " counts (", fine_ms(main_run.counts * tr_div), " ms): it slept ",
          fine_us(main_run.span), " us in ", main_run.turns,
          " idle() turn(s), overshooting the alarm by ", fine_us(main_run.overshoot),
          " us - of which ", fine_us(wake_cost),
          " us is the wake itself; and the first read owed ", main_run.sync_us,
          " us of RTC synchronization", crlf);
    print(serial, "  at the wake SYSCLK was ", sws_at_wake == 0u ? "the HSI" : "NOT the HSI",
          " and the kernel's tick had advanced by ", main_run.ticks,
          "; the tree came back in ", restore_cycles / (brio::hsi_hz / 1'000'000u),
          " us of HSI time", crlf);
    bench.verdict("A STOP IS ENDED BY AN EXTI LINE and by nothing else this program armed: "
                  "the RTC's alarm on line 17 - the path that needs no clock - brought the "
                  "core back, and the span the RTC counted is the one that was asked for",
                  main_run.ok && main_run.span >= main_run.counts * tr_div);
    // Late and never early is judged; HOW late - the wake's own cost,
    // printed above - is not: the time a Stop's wake takes is not among
    // the figures this suite cites, so there is no bound to hold it to.
    bench.verdict("and it lands LATE and never early: the overshoot past the alarm is at "
                  "least the block's own lag measured awake, and what the wake adds is "
                  "printed above",
                  main_run.overshoot >= awake_lag);
    bench.verdict("WHAT COMES BACK IS NOT WHAT WENT IN: the core resumes on the HSI with "
                  "the PLL off, and the site's disarm() is what re-runs the clock task and "
                  "puts the program's own rate back",
                  sws_at_wake == static_cast<uint8_t>(SysclkSource::hsi) && back);
    bench.verdict("the kernel's timebase stood still for the whole of it - the STK counts "
                  "HCLK, which a Stop stops - so the plain site's honest restriction is "
                  "that a program with armed deadlines must not take one",
                  main_run.ticks <= 1u);
    // THE BOUND: RSF returns at the first RTCCLK edge after the clear
    // (6.2.3), at most 1/32768 s = 30.52 us. On top, counted in the
    // release listing at the HSI's 8 MHz: the StkWatch's two reads and
    // arithmetic, the driver's call and one poll turn (some twenty-five
    // instructions and three peripheral loads), and at most one kernel
    // tick handler (nineteen instructions and its entry) - under 80
    // cycles, 10 us. The span is counted in HSI cycles and converted at
    // the nominal 8 MHz, so the HSI's data-sheet tolerance (1.8 % on the
    // CH32V303, the wider of the two) scales it: 40.52 x 1.018 = 41.2,
    // whole microseconds 41. Non-zero: the path alone is over 1 us.
    bench.verdict("and the counter's first read after the wake is synchronized before it "
                  "is believed: the resync costs at most one RTCCLK period, which is what "
                  "6.2.3 asks for and what the site pays unconditionally - 41 us with the "
                  "poll and the HSI's tolerance",
                  main_run.sync_us != 0u && main_run.sync_us <= 41u);

    // THE TWO DEEP RUNGS ARE ONE MODE WITH TWO PRICES, and the only
    // thing this desk can measure of the price is the wake. Sixteen
    // short Stops of each, the tree left on the HSI throughout so that
    // both bursts pay exactly the same for everything but LPDS.
    console_drain();
    bool main_ok = false;
    bool lp_ok = false;
    const uint32_t burst_main = stop_burst(SleepDepth::standby, 16u, 8u, main_ok);
    const uint32_t burst_lp = stop_burst(SleepDepth::deep, 16u, 8u, lp_ok);
    Plain::disarm();
    const uint32_t per_main = fine_us(burst_main * 4u) / 64u;
    const uint32_t per_lp = fine_us(burst_lp * 4u) / 64u;
    const uint32_t extra = burst_lp > burst_main ? fine_us((burst_lp - burst_main) * 4u) / 64u
                                                 : 0u;
    print(serial, "  sixteen Stops of each: the main regulator overshot by ", burst_main,
          " RTCCLK periods in all (", per_main, " us a wake), the low-power one by ",
          burst_lp, " (", per_lp, " us a wake) - ", extra, " us more", crlf);
    bench.verdict("both Stop configurations wake: the ladder's two deep rungs are ONE MODE "
                  "WITH TWO PRICES - the same SLEEPDEEP with PDDS clear, LPDS the only "
                  "difference - and both come back through the same line",
                  main_ok && lp_ok);
    bench.verdict("and what the low-power regulator costs at the wake is the difference "
                  "printed above, measured over sixteen wakes because one is under the "
                  "resolution of the only ruler a stopped core has",
                  burst_lp + 16u >= burst_main);

    const bool clock_back = Rcc::sysclk_status() == SysClock::sysclk_source;
    bench.verdict("the tree is the program's own again after the burst, and the console is "
                  "legible, which is the same fact twice",
                  clock_back && Plain::armed() == SleepDepth::none);
}

// ===========================================================================
// e and f - a Stop under a real kernel, and the vote round
// ===========================================================================
struct Blip {};

/// The stakeholder: a voter, a deadline's owner, and the thing whose
/// first event after a wake ends the round.
struct Probe : Fsm<Probe, SleepVote, PrepareSleep, Resume, Blip> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Blip> deadline{Blip{}};

    static inline uint16_t blips = 0;
    static inline uint16_t wakes = 0;
    static inline uint16_t votes = 0;
    static inline uint16_t asked = 0;
    static inline bool last_ok = false;
    static inline bool refuse = false;
    static inline uint32_t blip_count = 0;    ///< the RTC's count when the event matured
    static inline uint32_t blip_tick = 0;
    static inline SleepDepth last_report = SleepDepth::none;
    static inline SleepDepth last_asked = SleepDepth::none;

    static void clear() {
        blips = wakes = votes = asked = 0;
        last_ok = false;
        refuse = false;
        blip_count = 0;
        blip_tick = 0;
        last_report = SleepDepth::none;
        last_asked = SleepDepth::none;
    }

    static void init() { start(&only); }
    static Status only(const Event& e);
};

using Manager = PowerManager<P, Timed, PowerConfig{}, Probe>;
using Kernel = Tenuto<P, Probe, Manager>;

Probe::Status Probe::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Exit) { return handled(); },
        [](SleepVote v) {
            ++votes;
            last_ok = v.ok;
            return handled();
        },
        [](const PrepareSleep& p) {
            ++asked;
            last_asked = p.depth;
            p.reply.send(SleepVote{!refuse});
            return handled();
        },
        [](Resume w) {
            ++wakes;
            last_report = w.was;
            return handled();
        },
        [](Blip) {
            // THE MODEL'S CONVENTION, and here it is load-bearing: a wake
            // path with nothing to say says it with SleepRequested{none}.
            // Without it the manager never learns the machine came back.
            ++blips;
            blip_tick = Ticker::ticks();
            blip_count = Rtc::count();
            post<Manager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
            return handled();
        });
}

/// The loop a program would really have, run until the deadline matures
/// or the guard expires.
void pump_until_blip(uint32_t guard_ms) {
    const uint32_t start = Rtc::count();
    const uint32_t bound = (guard_ms * tr_hz) / 1000u;
    while (Probe::blips == 0u && rtc_since(start) < bound) {
        TimeEvents<P>::process();
        if (!Kernel::step()) {
            Kernel::idle_if_empty();
        }
    }
    while (Kernel::step()) {
    }
}

/// The deadline of the round letter e disarms before its alarm fires,
/// and the counts the site places for it: 200 x 1024 / 1000 = 204.8,
/// rounded up (counts_for()).
constexpr uint32_t stale_deadline_ms = 200;
static_assert(Timed::counts_for(stale_deadline_ms) == 205u);
/// Where the old alarm's vector would have run by, in counts after the
/// settled count read before the round: the site's own read of the count
/// lies under one count after that one (the arm between them is tens of
/// microseconds, a count 976 us), the event comes on the armed count or
/// the one after it (letter d), and one count more leaves the vector -
/// microseconds long - behind: placed + 1 + 1 + 1.
constexpr uint32_t stale_seen_by = Timed::counts_for(stale_deadline_ms) + 3u;
/// The wait's time-out, which is no verdict of the old alarm's (the wait
/// failing is): the counts above and the three a stale read of the count
/// can lag (rtc_since() only reads late), 211 counts of 976.5625 us =
/// 206 ms, with the two crystals' disagreement (under 0.1 %) and a
/// margin of a fifth over it: 250 ms on the HCLK ruler.
constexpr uint32_t stale_wait_us = 250'000;
static_assert((stale_seen_by + 3u) * 1'000'000u / tr_hz < stale_wait_us);

/// THE ALARM A DISARM LEAVES BEHIND (ch32vx03/sleep.hpp, "The alarm's
/// line"): a round that placed an alarm and was disarmed before it fired -
/// what the manager's first event after a foreign wake does - then a Stop
/// armed with NOTHING waiting. The alarm register still holds the old
/// value, and the counter still reaches it; with the line left open its
/// vector would run the site's four acts on a round that placed no alarm:
/// the baseline consumed and the Stop put back to a Sleep, the next Stop
/// demoted for no deadline. Staged AWAKE, the Stop armed and never
/// entered, so the letter needs no way back of its own: a vector that does
/// not run here wakes nothing in a real Stop either, and one that ran
/// would have ended it.
void te_stale_alarm() {
    const uint32_t hits0 = alarm_hits;
    const uint32_t c_ref = settled_count();
    Probe::deadline.arm(stale_deadline_ms);
    const bool first = Timed::arm(SleepDepth::deep) && Timed::alarm_armed();
    const uint32_t placed = Timed::last_counts();
    Timed::disarm();
    Probe::deadline.disarm();
    const bool nothing_waiting = !TimeEvents<P>::ticks_to_next().has_value();
    const bool second = Timed::arm(SleepDepth::deep) && !Timed::alarm_armed();
    const bool closed = !Exti::interrupt(Rtc::wake_line) && !Exti::event(Rtc::wake_line);
    const uint32_t waited = us_until([c_ref] { return rtc_since(c_ref) >= stale_seen_by; }, stale_wait_us);
    const uint32_t hits = alarm_hits - hits0;
    const SleepDepth still = Timed::armed();
    const bool stop = Pwr::mode() == PwrMode::stop;
    // The witnesses of the match itself: ALRF up (the counter did reach
    // the old value) and no flag on the closed line.
    const bool matched = Rtc::alarmed();
    const bool line_flag = Exti::pending(Rtc::wake_line);
    Timed::disarm();
    print(serial, "  the alarm a disarm leaves behind: ", placed, " counts placed and disarmed, a Stop armed with ",
          nothing_waiting ? "nothing" : "SOMETHING", " waiting, its line ", closed ? "closed" : "OPEN", "; ",
          waited, " us waited past the old count, the vector ran ", hits, " time(s), the site armed at depth ",
          static_cast<uint32_t>(still), "; ALRF ", matched ? "up" : "DOWN", ", the line's flag ",
          line_flag ? "UP" : "down", crlf);
    // A tick may pass between the time event's arm and the site's: the
    // deadline the site reads is 200 or 199 ticks, 205 or 204 counts.
    bench.verdict("the round placed its alarm and the next one, with no time event left, placed none",
                  first && placed >= Timed::counts_for(stale_deadline_ms - 1u) &&
                      placed <= Timed::counts_for(stale_deadline_ms) && nothing_waiting && second);
    bench.verdict("THE ALARM A DISARM LEAVES BEHIND IS TAKEN DOWN: past the count it was placed for, its "
                  "vector never ran, and the Stop armed after it is still a Stop - SLEEPDEEP read back - "
                  "where a line left open would have run the four acts and put it back to a Sleep",
                  waited != 0u && hits == 0u && still == SleepDepth::deep && stop);
    bench.verdict("and the old alarm DID match while the line was closed - ALRF up - and the closed line "
                  "raised no flag of its own (a line enabled nowhere raises none, measured here for the "
                  "alarm's line)",
                  matched && !line_flag);
    bench.verdict("and between rounds the line is closed, its interrupt and its event both - the site "
                  "opens it for an alarm of its own and for nothing else",
                  closed);
}

void te_kernel() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    timed_round = true;
    Pfic::enable(Irq::rtc_alarm);
    Kernel::init_all();
    Probe::clear();

    print(serial, "  the ruler: ", tr_hz, " RTC ticks a second out of ", rtcclk_hz,
          " Hz, so a 500 ms deadline asks for ", Timed::counts_for(500u),
          " counts and a second of them is worth ", Timed::ticks_for(tr_hz),
          " kernel ticks", crlf);
    bench.verdict("the site's two conversions round the way the kernel's time contract "
                  "allows: the counts for a deadline rounded UP so a wake is late, the "
                  "ticks of a span rounded DOWN so a resync is short",
                  Timed::counts_for(500u) >= 512u && Timed::ticks_for(1024u) <= 1000u);

    te_stale_alarm();

    // The 500 ms round below is also the proof that a placement opens the
    // line a take-down closed: one that did not would leave the loop in a
    // Stop nothing ends, and the bench's hang report would be the verdict.
    Probe::clear();
    console_drain();
    const uint32_t c0 = Rtc::count();
    const uint32_t k0 = Ticker::ticks();
    Probe::deadline.arm(500u);
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip(3000u);
    Probe::deadline.disarm();

    const uint32_t wall_ms = (brio::since_clamped(Probe::blip_count, c0) * 1000u) / tr_hz;
    const uint32_t kernel_ms = Probe::blip_tick - k0;
    const uint32_t advance = Timed::last_advance();
    const uint32_t placed = Timed::last_counts();
    print(serial, "  the round: ", Probe::votes, " vote(s), ", Probe::wakes,
          " Resume(s) at depth ", static_cast<uint32_t>(Probe::last_report),
          "; the alarm was placed ", placed, " counts out and the resync handed the "
          "ticker ", advance, " tick(s)", crlf);
    print(serial, "  a 500 ms event matured after ", wall_ms, " ms of WALL and ",
          kernel_ms, " ms of kernel tick", crlf);
    bench.verdict("the vote round ran under a real kernel, the site was armed at the depth "
                  "the target really took, and the loop's own idle path is what stopped "
                  "the machine",
                  Probe::votes >= 1u && Probe::asked >= 1u && Probe::blips == 1u);
    // NEVER EARLY is the kernel's time contract and is judged; how late
    // is printed above and not judged: it holds the Stop's wake and the
    // clock task's re-run (the crystal's start, the PLL's lock), and no
    // figure for either is written where this suite can cite it. The
    // pump's own guard, three seconds, is what bounds it.
    bench.verdict("THE DEADLINE WAS MET ON THE CLOCK: the RTC's alarm was placed where the "
                  "kernel's nearest deadline was and its counter was read as the witness, "
                  "so the event matured no earlier than 500 ms of wall time",
                  wall_ms >= 500u);
    bench.verdict("and it was met in KERNEL time too, late and never early - the resync "
                  "advanced the tick by the frozen span, less what the counter itself "
                  "served",
                  kernel_ms >= 500u && advance != 0u);
    bench.verdict("the first event after the wake ended the round: nothing polled, the "
                  "manager disarmed on its own and the clock is the program's again",
                  Probe::wakes >= 1u && Timed::armed() == SleepDepth::none &&
                      Rcc::sysclk_status() == SysClock::sysclk_source);
    timed_round = false;
}

/// A channel of the second DMA controller, counted and refused like the
/// first's - a template so that a part with one controller never names
/// the other.
template <uint8_t controller>
void second_controller_refused() {
    using Copier2 = DmaChannel<controller, 1>;
    static_assert(dma_claim<DmaSlotId<controller, 1>, DmaCopyOwner<controller, 1>>);
    Dma<controller>::open();
    Copier2::stop();
    const uint8_t quiet = P::bus_masters_active();
    const bool loaded2 = Copier2::load(long_copy());
    const uint8_t counted = P::bus_masters_active();
    const bool refused2 = !Timed::arm(SleepDepth::deep) && !Timed::arm(SleepDepth::standby) &&
                          !Timed::arm(SleepDepth::light);
    // The channel is stopped either way; its completion is not the verdict.
    (void)us_until([] { return (Copier2::flags() & DmaFlag::complete) != 0u; }, 200'000u);
    Copier2::stop();
    const uint8_t released = P::bus_masters_active();
    print(serial, "  DMA2's first channel: the count ", quiet, " -> ", counted, " -> ",
          released, ", every rung refused while it ran", crlf);
    bench.verdict("AND A CHANNEL OF THE SECOND CONTROLLER counts and is refused the same "
                  "way: DMA2's first channel raised the count to one, the site refused "
                  "every rung over it, and stop() gave the count back",
                  quiet == 0u && loaded2 && counted == 1u && refused2 && released == 0u);
}

void tf_votes() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    timed_round = false;
    Kernel::init_all();
    Probe::clear();

    // One not-ok ends the round.
    Probe::refuse = true;
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && Kernel::step(); ++i) {
    }
    bench.verdict("ONE not-ok ends the round: the site is not armed and the requester is "
                  "told, which is the whole of the model's unanimity rule",
                  Probe::asked == 1u && Probe::votes == 1u && !Probe::last_ok &&
                      Timed::armed() == SleepDepth::none);

    // A standing lock clamps the depth the voters are asked for.
    Probe::clear();
    {
        PowerLock lock = Manager::restrict(SleepDepth::light);
        post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        for (uint8_t i = 0; i < 8u && Kernel::step(); ++i) {
        }
        bench.verdict("a standing lock clamps a deep request to the rung it names - a "
                      "restriction taken from an interrupt, where a vote could not be - and "
                      "that rung, the shallow one, is armed with no vote",
                      Probe::asked == 0u && Probe::last_ok &&
                          Timed::armed() == SleepDepth::none);
    }
    bench.verdict("and the ceiling is back the moment the lock dies",
                  Manager::ceiling() == SleepDepth::deep);

    // The deadline guard, before anyone is asked.
    Probe::clear();
    Kernel::init_all();
    Probe::deadline.arm(1u);
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && Kernel::step(); ++i) {
    }
    const bool guarded = Probe::asked == 0u && !Probe::last_ok;
    Probe::deadline.disarm();
    bench.verdict("a deadline nearer than the manager's floor refuses a deep round BEFORE "
                  "a voter is asked - the guard is the kernel's own ticks_to_next and not "
                  "a target's business",
                  guarded);

    // A round with every vote yes arms the Stop.
    Probe::clear();
    Kernel::init_all();
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && Kernel::step(); ++i) {
    }
    const SleepDepth armed_at = Manager::armed_depth();
    const bool sleepdeep = Pwr::mode() == PwrMode::stop;
    bench.verdict("with every vote yes the site arms, and what it armed is a Stop: "
                  "SLEEPDEEP set with PDDS clear, read back off the silicon",
                  Probe::last_ok && armed_at == SleepDepth::deep && sleepdeep);

    // And the refusal no vote can express: a bus master at work.
    Dma<1>::open();
    source_cell = 0x5A;
    const bool loaded = Copier::load(long_copy());
    const bool refused_by_silicon = !Timed::arm(SleepDepth::deep);
    const bool none_takes = Timed::arm(SleepDepth::none);
    Probe::clear();
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && Kernel::step(); ++i) {
    }
    const bool round_lost = !Probe::last_ok && Timed::armed() == SleepDepth::none;
    // The channel is stopped either way; its completion is not the verdict.
    (void)us_until([] { return (Copier::flags() & DmaFlag::complete) != 0u; }, 200'000u);
    Copier::stop();
    bench.verdict("AND THE ONE REFUSAL THAT IS THE SILICON'S: with a channel enabled the "
                  "site says no to every rung, so the round is lost with no voter having "
                  "to know that a sleep here would starve the transfer",
                  loaded && refused_by_silicon && round_lost);
    bench.verdict("while `none` always takes, because disarming must never be refused - "
                  "the manager disarms on the first event after a wake, and a transfer "
                  "started meanwhile must not leave a deep mode standing",
                  none_takes);

    // THE SECOND CONTROLLER, where the part has one: a channel of DMA2 is
    // counted through the same verb and refused the same way.
    if constexpr (device::dma_controller_count > 1u) {
        second_controller_refused<2>();
    }

    Timed::disarm();
    bench.verdict("the letter leaves the machine shallow again: nothing armed, the clock "
                  "the program's",
                  Timed::armed() == SleepDepth::none &&
                      Rcc::sysclk_status() == SysClock::sysclk_source);
}

// ===========================================================================
// h - a Stop ended from outside, and the wake-up pad
// ===========================================================================
void th_edge() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    timed_round = false;
    // A PULL-DOWN and not a floating input: the pad has a wire on it,
    // and a wire with nothing driving it collects edges of its own -
    // measured, one inside sixteen milliseconds. Held down, "no edge"
    // means what the letter says it means, and a push-pull instrument
    // still wins against forty kilohms.
    KeyPad::input(PinPull::down);
    const bool claimed = KeyInt::claim(PinPull::down);
    (void)KeyInt::configure(ExtiSense::rising);
    (void)KeyInt::clear();
    (void)KeyInt::arm(true);
    Pfic::clear_pending(Irq::exti0);
    Pfic::enable(Irq::exti0);
    exti0_hits = 0;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);

    print(serial, "  PA0 reads ", KeyPad::read() ? 1 : 0,
          " and its line is armed on the rising edge; a Stop with a three-second backstop "
          "starts now - an edge from outside is what this letter is waiting for", crlf);
    console_drain();
    const StopRun r = one_stop(SleepDepth::standby, 3u * tr_hz);
    Plain::disarm();
    const uint32_t edges = exti0_hits;
    const uint32_t alarms = alarm_hits;

    print(serial, "  the Stop lasted ", fine_ms(r.span), " ms and ended with ", edges,
          " pad edge(s) and ", alarms, " alarm(s)", crlf);
    bench.verdict("the line was claimed by this pad and the Stop ended - on the edge or on "
                  "the backstop, and the letter says which",
                  claimed && r.ok);
    if (edges != 0u) {
        // Before the backstop: the alarm cannot end a Stop short of the
        // span it was asked for (letter d's first verdict), so a span under
        // it was ended by something else.
        bench.verdict("A PAD'S EXTI LINE ENDS A STOP, and before the backstop: the "
                      "edge detection is asynchronous and needs no clock, which is what "
                      "makes a pin a wake source with the whole tree stopped",
                      r.span < 3u * tr_hz * tr_div);
    } else {
        bench.skip("no edge arrived: nothing outside this board is driving PA0, so the pad's "
                   "half of this letter is not measured and the backstop is");
        bench.verdict("with no instrument on the pad the RTC's backstop is what ended the "
                      "Stop, no sooner than the three seconds it was asked for",
                      alarms != 0u && r.span >= 3u * tr_hz * tr_div);
    }

    // The WKUP pad: the same pad under EWUP. The line stays armed
    // beside it, so the letter can tell an edge that arrived from one
    // that never came - which is what makes the answer a measurement.
    Pwr::clear_flags();
    const bool armed_pad = Pwr::wakeup_pin(true);
    exti0_hits = 0;
    const uint32_t waited = us_until([] { return Pwr::wakeup_flag(); }, 4'000'000u);
    const bool raised = Pwr::wakeup_flag();
    const uint32_t pad_edges = exti0_hits;
    (void)Pwr::wakeup_pin(false);
    Pwr::clear_flags();
    bench.verdict("EWUP claims PA0 as the wake-up pad and reads back - the pad is forced "
                  "to an input with a pull-down by the hardware, which is a state "
                  "ch32vx03/pin.hpp never wrote",
                  armed_pad && !Pwr::wakeup_pin());
    print(serial, "  with EWUP set and the core AWAKE: ", pad_edges,
          " edge(s) on the pad in four seconds, WUF ", raised ? "SET" : "clear", crlf);
    if (pad_edges != 0u) {
        bench.verdict("AND THE EDGES DO NOT RAISE WUF WITH THE CORE RUNNING: the pad kept "
                      "reaching its EXTI line while EWUP stood, and the flag never moved - "
                      "on this silicon WUF belongs to the STANDBY EXIT alone, which is "
                      "where the letter that enters one reads it",
                      !raised && waited == 0u);
    } else {
        bench.skip("no edge arrived on the pad either: the wake-up pad's half is not measured "
                   "(what an instrument driving PA0 would add is in the document)");
        bench.verdict("with nothing driving the pad WUF stays clear, which is all that can "
                      "be said without an edge",
                      !raised);
    }
    (void)KeyInt::arm(false);
    Pfic::disable(Irq::exti0);
    KeyInt::release();
    (void)Rtc::arm_wake(true);
}

// ===========================================================================
// w - Standby, by name: the board comes back through a reset
// ===========================================================================
inline constexpr uint32_t standby_pattern = 0xC0FFEE5Au;

void tw_enter(uint8_t leg) {
    token.magic = token_magic;
    token.letter = 'w';
    token.leg = leg;
    token.returned = 0;
    token.turns = 0;
    token.pattern = standby_pattern;
    token.rtc_at_wake = 0;
    Reset::clear_flags();
    Pwr::clear_flags();
    Pwr::retain_ram(true);
    // Three ways of asking one question. The alarm is a DOCUMENTED
    // Standby exit and the first leg takes it as an interrupt; the
    // second arms the same line as an EVENT ALONE, which is what table
    // 2-1's note is about; the third leaves the alarm as a backstop and
    // arms A PAD'S line as an event - an exit the chapter does not list
    // at all.
    (void)Rtc::arm_wake(leg != 2u);
    (void)Rtc::arm_wake_event(true);
    Pfic::clear_pending(Irq::rtc_alarm);
    Pfic::disable(Irq::rtc_alarm);
    if (leg == 3u) {
        KeyPad::input(PinPull::down);
        (void)KeyInt::claim(PinPull::down);
        (void)KeyInt::configure(ExtiSense::rising);
        (void)KeyInt::clear();
        (void)KeyInt::arm(true);     // the flag, so a return can be told from a backstop
        (void)KeyInt::event(true);   // and the event the note is about
        Pfic::clear_pending(Irq::exti0);
        Pfic::disable(Irq::exti0);
    }
    (void)place_alarm(2u * tr_hz);
    token.rtc_at_arm = Rtc::count();
    print(serial, "  leg ", leg, ": the alarm two seconds out as ",
          leg == 1u ? "an interrupt" : (leg == 2u ? "an EVENT alone"
                                                  : "the backstop, with PA0's line as an EVENT"),
          ", the first RAM bank's retention bit set, entering Standby...", crlf);
    bench.deliberate_leg("a Standby whose wake may be a boot");
    console_drain();
    // THE TICK WOULD END IT BEFORE IT BEGAN, and here the platform's
    // idle path is not the one stopping the core: this is the
    // deliberate one-shot, so the caller is what pauses the timebase
    // and takes its pending bit down. A latched event from before does
    // the same, which is why the instruction is taken again until the
    // alarm this letter armed has really fired.
    Ticker::pause();
    Pfic::clear_pending(Irq::systick);
    uint8_t turns = 0;
    while (!Rtc::alarmed() && !(leg == 3u && KeyInt::pending()) && turns < 6u) {
        Plain::enter_standby();
        ++turns;
    }
    // Still here: the note's second exit, and the tree is the HSI's now.
    (void)Plain::resume_clock();
    Ticker::resume();
    token.returned = 1;
    token.turns = turns;
    // After a wake the bus reads stale values until an RTCCLK edge
    // (ch32vx03/rtc.hpp): synchronized first, or the count is the one
    // from before the Standby.
    (void)Rtc::synchronize();
    token.rtc_at_wake = Rtc::count();
}

void tw_judge(uint8_t leg, bool returned, uint32_t flags, uint32_t csr) {
    const uint32_t at_wake = returned ? token.rtc_at_wake : Rtc::count();
    const uint32_t ms = ((at_wake - token.rtc_at_arm) * 1000u) / tr_hz;
    print(serial, "  leg ", leg, ": the machine ", returned ? "RETURNED from" : "came back "
          "through a RESET after", " Standby, ", ms, " ms after the alarm was placed", crlf);
    print(serial, "  PWR_CSR=", hex(csr), " (SBF=", (csr & pwr_sbf) != 0u ? 1 : 0, " WUF=",
          (csr & pwr_wuf) != 0u ? 1 : 0, "), reset flags=", hex(flags), " (LPWRRSTF=",
          (flags & ResetFlag::low_power) != 0u ? 1 : 0, " PORRSTF=",
          (flags & ResetFlag::power) != 0u ? 1 : 0, " PINRSTF=",
          (flags & ResetFlag::pin) != 0u ? 1 : 0, ")", crlf);
    if (!returned) {
        // Reaching this branch is the observation: printed, not scored.
        print(serial, "  STANDBY'S EXIT IS A RESET, which is why it is off the ladder: the "
              "program did not resume after the instruction, it came back through the reset "
              "vector", crlf);
        // SBF is how the boot path knows where it came from - PWR_CSR
        // survives a Standby wake where every other bit of the block's
        // registers does not - and this half runs only on it (main()'s
        // gate), so it is printed above and no verdict.
        if (leg == 3u && ms < two_s_alarm_earliest_ms) {
            bench.verdict("A PAD'S LINE ARMED AS AN EVENT ENDS A STANDBY TOO - an exit "
                          "2.3.4 does not list: the machine came back on an edge, before "
                          "the documented backstop, and it came back the same way, through "
                          "the reset. WUF is what tells the two kinds apart, and it stayed "
                          "clear here where the alarm sets it",
                          (csr & pwr_wuf) == 0u);
        } else if (leg == 3u) {
            bench.skip("no edge reached the pad while the machine was stopped: the question "
                       "this leg asks is not measured, the documented backstop is");
            bench.verdict("the documented alarm ended the Standby, no sooner than the two "
                          "seconds it was placed (the branch), and raised WUF, with nothing "
                          "outside the board driving the pad",
                          (csr & pwr_wuf) != 0u);
        } else {
            bench.verdict("the RTC's alarm is a documented Standby exit and it arrived no "
                          "sooner than the two seconds it was placed - the backup domain "
                          "counts through a mode in which nothing else does - AND IT RAISES "
                          "WUF, which the same alarm served awake does not: the flag is the "
                          "wake's",
                          ms >= two_s_alarm_earliest_ms && (csr & pwr_wuf) != 0u);
        }
        bench.verdict("the SRAM the retention bit covers came through it: the token this "
                      "letter left in .noinit is the pattern it wrote",
                      token.pattern == standby_pattern);
        // The two flags are write-one-to-clear, and CWUF's own note says
        // the first of them falls two system clocks after the store -
        // which is measurable here and nowhere else, this being the one
        // place the flag really stands.
        brio::Stopwatch<Ruler> cw;
        cw.start();
        Pwr::clear_flags();
        const bool polls = brio::wait_until<Ruler>([] { return !Pwr::wakeup_flag(); }, 1000u);
        const uint32_t cycles = cw.elapsed();
        print(serial, "  the two clears put both flags down in ", cycles, " HCLK cycles",
              crlf);
        bench.verdict("and the two write-one clears put them down: the flags read clear "
                      "again within the handful of cycles 2.4.1's note on CWUF allows, "
                      "through a store that acknowledges nothing else",
                      polls && !Pwr::wakeup_flag() && !Pwr::standby_flag());
    } else {
        // Reaching this branch is the observation: printed, not scored.
        print(serial, "  TABLE 2-1'S NOTE IS TRUE HERE: a Standby with the wake armed as an "
              "EVENT returned to the instruction after it instead of resetting the part, which "
              "is why the driver's door to Standby is not [[noreturn]]", crlf);
        bench.verdict("and it came back on the HSI like a Stop, with the clock task put "
                      "back by the same verb",
                      Rcc::sysclk_status() == SysClock::sysclk_source);
        bench.verdict("the alarm arrived no sooner than the two seconds it was placed",
                      ms >= two_s_alarm_earliest_ms);
    }
}

/// The legs from `first` to the last. A leg that RESETS does not come
/// back here - the next boot resumes at the one after it - so what this
/// loop judges in place is only a leg that returned.
void tw_run_from(uint8_t first) {
    for (uint8_t leg = first; leg <= 3u; ++leg) {
        bank_tally();
        tw_enter(leg);
        tw_judge(leg, true, Reset::flags(), Pwr::csr());
    }
    bench.end_letter();
    token.letter = '\0';
}

void tw_standby() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    bench.reset_tally();
    tw_run_from(1);
}

void tw_resume() {
    const uint8_t leg = token.leg;
    tw_judge(leg, token.returned != 0u, boot_flags, boot_csr);
    if (leg < 3u) {
        tw_run_from(static_cast<uint8_t>(leg + 1u));
        return;
    }
    bench.end_letter();
    token.letter = '\0';
}

// ===========================================================================
// p - Standby ended by the board's KEY, by name: a press by hand
// ===========================================================================
/// THE BACKSTOP is the RTC alarm twenty seconds out: a person's reach for
/// the KEY, and a wake that comes without one. A wake seen before the
/// backstop's EARLIEST is the key's; that earliest is the derivation of
/// two_s_alarm_earliest_ms with ten times the counts: 20 x 1024 - 1 whole
/// counts at least, read synchronized, (20479 x 1000) / 1024 = 19999 ms.
/// A press in the last millisecond of the window cannot be told from the
/// alarm (both raise WUF, RM 2.4.2): such a run reads as the backstop's,
/// a skip and never a false pass.
inline constexpr uint32_t key_backstop_s = 20u;
inline constexpr uint32_t key_backstop_earliest_ms =
    ((key_backstop_s * tr_hz - 1u) * 1000u) / tr_hz;
static_assert(key_backstop_earliest_ms == 19'999u);

void tp_key_standby() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    bench.reset_tally();
    // The pad must be low before EWUP is set: the wake is its RISING edge
    // (2.4.2), and a key held now would rise before the Standby began.
    KeyPad::input(PinPull::down);
    brio::spin_us<Ruler>(100u);   // the pull settles: tens of kOhm into tens of pF is microseconds
    if (KeyPad::read()) {
        bench.verdict("PA0 reads low under its pull-down before the Standby (the KEY is not held)", false);
        return;
    }
    token.magic = token_magic;
    token.letter = 'p';
    token.leg = 1;
    token.returned = 0;
    token.pattern = standby_pattern;
    Reset::clear_flags();
    Pwr::retain_ram(true);
    const bool ewup = Pwr::wakeup_pin(true);
    // AFTER EWUP: setting it may itself raise WUF (a pad seen high as it is
    // claimed), and a flag standing from that would read as the KEY's.
    Pwr::clear_flags();
    bench.verdict("EWUP reads back set: PA0 is the wake-up pad, its pull-down the hardware's", ewup);
    (void)Rtc::arm_wake(true);
    (void)Rtc::arm_wake_event(true);
    Pfic::clear_pending(Irq::rtc_alarm);
    Pfic::disable(Irq::rtc_alarm);
    const uint32_t at = place_alarm(key_backstop_s * tr_hz);
    if (!ewup || at == 0u) {
        (void)Pwr::wakeup_pin(false);
        token.letter = '\0';
        bench.verdict("the backstop alarm was placed before the Standby", at != 0u);
        return;
    }
    token.rtc_at_arm = Rtc::count();
    print(serial, "  entering Standby: PRESS THE BOARD'S KEY (PA0) within ", key_backstop_s,
          " s; the RTC alarm ends it at ", key_backstop_s, " s otherwise", crlf);
    bank_tally();
    bench.deliberate_leg("a Standby ended by the KEY, or by the backstop alarm");
    console_drain();
    Ticker::pause();
    Pfic::clear_pending(Irq::systick);
    uint8_t turns = 0;
    while (!Rtc::alarmed() && turns < 6u) {
        Plain::enter_standby();
        ++turns;
    }
    // Still here: the Standby returned, which no exit of this letter's should do.
    (void)Plain::resume_clock();
    Ticker::resume();
    (void)Pwr::wakeup_pin(false);
    token.letter = '\0';
    print(serial, "  the machine RETURNED from Standby instead of resetting", crlf);
    bench.verdict("a Standby ended by the wake-up pad or the alarm comes back through a reset", false);
}

void tp_resume() {
    const uint32_t ms = ((Rtc::count() - token.rtc_at_arm) * 1000u) / tr_hz;
    const bool ewup_kept = (boot_csr & pwr_ewup) != 0u;
    print(serial, "  back through a reset ", ms, " ms after the Standby began; PWR_CSR at the boot ",
          hex(boot_csr), " (SBF=", (boot_csr & pwr_sbf) != 0u ? 1 : 0, " WUF=",
          (boot_csr & pwr_wuf) != 0u ? 1 : 0, " EWUP=", ewup_kept ? 1 : 0, "), reset flags ",
          hex(boot_flags), crlf);
    // SBF is main()'s gate for this half, printed above and no verdict.
    if (ms < key_backstop_earliest_ms) {
        bench.verdict("THE KEY ENDED THE STANDBY: the machine came back through a reset before the backstop "
                      "could, and WUF stands - 2.4.2's flag for a wake on the WKUP pad",
                      (boot_csr & pwr_wuf) != 0u);
    } else {
        bench.skip("no press within the window: the backstop alarm ended the Standby, and the KEY's exit is "
                   "not measured by this run");
    }
    bench.verdict("the SRAM the retention bit covers came through it: the token is the pattern it wrote",
                  token.pattern == standby_pattern);
    // 2.4.2: PWR_CSR "remains unchanged after woken up from Standby", so
    // EWUP is still standing here and the pad is still the hardware's:
    // given back, so the next letter finds PA0 the port's.
    const bool released = Pwr::wakeup_pin(false);
    print(serial, "  EWUP ", ewup_kept ? "outlived" : "did NOT outlive", " the reset (printed, not judged)",
          crlf);
    bench.verdict("EWUP cleared: PA0 is the port's pin again", released && !Pwr::wakeup_pin());
    Pwr::clear_flags();
    bench.end_letter();
    token.letter = '\0';
}

// ===========================================================================
// g - the independent watchdog across a Stop, by name
// ===========================================================================
void tg_iwdg() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    bench.reset_tally();
    token.magic = token_magic;
    token.letter = 'g';
    token.leg = 1;
    token.returned = 0;
    bank_tally();
    Reset::clear_flags();
    timed_round = false;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);
    (void)place_alarm(2u * tr_hz);
    token.rtc_at_arm = Rtc::count();
    token.rtc_at_wake = 0;
    print(serial, "  the independent watchdog armed for about 200 ms of its own LSI, and "
          "a Stop asked for two seconds: whichever arrives first is the answer", crlf);
    bench.deliberate_leg("the watchdog's reset");
    console_drain();
    alarm_hits = 0;
    (void)Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div32, .reload = 249});
    Iwdg::refresh();
    (void)Plain::arm(SleepDepth::standby);
    // The same loop every Stop in this suite takes: a latched event
    // ends the first instruction, and what is being waited for is the
    // alarm's own handler.
    uint8_t turns = 0;
    while (alarm_hits == 0u && turns < 6u) {
        {
            P::CriticalSection cs;
            P::idle();
        }
        ++turns;
    }
    token.turns = turns;
    // The Stop ended. Nothing refreshes the watchdog from here, so the
    // reset is a moment away - awake, which is the other answer. The
    // counter is synchronized first: after a Stop the reads are stale
    // until an RTCCLK edge has passed (ch32vx03/rtc.hpp), and both reads
    // below would be the count from before the Stop. The wait needs no
    // bound of its own: the watchdog ends it.
    token.returned = 1;
    (void)Rtc::synchronize();
    token.rtc_at_wake = Rtc::count();
    const uint32_t start = Rtc::count();
    while (rtc_since(start) < 2u * tr_hz) {
    }
    Reset::software();
}

void tg_resume() {
    const uint32_t to_wake = ((token.rtc_at_wake - token.rtc_at_arm) * 1000u) / tr_hz;
    const uint32_t to_reset = ((Rtc::count() - token.rtc_at_arm) * 1000u) / tr_hz;
    print(serial, crlf, "-> back after the watchdog letter: the Stop ",
          token.returned != 0u ? "RAN ITS FULL LENGTH" : "was cut short", crlf);
    print(serial, "  the alarm was placed at 2000 ms; the reset arrived ", to_reset,
          " ms after it");
    if (token.returned != 0u) {
        print(serial, ", the Stop having ended at ", to_wake, " ms", crlf);
    } else {
        print(serial, crlf);
    }
    print(serial, "  reset flags=", hex(boot_flags), " (IWDGRSTF=",
          (boot_flags & ResetFlag::independent_watchdog) != 0u ? 1 : 0, " SFTRSTF=",
          (boot_flags & ResetFlag::software) != 0u ? 1 : 0, ")", crlf);
    bench.verdict("the independent watchdog reset the board, and IWDGRSTF says so at the "
                  "next boot - which is the only observable this counter has, there being "
                  "no way to read it",
                  (boot_flags & ResetFlag::independent_watchdog) != 0u);
    if (token.returned == 0u) {
        // Reaching this branch is the observation: printed, not scored.
        // to_reset is read at the next boot and holds the boot itself,
        // which no written figure bounds.
        print(serial, "  AND IT COUNTED THROUGH THE STOP: the reset arrived while the core was "
              "stopped, before the alarm that would have ended the sleep - the LSI runs in a "
              "Stop and this watchdog rides it, so a program that sleeps longer than its "
              "time-out is reset in its sleep", crlf);
    } else {
        bench.verdict("BUT NOT THROUGH THE STOP: the sleep ran its full two seconds and "
                      "the reset came only once the core was awake again, so this "
                      "watchdog does not count while the core is stopped",
                      to_wake >= two_s_alarm_earliest_ms);
    }
    bench.end_letter();
    token.letter = '\0';
}

// ===========================================================================
// l - the timed site on the LSI (by name: it resets the backup domain twice)
// ===========================================================================
/// The site's arithmetic over the LSI: the stated rate is the datasheet's
/// upper bound (device::lsi_max_hz), as the site's rule asks (directional:
/// never below the true rate), at the default tick. RTCSEL is one-way, so
/// reaching the LSI from the suite's crystal resets the backup domain, and
/// the way back does it again (TimedLseBack): both wipe the backup
/// registers - letters r and x keep their tokens there, so this letter is
/// never run inside theirs.
using TimedLsi = Ch32vx03TimedSleepSite<P, SysClock,
                                        TimedSleepConfig{.rtcclk_hz = device::lsi_max_hz, .tick_hz = 1024,
                                                         .source = RtcClockSource::lsi, .wipe_domain = true}>;
using TimedLseBack = Ch32vx03TimedSleepSite<P, SysClock, TimedSleepConfig{.wipe_domain = true}>;
static_assert(TimedLseBack::tr_hz == Timed::tr_hz && TimedLseBack::prescaler == Timed::prescaler,
              "the way back programs the domain exactly as the suite's own site did at the boot");

/// The deadline both sources are asked for, in kernel ticks of 1 ms.
constexpr uint32_t lsi_deadline_ms = 500;
/// THE LATEST the LSI's Stop may end: the counts the site places for the
/// deadline at the stated rate (counts_for(): ceil(500 x 1035 / 1000) =
/// 518, the divider 60000 / 1024 = 58 making 1035 Hz), at the true rate of
/// the slowest LSI the datasheet allows (25 kHz / 58 = 431 Hz): 518 / 431
/// s = 1202 ms, plus two counts of that rate for the alarm's landing (on
/// its count or the next, letter d) and the synchronized read at the wake
/// (5 ms), so 1207 ms.
constexpr uint32_t lsi_true_min_tr = device::lsi_min_hz / (TimedLsi::prescaler + 1u);
constexpr uint32_t lsi_latest_ms =
    (TimedLsi::counts_for(lsi_deadline_ms) + 2u) * 1000u / lsi_true_min_tr + 1u;
static_assert(TimedLsi::tr_hz == 1035u && TimedLsi::counts_for(lsi_deadline_ms) == 518u);
static_assert(lsi_true_min_tr == 431u && lsi_latest_ms == 1207u);

/// THE RESCUE OVER A STOP ON THE LSI. Whether the LSI keeps the RTC
/// counting through a Stop is part of the question (the independent
/// watchdog, the LSI's other user, was measured frozen through one:
/// watchdog.md), and in a Stop whose only running clock is the LSI no
/// firmware can bound the wait in time. So two wakes that need no clock
/// are armed beside the alarm: EXTI line 10 on PA10, the console's RX
/// pad, on the falling edge a start bit makes - any key the host sends
/// ends the Stop - and EXTI line 0 on the KEY (PA0, rising). The pad of
/// line 10 is left as the UART configured it: the line reads the pad's
/// input path whatever its mode (RM 10.2.1's figure), so nothing changes
/// for the console. The time bound is the host's: the letter says on the
/// console what to send if nothing follows in a few seconds.
volatile uint32_t rx_hits = 0;

struct LsiStop {
    uint32_t counts;   ///< RTC counts between the synchronized reads at the arm and the wake
    bool alarm;        ///< the alarm ended it
    bool rescued;      ///< a key on the console or the KEY ended it instead
};

void rescue_lines(bool on) {
    if (on) {
        (void)Afio::exti_source(10, 'A');
        (void)Exti::clear(10);
        (void)Exti::sense(10, ExtiSense::falling);
        (void)Exti::interrupt(10, true);
        Pfic::clear_pending(Irq::exti15_10);
        Pfic::enable(Irq::exti15_10);
        (void)KeyInt::claim(PinPull::down);
        (void)KeyInt::configure(ExtiSense::rising);
        (void)KeyInt::clear();
        (void)KeyInt::arm(true);
        Pfic::clear_pending(Irq::exti0);
        Pfic::enable(Irq::exti0);
    } else {
        Pfic::disable(Irq::exti15_10);
        (void)Exti::release(10);
        Pfic::disable(Irq::exti0);
        (void)KeyInt::arm(false);
        KeyInt::release();
    }
}

/// One Stop on whatever drives the RTC now, ended by its alarm `counts`
/// ahead or by the rescue. The clock is put back (the plain site's
/// disarm()).
LsiStop lsi_stop(uint32_t counts) {
    LsiStop r{};
    const uint32_t at = place_alarm(counts);
    if (at == 0u) {
        return r;
    }
    const uint32_t c0 = at - counts;
    alarm_hits = 0;
    exti0_hits = 0;
    rx_hits = 0;
    if (!Plain::arm(SleepDepth::standby)) {
        return r;
    }
    rescue_lines(true);
    for (uint8_t turns = 0; alarm_hits == 0u && exti0_hits == 0u && rx_hits == 0u && turns < 40u; ++turns) {
        P::CriticalSection cs;
        P::idle();   // the Stop; the handler runs as this returns
    }
    rescue_lines(false);
    const bool synced = Rtc::synchronize();
    const uint32_t c1 = settled_count();
    Plain::disarm();   // the clock task re-run
    r.alarm = synced && alarm_hits != 0u;
    r.rescued = exti0_hits != 0u || rx_hits != 0u;
    r.counts = synced ? brio::since_clamped(c1, c0) : 0u;
    return r;
}

void tl_lsi() {
    // A run of this letter cut short (a reset, a reflash) leaves RTCSEL on
    // the LSI, where the suite's own site refuses at every boot: the way
    // back is taken first when the boot found the site down.
    if (!site_ready) {
        site_ready = TimedLseBack::init();
    }
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    timed_round = false;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);

    // THE CRYSTAL FIRST: the same deadline on the suite's own site, whose
    // stated rate is the true one.
    console_drain();
    const LsiStop lse = lsi_stop(Timed::counts_for(lsi_deadline_ms));
    const uint32_t lse_ms = lse.counts * 1000u / Timed::tr_hz;
    print(serial, "  on the crystal: ", Timed::counts_for(lsi_deadline_ms), " counts placed for ", lsi_deadline_ms,
          " ms, the Stop lasted ", lse.counts, " counts = ", lse_ms, " ms", lse.rescued ? " (ENDED BY THE RESCUE)" : "",
          crlf);
    bench.verdict("the crystal's Stop ended on its alarm, no sooner than the deadline (one count of the 1024 Hz "
                  "tick, 976 us, the read's own grain)",
                  lse.alarm && lse.counts >= Timed::counts_for(lsi_deadline_ms));

    // THE LSI: the domain reset and routed to it, the prescaler for the
    // stated bound.
    const bool lsi_up = TimedLsi::init();
    bench.verdict("the site's init() on the LSI: the domain reset and routed, the LSI running, the prescaler written",
                  lsi_up);
    bool back = false;
    if (lsi_up) {
        (void)Rtc::arm_wake(true);
        Pfic::enable(Irq::rtc_alarm);
        // ITS TRUE RATE, awake: the counts over 1000 kernel ticks, which the
        // crystal times exactly; the two settled reads make it +-1 count.
        (void)Rtc::synchronize();
        const uint32_t w0 = settled_count();
        const uint32_t t0 = Ticker::ticks();
        while (Ticker::ticks() - t0 < 1000u) {
        }
        const uint32_t tr_true = brio::since_clamped(settled_count(), w0);
        print(serial, "  on the LSI: the tick counted ", tr_true, " in 1 s against the stated ", TimedLsi::tr_hz,
              " Hz (the oscillator at about ", tr_true * (TimedLsi::prescaler + 1u), " Hz)", crlf);
        bench.verdict("the LSI's true tick is at or under the stated rate, the datasheet's upper bound (+1 count, "
                      "the two reads' grain)",
                      tr_true != 0u && tr_true <= TimedLsi::tr_hz + 1u);

        print(serial, "  a Stop on the LSI for ", lsi_deadline_ms, " ms: should nothing follow within 3 s, send any "
                      "key (or press the KEY) - the Stop's only clock is the one being asked about",
              crlf);
        console_drain();
        const LsiStop lsi = lsi_stop(TimedLsi::counts_for(lsi_deadline_ms));
        const uint32_t lsi_ms = tr_true != 0u ? lsi.counts * 1000u / tr_true : 0u;
        print(serial, "  the same deadline on the LSI: ", TimedLsi::counts_for(lsi_deadline_ms),
              " counts placed, the Stop lasted ", lsi.counts, " counts = ", lsi_ms, " ms on the measured rate (the "
              "crystal's ", lse_ms, " ms)", lsi.alarm ? "" : " - THE ALARM NEVER CAME, the rescue ended it", crlf);
        bench.verdict("the LSI's alarm ended its Stop, not the rescue: the RTC on the LSI counts through a Stop",
                      lsi.alarm);
        // NEVER EARLY: the counts placed are the deadline at the stated
        // rate, which is not below the true one, so they last at least the
        // deadline. What the measurement may take off: the rate's +-1 count
        // over its second (500 ms / 431 counts at the slowest, 1.2 ms) and
        // a span read one count short (2.3 ms at 431 Hz): 4 ms in all.
        bench.verdict("NEVER EARLY: the Stop the site's arithmetic placed for 500 ms lasted at least that on the "
                      "LSI's true rate (less 4 ms, the measurement's grain)",
                      lsi.alarm && lsi_ms + 4u >= lsi_deadline_ms);
        bench.verdict("and late by no more than the stated bound over the datasheet's slowest LSI allows (1207 ms, "
                      "derived beside the constant)",
                      lsi.alarm && lsi_ms <= lsi_latest_ms);
    }

    // THE WAY BACK, whatever happened above: the domain reset again, onto
    // the crystal, the suite's own prescaler; the site is up only if it took.
    back = TimedLseBack::init();
    (void)Rtc::arm_wake(true);
    site_ready = back;
    bench.verdict("the domain back on the crystal at the suite's 1024 Hz tick", back);
}

// ===========================================================================
// k - a Stop at every rate of a DynamicClock, the rate in force put back
// ===========================================================================
/// The suite's own tree first - so the pack starts where main() left the
/// machine - then the top rate, a lower PLL rate and the bare HSI, every
/// PLL rate on the crystal. The console and the tick are its users, so a
/// switch commits both and the letter speaks at every rate.
using Dyn = DynamicClock<Rates<Clock<ClockSource::pll, 96'000'000, xtal_hz>,
                               Clock<ClockSource::pll, 144'000'000, xtal_hz>,
                               Clock<ClockSource::pll, 48'000'000, xtal_hz>,
                               Clock<ClockSource::internal, 8'000'000>>,
                         Ticker, Serial>;
using DynRounds = brio::RateRound<brio::Managed<brio::Ch32vx03Platform<>, Dyn>>;   // its one switch: a clock round
using DynSite = Ch32vx03SleepSite<Dyn>;

/// HCLK as the core's own counter sees it against ten counts of the RTC:
/// what the tree really runs at, not what the driver believes.
uint32_t hclk_by_rtc() {
    (void)Rtc::synchronize();
    // Every wait below is bounded on the kernel tick, a millisecond at
    // every rate of the pack, and a time-out answers zero - a rate the
    // verdict refuses.
    // THE START IS AN EDGE OF THE COUNT, found as the first read above
    // every read before it - twice, because the first sample may itself
    // be one of the stale copies count() can return (up to three counts
    // low, ch32vx03/rtc.hpp), and then its first "edge" is no edge. A
    // stale read is never ABOVE the count, so the running maximum only
    // moves at a real edge once one fresh read has been seen.
    uint32_t hi = Rtc::count();
    for (uint8_t edges = 0; edges < 2u; ++edges) {
        const uint32_t from = hi;
        // A count is under a millisecond; five ticks is past every doubt.
        const bool moved = brio::wait_ticks<P>([&] {
            const uint32_t r = Rtc::count();
            if (static_cast<int32_t>(r - hi) > 0) {
                hi = r;
            }
            return hi != from;
        }, 5u);
        if (!moved) {
            return 0;
        }
    }
    // Cycles of the rate standing, on the ruler: the ticker was committed
    // with the clock, and nothing here converts with the ruler's rate.
    brio::Stopwatch<Ruler> w;
    w.start();
    // AND THE END IS THE FIRST READ TEN COUNTS ON, never an unsigned
    // difference across a stale read: that one is four billion, and it
    // would end this window after one count of the ten - a 96 MHz tree
    // read as 9.6 MHz. Ten counts are 9.77 ms; fifty ticks bound it.
    if (!brio::wait_ticks<P>([&] { return rtc_since(hi) >= 10u; }, 50u)) {
        return 0;
    }
    const uint64_t cycles = w.elapsed();
    return static_cast<uint32_t>((cycles * tr_hz) / 10u);
}

void tk_dynamic() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    timed_round = false;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);
    bool all_back = true;
    bool all_near = true;
    for (uint8_t i = 0; i < Dyn::rate_count; ++i) {
        const bool switched = brio::drained_switch<Ruler, Serial>([&] { return DynRounds::set_index(i); }) == RateChange::done;
        // The drain on the kernel tick: the ruler's rate is the boot
        // rate's, and this one is the pack's rate i. A wedged console
        // shows as missing lines.
        (void)brio::wait_ticks<P>([] { return Serial::tx_idle(); }, 200u);
        alarm_hits = 0;
        alarm_sws = 0xFF;
        Rtc::clear(rtc_alrf);
        (void)Exti::clear(Rtc::wake_line);
        Pfic::clear_pending(Irq::rtc_alarm);
        (void)Rtc::synchronize();
        (void)Rtc::alarm(Rtc::count() + 20u);
        (void)DynSite::arm(SleepDepth::standby);
        uint8_t turns = 0;
        while (alarm_hits == 0u && turns < 40u) {
            {
                P::CriticalSection cs;
                P::idle();
            }
            ++turns;
        }
        const uint8_t sws_at_wake = alarm_sws;
        DynSite::disarm();   // the DynamicClock's own restore(), for the rate in force
        const bool back = Rcc::sysclk_status() == Dyn::rate_source(i);
        const uint32_t measured = hclk_by_rtc();
        const uint32_t asked = Dyn::rate_hz(i);
        const uint32_t off = measured > asked ? measured - asked : asked - measured;
        // THE BOUND. The ruler's own error is one poll turn at each end of
        // a 9.77 ms window - a few parts per million. What remains is the
        // two clocks: a crystal rung is the board's HSE against its LSE,
        // two crystals some 150 ppm apart on these boards, and one per
        // cent is generous against that; the HSI rung is the HSI's own
        // accuracy after calibration at 0..70 C (CH32V203 table 4-13: -1.0
        // to +1.6 %, CH32V303 table 4-14: -1.8 to +1.8 %), the wider of
        // the two.
        const bool hsi_rung = Dyn::rate_source(i) == SysclkSource::hsi;
        const bool near = off <= (hsi_rung ? (asked / 1000u) * 18u : asked / 100u);
        all_back = all_back && switched && alarm_hits != 0u &&
                   sws_at_wake == static_cast<uint8_t>(SysclkSource::hsi) && back;
        all_near = all_near && near;
        print(serial, "  rate ", i, " (", asked / 1'000'000u, " MHz): the Stop ended by the "
              "alarm after ", turns, " idle() turn(s) on ",
              sws_at_wake == 0u ? "the HSI" : "NOT the HSI", ", restore() put back ",
              back ? "its root" : "ANOTHER root", ", and the core's counter measures ",
              measured / 1000u, " kHz against the RTC", crlf);
    }
    (void)brio::drained_switch<Ruler, Serial>([&] { return DynRounds::set_index(0); });
    bench.verdict("a Stop at every rate of the DynamicClock comes back on the HSI and the "
                  "site's disarm() - the clock's own restore() - puts back the root of the "
                  "rate IN FORCE and not the boot one",
                  all_back);
    bench.verdict("and the core then runs at that rate: the core's counter against the RTC "
                  "within one per cent at every crystal rung, and within the HSI's own 1.8 "
                  "per cent on the bare HSI",
                  all_near);
    bench.verdict("and the program's own rate is in force again, the console legible",
                  Dyn::rate_index() == 0u && Rcc::sysclk_status() == SysClock::sysclk_source);
}

// ===========================================================================
// i - the floating-point unit across a Stop (the parts with one)
// ===========================================================================
/// Every f-register and fcsr loaded, a Stop entered and left by the RTC's
/// alarm, and all of them stored again - in ONE asm block, because a call
/// between the load and the store would be free to clobber the
/// caller-saved half by the ABI, and the question is the silicon's.
struct FpState {
    uint32_t f[32];
    uint32_t fcsr;
    uint32_t mstatus;
    uint32_t turns_left;   ///< of the forty wfi the block allows itself
};

/// The wfi is TAKEN AGAIN until the alarm's EXTI flag stands - the first
/// one may consume a stale latched event and not sleep at all, the
/// platform's idle idiom - with a bound of forty, and all of it inside
/// the asm so no instruction the compiler emits runs between the load
/// and the store.
template <bool with_fpu>
[[gnu::noinline]] void fp_stop(const uint32_t* in, FpState& out, uint32_t fcsr_in) {
    if constexpr (with_fpu) {
        uint32_t fcsr_out = 0;
        uint32_t mstatus_out = 0;
        uint32_t turns = 40;
        uint32_t scratch = 0;
        volatile uint32_t* const flags = &exti()->INTFR;
        const uint32_t line_mask = 1UL << Rtc::wake_line;
        __asm__ volatile(
            "csrw fcsr, %[fi]\n"
            "flw f0, 0(%[in])\n  flw f1, 4(%[in])\n  flw f2, 8(%[in])\n  flw f3, 12(%[in])\n"
            "flw f4, 16(%[in])\n flw f5, 20(%[in])\n flw f6, 24(%[in])\n flw f7, 28(%[in])\n"
            "flw f8, 32(%[in])\n flw f9, 36(%[in])\n flw f10, 40(%[in])\n flw f11, 44(%[in])\n"
            "flw f12, 48(%[in])\n flw f13, 52(%[in])\n flw f14, 56(%[in])\n flw f15, 60(%[in])\n"
            "flw f16, 64(%[in])\n flw f17, 68(%[in])\n flw f18, 72(%[in])\n flw f19, 76(%[in])\n"
            "flw f20, 80(%[in])\n flw f21, 84(%[in])\n flw f22, 88(%[in])\n flw f23, 92(%[in])\n"
            "flw f24, 96(%[in])\n flw f25, 100(%[in])\n flw f26, 104(%[in])\n flw f27, 108(%[in])\n"
            "flw f28, 112(%[in])\n flw f29, 116(%[in])\n flw f30, 120(%[in])\n flw f31, 124(%[in])\n"
            "1: wfi\n"
            "lw %[sc], 0(%[fl])\n"
            "and %[sc], %[sc], %[lm]\n"
            "bnez %[sc], 2f\n"
            "addi %[tn], %[tn], -1\n"
            "bnez %[tn], 1b\n"
            "2:\n"
            "fsw f0, 0(%[out])\n  fsw f1, 4(%[out])\n  fsw f2, 8(%[out])\n  fsw f3, 12(%[out])\n"
            "fsw f4, 16(%[out])\n fsw f5, 20(%[out])\n fsw f6, 24(%[out])\n fsw f7, 28(%[out])\n"
            "fsw f8, 32(%[out])\n fsw f9, 36(%[out])\n fsw f10, 40(%[out])\n fsw f11, 44(%[out])\n"
            "fsw f12, 48(%[out])\n fsw f13, 52(%[out])\n fsw f14, 56(%[out])\n fsw f15, 60(%[out])\n"
            "fsw f16, 64(%[out])\n fsw f17, 68(%[out])\n fsw f18, 72(%[out])\n fsw f19, 76(%[out])\n"
            "fsw f20, 80(%[out])\n fsw f21, 84(%[out])\n fsw f22, 88(%[out])\n fsw f23, 92(%[out])\n"
            "fsw f24, 96(%[out])\n fsw f25, 100(%[out])\n fsw f26, 104(%[out])\n fsw f27, 108(%[out])\n"
            "fsw f28, 112(%[out])\n fsw f29, 116(%[out])\n fsw f30, 120(%[out])\n fsw f31, 124(%[out])\n"
            "csrr %[fo], fcsr\n"
            "csrr %[ms], mstatus\n"
            : [fo] "=&r"(fcsr_out), [ms] "=&r"(mstatus_out), [tn] "+r"(turns), [sc] "=&r"(scratch)
            : [in] "r"(in), [out] "r"(out.f), [fi] "r"(fcsr_in), [fl] "r"(flags), [lm] "r"(line_mask)
            : "memory", "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11",
              "f12", "f13", "f14", "f15", "f16", "f17", "f18", "f19", "f20", "f21", "f22", "f23",
              "f24", "f25", "f26", "f27", "f28", "f29", "f30", "f31");
        out.fcsr = fcsr_out;
        out.mstatus = mstatus_out;
        out.turns_left = turns;
    } else {
        (void)in;
        (void)out;
        (void)fcsr_in;
    }
}

void ti_fpu() {
    if constexpr (!device::has_fpu) {
        bench.skip("this part's core has no floating-point unit, so there is nothing to keep "
                   "across a Stop");
    } else {
        if (!site_ready) {
            bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
            return;
        }
        timed_round = false;
        (void)Rtc::arm_wake(true);
        Pfic::enable(Irq::rtc_alarm);
        uint32_t in[32];
        for (uint32_t i = 0; i < 32u; ++i) {
            in[i] = 0x40490FDBUL ^ (i * 0x01010101UL) ^ (i << 27);
        }
        constexpr uint32_t fcsr_in = (3UL << 5) | 0x15UL;   // round up, four flags standing
        FpState out{};
        console_drain();
        alarm_hits = 0;
        alarm_sws = 0xFF;
        Rtc::clear(rtc_alrf);
        (void)Exti::clear(Rtc::wake_line);
        Pfic::clear_pending(Irq::rtc_alarm);
        (void)Rtc::synchronize();
        const uint32_t at_arm = Rtc::count();
        (void)Rtc::alarm(at_arm + 50u);
        (void)Plain::arm(SleepDepth::standby);
        {
            // The platform's own idle shape, written out: interrupts
            // masked, the tick paused, WFITOWFE and SEVONPEND, so the
            // alarm's pend ends the wait and its handler runs after.
            P::CriticalSection cs;
            Ticker::pause();
            stk()->SR = 0;
            Pfic::clear_pending(Irq::systick);
            pfic_sctlr() = (pfic_sctlr() | sctlr_wfitowfe | sctlr_sevonpend) & ~sctlr_setevent;
            fp_stop<device::has_fpu>(in, out, fcsr_in);
            Ticker::resume();
        }
        // Judged below on alarm_hits itself.
        (void)us_until([] { return alarm_hits != 0u; }, 20'000u);
        (void)Rtc::synchronize();
        const uint32_t slept = brio::since_clamped(Rtc::count(), at_arm);
        Plain::disarm();
        uint8_t kept_regs = 0;
        uint8_t first_bad = 0xFF;
        for (uint8_t i = 0; i < 32u; ++i) {
            if (out.f[i] == in[i]) {
                ++kept_regs;
            } else if (first_bad == 0xFF) {
                first_bad = i;
            }
        }
        const uint32_t fs = (out.mstatus >> 13) & 0x3u;
        print(serial, "  a Stop of ", slept, " counts woken by the alarm in ", 40u - out.turns_left,
              " wfi (", alarm_hits, " alarm(s), SYSCLK at the wake ",
              alarm_sws == 0u ? "the HSI" : "NOT the HSI", "): ", kept_regs,
              " of 32 f-registers bit for bit, fcsr ", hex(out.fcsr), " of ", hex(fcsr_in),
              ", mstatus.FS ", fs, crlf);
        bench.verdict("the core really stopped: the alarm's line woke it after the fifty counts "
                      "asked, on the HSI",
                      alarm_hits != 0u && slept >= 50u &&
                          alarm_sws == static_cast<uint8_t>(SysclkSource::hsi));
        bench.verdict("ALL THIRTY-TWO F-REGISTERS AND FCSR COME THROUGH A STOP bit for bit - the "
                      "floating-point unit keeps its state where the clocks stop",
                      kept_regs == 32u && out.fcsr == fcsr_in);
        bench.verdict("and mstatus.FS reads Dirty after the wake, the unit still on", fs == 3u);
    }
}

// ===========================================================================
// j - a Sleep ended by an edge on the board's own wire (PA6 -> PA1)
// ===========================================================================
using EdgeSrc = Pin<'A', 6>;
using EdgeDst = Pin<'A', 1>;
using EdgeInt = ExtInt<EdgeDst>;
using EdgeTim = Tim<3>;
using EdgePad = TimPad<tim_channel_pad(3, 0, 0)>;
static_assert(tim_channel_pad(3, 0, 0) == Pad{'A', 6});

volatile uint32_t exti1_hits = 0;
volatile uint32_t exti1_count = 0;

/// The wire, both levels, driven from one end and read at the other.
bool edge_wire() {
    EdgeSrc::output(false);
    EdgeDst::input(PinPull::up);
    (void)delay_us(clock, 20);
    const bool low_seen = !EdgeDst::read();
    EdgeSrc::set();
    (void)delay_us(clock, 20);
    const bool high_seen = EdgeDst::read();
    EdgeDst::input(PinPull::down);
    EdgeSrc::clear();
    (void)delay_us(clock, 20);
    const bool low_again = !EdgeDst::read();
    EdgeSrc::release();
    EdgeDst::release();
    return low_seen && high_seen && low_again;
}

void tj_edge() {
    if (!edge_wire()) {
        bench.skip("no wire from PA6 to PA1");
        return;
    }
    // TIM3's first channel on PA6 makes ONE rising edge 500 us after it is
    // started (a one-pulse), so the edge comes while the core sleeps and
    // from nothing the core does; PA1's line, armed on the rising edge,
    // is what ends the Sleep. The tick is paused across it, so nothing
    // else can.
    EdgeTim::init();
    (void)EdgeTim::remap(0);
    constexpr uint32_t tim_hz = EdgeTim::clock_hz(clock);
    constexpr uint32_t edge_at = tim_hz / 2000u;   // 500 us of the timer's clock
    (void)TimOnePulse<EdgeTim, 0>::setup(0, edge_at, tim_hz / 100000u);
    EdgePad::claim();
    const bool claimed = EdgeInt::claim(PinPull::down);
    (void)EdgeInt::configure(ExtiSense::rising);
    (void)EdgeInt::clear();
    (void)EdgeInt::arm(true);
    Pfic::clear_pending(Irq::exti1);
    Pfic::enable(Irq::exti1);
    exti1_hits = 0;
    exti1_count = 0;

    (void)Plain::arm(SleepDepth::light);
    console_drain();
    uint8_t turns = 0;
    {
        P::CriticalSection cs;
        Ticker::pause();
        stk()->SR = 0;
        Pfic::clear_pending(Irq::systick);
        TimOnePulse<EdgeTim, 0>::fire();
    }
    StkWatch slept;   // the tick is paused: STK's own count (the span is under one period)
    while (exti1_hits == 0u && turns < 10u) {
        {
            P::CriticalSection cs;
            P::idle();
        }
        ++turns;
    }
    const uint32_t slept_us = slept.us(SysClock::hz);
    Ticker::resume();
    Plain::disarm();
    const uint32_t hits = exti1_hits;
    const uint32_t woke_at = exti1_count;
    Pfic::disable(Irq::exti1);
    EdgeInt::release();
    EdgePad::release();
    EdgeTim::release();

    const uint32_t ticks_per_us = tim_hz / 1'000'000u;
    print(serial, "  the wire is there; the edge was due ", edge_at / ticks_per_us,
          " us after TIM3 started and the Sleep took ", turns, " idle() turn(s) and ", slept_us,
          " us of the core's counter; line 1's handler ran ", hits, " time(s), ",
          woke_at >= edge_at ? (woke_at - edge_at) : 0u, " timer cycles (", ticks_per_us,
          " a microsecond) after the edge", crlf);
    bench.verdict("A PAD'S EDGE ENDS A SLEEP with nothing else armed to: the tick paused, the "
                  "one-pulse's edge on PA6 reached PA1's line through the wire and its handler "
                  "ran - once, after the edge and never before it",
                  claimed && hits == 1u && woke_at >= edge_at && turns >= 1u &&
                      slept_us + 20u >= edge_at / ticks_per_us);
}

// ===========================================================================
// r - what a Standby keeps of the SRAM, bank by bank (by name, resets)
// ===========================================================================
/// The state letter r carries across its resets lives in the BACKUP
/// registers and not in .noinit, because .noinit's survival is the very
/// thing being measured.
inline constexpr uint16_t r_magic = 0x5B72;
inline constexpr uint8_t r_bkp_magic = 1;
inline constexpr uint8_t r_bkp_leg = 2;
inline constexpr uint8_t r_bkp_pass = 3;
inline constexpr uint8_t r_bkp_fail = 4;
inline constexpr uint8_t r_bkp_count_lo = 5;
inline constexpr uint8_t r_bkp_count_hi = 6;

/// The legs: which of the two retention banks each one asks for. Where
/// the device class has one bank there are two legs, the bank and none.
struct RetentionLeg {
    bool first;
    bool second;
    bool control;   ///< no Standby: a software reset, which keeps all of SRAM
};
inline constexpr RetentionLeg r_legs_d8[] = {
    {true, true, true}, {true, true, false}, {true, false, false}, {false, true, false},
    {false, false, false}};
inline constexpr RetentionLeg r_legs_d6[] = {{true, false, true}, {true, false, false},
                                             {false, false, false}};
inline constexpr uint8_t r_leg_count = Pwr::has_upper_ram_retention ? 5u : 3u;
constexpr RetentionLeg r_leg(uint8_t leg) {
    return Pwr::has_upper_ram_retention ? r_legs_d8[leg - 1u] : r_legs_d6[leg - 1u];
}

/// The word painted at an address, different for every leg so that a word
/// that merely survived from the last leg is not counted.
constexpr uint32_t paint_word(uintptr_t addr, uint8_t leg) {
    return static_cast<uint32_t>(addr) ^ 0x5AC3A55AUL ^ (static_cast<uint32_t>(leg) << 24);
}

/// The three regions a word can lie in: the first bank, the second, and
/// what no bit governs (empty where the first bank is the whole array).
inline constexpr uintptr_t sram_base = 0x20000000UL;
inline constexpr uintptr_t bank1_end = sram_base + Pwr::ram_retention_bytes;
inline constexpr uintptr_t bank2_end =
    Pwr::has_upper_ram_retention ? sram_base + 32UL * 1024UL : bank1_end;
inline constexpr uintptr_t sram_end = sram_base + device::sram_bytes;

struct RegionTally {
    uint32_t words[3];
    uint32_t kept[3];
    uint32_t zero[3];
};

RegionTally count_paint(uint8_t leg) {
    RegionTally t{};
    for (uint32_t i = 0; i < paint_words; ++i) {
        const uintptr_t a = reinterpret_cast<uintptr_t>(&kept.paint[i]);
        const uint8_t r = a < bank1_end ? 0u : (a < bank2_end ? 1u : 2u);
        ++t.words[r];
        if (kept.paint[i] == paint_word(a, leg)) {
            ++t.kept[r];
        } else if (kept.paint[i] == 0u) {
            ++t.zero[r];
        }
    }
    return t;
}

void bkp_count(uint32_t c) {
    (void)Bkp::data(r_bkp_count_lo, static_cast<uint16_t>(c & 0xFFFFu));
    (void)Bkp::data(r_bkp_count_hi, static_cast<uint16_t>(c >> 16));
}
uint32_t bkp_count() {
    return static_cast<uint32_t>(Bkp::data(r_bkp_count_lo).value_or(0)) |
           (static_cast<uint32_t>(Bkp::data(r_bkp_count_hi).value_or(0)) << 16);
}

/// Arm the documented way back BEFORE anything else - the RTC alarm, two
/// seconds out, as an interrupt and an event - and enter Standby. The
/// count it was placed at, and false if the alarm could not be placed
/// (in which case NOTHING is entered).
bool standby_with_alarm_first() {
    // The way back is a COUNTER, so it is seen counting first: three
    // counts of it in some four milliseconds, or no Standby at all.
    const uint32_t c0 = Rtc::count();
    brio::spin_us<Ruler>(4'000u);
    if (rtc_since(c0) < 2u) {
        return false;
    }
    Pwr::clear_flags();
    (void)Rtc::arm_wake(true);
    (void)Rtc::arm_wake_event(true);
    Pfic::clear_pending(Irq::rtc_alarm);
    Pfic::disable(Irq::rtc_alarm);
    const uint32_t at = place_alarm(2u * tr_hz);
    if (at == 0u || static_cast<int32_t>(at - Rtc::count()) <= static_cast<int32_t>(tr_hz)) {
        return false;
    }
    return true;
}

void enter_standby_now() {
    console_drain();
    Ticker::pause();
    Pfic::clear_pending(Irq::systick);
    uint8_t turns = 0;
    while (!Rtc::alarmed() && turns < 6u) {
        Plain::enter_standby();
        ++turns;
    }
    // Still here: whatever the note in table 2-1 promises, and on the HSI.
    (void)Plain::resume_clock();
    Ticker::resume();
}

void tr_enter(uint8_t leg) {
    (void)Bkp::open();
    (void)Bkp::data(r_bkp_magic, r_magic);
    (void)Bkp::data(r_bkp_leg, leg);
    (void)Bkp::data(r_bkp_pass, static_cast<uint16_t>(bench.passed()));
    (void)Bkp::data(r_bkp_fail, static_cast<uint16_t>(bench.failed()));
    for (uint32_t i = 0; i < paint_words; ++i) {
        kept.paint[i] = paint_word(reinterpret_cast<uintptr_t>(&kept.paint[i]), leg);
    }
    const RetentionLeg l = r_leg(leg);
    Pwr::retain_ram(l.first);
    Pwr::retain_upper_ram(l.second);
    Reset::clear_flags();
    if (l.control) {
        (void)Bkp::data(r_bkp_count_lo, 0);
        (void)Bkp::data(r_bkp_count_hi, 0);
        print(serial, "  leg ", leg, " (the control): ", paint_words, " words painted from ",
              hex(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&kept.paint[0]))),
              ", then a SOFTWARE reset, which keeps SRAM whole...", crlf);
        bench.deliberate_leg("a software reset");
        console_drain();
        Reset::software();
    }
    if (!standby_with_alarm_first()) {
        (void)Bkp::data(r_bkp_magic, 0);
        print(serial, "  the alarm could not be placed: NO STANDBY ENTERED", crlf);
        bench.verdict("the alarm, the way back, was placed before the Standby", false);
        return;
    }
    bkp_count(Rtc::count());
    print(serial, "  leg ", leg, ": ", paint_words, " words painted from ",
          hex(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&kept.paint[0]))), ", the first bank ",
          l.first ? "KEPT" : "not kept", ", the second ",
          Pwr::has_upper_ram_retention ? (l.second ? "KEPT" : "not kept") : "absent",
          " (PWR_CTLR reads ", hex(Pwr::ctlr()), ", the driver keeps ",
          hex(pwr_ctlr_kept), " and carries it in every store), the alarm two seconds out; "
          "entering Standby...",
          crlf);
    bench.deliberate_leg("a Standby whose wake is a boot");
    enter_standby_now();
    // A return is a finding too; the boot path is where a reset lands.
    (void)Bkp::data(r_bkp_magic, 0);
    print(serial, "  the machine RETURNED from Standby instead of resetting", crlf);
    bench.verdict("a Standby entered with the alarm as its wake ends in a reset", false);
}

void tr_standby() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    bench.reset_tally();
    tr_enter(1);
}

void tr_resume() {
    const uint8_t leg = static_cast<uint8_t>(Bkp::data(r_bkp_leg).value_or(0));
    const uint32_t ms = ((Rtc::count() - bkp_count()) * 1000u) / tr_hz;
    const RetentionLeg l = r_leg(leg);
    const RegionTally t = count_paint(leg);
    print(serial, crlf, "-> back after letter r's leg ", leg, l.control ? " (the control)" : "",
          ", SBF=", (boot_csr & pwr_sbf) != 0u ? 1 : 0, " WUF=",
          (boot_csr & pwr_wuf) != 0u ? 1 : 0, ", reset flags ", hex(boot_flags), crlf);
    print(serial, "  the first bank (", l.first ? "asked kept" : "not asked", "): ", t.kept[0],
          " of ", t.words[0], " painted words survived (", t.zero[0], " read zero); the second (",
          Pwr::has_upper_ram_retention ? (l.second ? "asked kept" : "not asked") : "absent",
          "): ", t.kept[1], " of ", t.words[1], " (", t.zero[1], " zero); above both: ", t.kept[2],
          " of ", t.words[2], " (", t.zero[2], " zero)", crlf);
    if (l.control) {
        bench.verdict("THE CONTROL: across a software reset every painted word of every region "
                      "is still there - so what the Standby legs count is the Standby's doing",
                      t.kept[0] == t.words[0] && t.kept[1] == t.words[1] &&
                          t.kept[2] == t.words[2] && (boot_flags & ResetFlag::software) != 0u);
    } else {
        print(serial, "  ", ms, " ms after the alarm was placed", crlf);
        // SBF and WUF standing at the boot are main()'s gate for this leg,
        // printed above and no verdict.
        bench.verdict("the alarm ended the Standby through a reset, no sooner than the two "
                      "seconds it was placed",
                      ms >= two_s_alarm_earliest_ms);
    }
    // WHETHER BITS 16 TO 20 OUTLIVE THE RESET, as 2.4.1's closing note says
    // ("can only be reset by backup"). main() read PWR_CTLR before any
    // store of this boot; the driver does not rely on the answer (its kept
    // copy starts at zero at every boot), so the answer is printed, and
    // what is judged is that no bit appears that the leg did not set. A
    // zero means something only on a die that reads the bits back, so the
    // die is asked first: the bits the leg set, written and read again.
    const uint32_t asked = (l.first ? pwr_r2ksty : 0u) | (l.second ? pwr_r30ksty : 0u);
    const uint32_t at_boot = boot_ctlr & pwr_ctlr_kept_bits;
    Pwr::retain_ram(l.first);
    Pwr::retain_upper_ram(l.second);
    // The answer comes only from a leg that set a bit, on a die that reads
    // the bits back: a leg that set none has nothing to outlive.
    const bool reads_back = asked != 0u && Pwr::retention_readback() == asked;
    print(serial, "  PWR_CTLR's bits 16..20 at this boot: ", hex(at_boot), ", the leg set ", hex(asked),
          " before the ", l.control ? "software reset" : "Standby", "; ",
          asked == 0u ? "no bit set, so no answer from this leg"
          : reads_back ? (at_boot == asked ? "this die reads them back, and they OUTLIVED the reset"
                                           : "this die reads them back, and they were CLEARED by the reset")
                       : "this die does NOT read them back, so the boot's value says nothing",
          crlf);
    bench.verdict("no retention bit stands at the boot that the leg did not set (the bits outlive the reset "
                  "or are cleared, never invented)",
                  (at_boot & ~asked) == 0u);
    if (!l.control) {
        const bool first_ok = l.first ? t.kept[0] == t.words[0] : t.kept[0] == 0u;
        const bool second_ok = l.second ? t.kept[1] == t.words[1] : t.kept[1] == 0u;
        bench.verdict("EACH BIT KEEPS ITS OWN BANK AND NOTHING ELSE: a bank asked for came "
                      "through whole, a bank not asked for kept not one painted word, and nothing "
                      "above the banks survived - 2.3.4's address note, bank by bank",
                      first_ok && second_ok && t.kept[2] == 0u);
    }
    Pwr::clear_flags();
    if (leg < r_leg_count) {
        bench.resume_letter('r', bench.passed(), bench.failed(), bench.skipped());
        tr_enter(static_cast<uint8_t>(leg + 1u));
        return;
    }
    (void)Bkp::data(r_bkp_magic, 0);
    Pwr::retain_ram(true);
    Pwr::retain_upper_ram(true);
    bench.end_letter();
}

// ===========================================================================
// x - the independent watchdog through a Standby (by name, resets)
// ===========================================================================
inline constexpr uint16_t x_magic = 0x5B78;
/// Whether the independent watchdog was running when main() began,
/// read before anything could start the LSI.
bool iwdg_at_boot = false;

void tx_iwdg_standby() {
    if (!site_ready) {
        bench.verdict("the timed site's RTC is up (the crystal, a 1024 Hz tick)", false);
        return;
    }
    bench.reset_tally();
    (void)Bkp::open();
    (void)Bkp::data(r_bkp_magic, x_magic);
    (void)Bkp::data(r_bkp_pass, 0);
    (void)Bkp::data(r_bkp_fail, 0);
    Pwr::retain_ram(true);
    Pwr::retain_upper_ram(true);
    Reset::clear_flags();
    // FIRST THE WAY BACK: the RTC alarm, two seconds out. Nothing below
    // runs unless it is placed.
    if (!standby_with_alarm_first()) {
        (void)Bkp::data(r_bkp_magic, 0);
        print(serial, "  the alarm could not be placed: NO STANDBY ENTERED", crlf);
        bench.verdict("the alarm, the way back, was placed before the Standby", false);
        bench.end_letter();
        return;
    }
    bkp_count(Rtc::count());
    print(serial, "  the alarm two seconds out; now the independent watchdog at about 200 ms "
                  "(div32, reload 249); entering Standby - whichever ends it is the answer",
          crlf);
    bench.deliberate_leg("a Standby whose end is a boot");
    console_drain();
    (void)Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div32, .reload = 249});
    Iwdg::refresh();
    enter_standby_now();
    (void)Bkp::data(r_bkp_magic, 0);
    print(serial, "  the machine RETURNED from Standby instead of resetting", crlf);
    bench.verdict("a Standby ends in a reset", false);
    bench.end_letter();
}

void tx_resume() {
    const uint32_t ms = ((Rtc::count() - bkp_count()) * 1000u) / tr_hz;
    const bool iwdg_reset = (boot_flags & ResetFlag::independent_watchdog) != 0u;
    const bool woke = (boot_csr & pwr_wuf) != 0u;
    const bool standby = (boot_csr & pwr_sbf) != 0u;
    print(serial, crlf, "-> back after letter x: ", ms, " ms after the alarm was placed; reset "
          "flags ", hex(boot_flags), " (IWDGRSTF=", iwdg_reset ? 1 : 0, " PORRSTF=",
          (boot_flags & ResetFlag::power) != 0u ? 1 : 0, " PINRSTF=",
          (boot_flags & ResetFlag::pin) != 0u ? 1 : 0, " SFTRSTF=",
          (boot_flags & ResetFlag::software) != 0u ? 1 : 0, "), SBF=", standby ? 1 : 0, " WUF=",
          woke ? 1 : 0, "; the watchdog ", iwdg_at_boot ? "STILL RUNNING" : "stopped",
          " at this boot; DBGMCU_CR=", hex(boot_dbg), crlf);
    bench.verdict("the Standby ended - the board came back through its reset vector with SBF "
                  "standing",
                  standby);
    // Which one is told by the flags; how soon after the placement the
    // boot read the count is printed above and judged only where it is
    // derived - the alarm's earliest. The watchdog's own time-out (250 x
    // 32 of the LSI's 25 to 60 kHz, 133 to 320 ms) reaches this read
    // through a boot no written figure bounds.
    bench.verdict("what ended it, measured: the independent watchdog's reset, or the alarm "
                  "no sooner than its two seconds (the numbers above say which)",
                  iwdg_reset || (woke && ms >= two_s_alarm_earliest_ms));
    bench.verdict("and the reset that ended it left no watchdog running into this boot",
                  !iwdg_at_boot);
    (void)Bkp::data(r_bkp_magic, 0);
    Pwr::clear_flags();
    bench.end_letter();
}

void banner() {
    print(serial, crlf, "test_vx03_sleep on ", device::part_name,
          " - PWR (RM ch. 2) and the two sleep sites", crlf,
          "  z costs the board nothing; w, r and x ENTER STANDBY and g RESETS THE BOARD, by name",
          crlf, "  the RTC: ", site_ready ? "up on the crystal" : "NOT READY",
          ", the ruler ", rtcclk_hz, " Hz", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

/// The alarm's own vector, behind EXTI line 17 - the path that survives
/// a Stop. In a timed round it runs the site's four acts; everywhere
/// else it records what the wake found and acknowledges.
BRIO_CH32_VECTOR(rtc_alarm_handler) {
    if (timed_round) {
        Timed::isr();
        alarm_hits = alarm_hits + 1u;
        return;
    }
    alarm_sws = static_cast<uint8_t>(brio::Rcc::sysclk_status());
    (void)brio::Rtc::alarm_isr();
    alarm_hits = alarm_hits + 1u;
}

/// The pad an instrument outside this board drives.
/// The console's RX pad as letter l's rescue: EXTI line 10.
BRIO_CH32_VECTOR(exti15_10_handler) {
    if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::exti15_10)) != 0u) {
        rx_hits = rx_hits + 1u;
    }
}

BRIO_CH32_VECTOR(exti0_handler) {
    (void)brio::Exti::clear(0);
    exti0_hits = exti0_hits + 1u;
}

/// PA1's line, which the wire from PA6 drives (letter j): the time of the
/// edge's arrival on TIM3's own counter.
BRIO_CH32_VECTOR(exti1_handler) {
    exti1_count = EdgeTim::count();
    (void)brio::Exti::clear(1);
    exti1_hits = exti1_hits + 1u;
}

/// The supply monitor's own vector, on EXTI line 16.
BRIO_CH32_VECTOR(pvd_handler) {
    (void)brio::Pwr::pvd_isr();
    pvd_hits = pvd_hits + 1u;
}

int main() {
    // Before anything could start the LSI: is a watchdog running into
    // this boot? (Letter x's question, read at every boot.)
    iwdg_at_boot = brio::Iwdg::running();
    if (iwdg_at_boot) {
        brio::Iwdg::refresh();
    }
    const bool clock_ok = SysClock::init();
    boot_flags = brio::Reset::take_flags();

    // BEFORE anything here opens a gate: what the reset left, and what a
    // probe left in the debug module.
    boot_pwr_gate = brio::Pwr::bus_clock();
    boot_dbg = brio::Pwr::debug_cr();
    boot_sctlr = brio::pfic_sctlr();
    boot_ctlr = brio::Pwr::ctlr();
    boot_csr = brio::Pwr::csr();

    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    site_ready = Timed::init();
    line_closed_at_init = !Exti::interrupt(Rtc::wake_line) && !Exti::event(Rtc::wake_line);

    bench.letter('a', "what the boot found: the debug bits, the mode pair, the two flags",
                 ta_found);
    bench.letter('b', "the supply monitor: the ladder and EXTI line 16", tb_pvd);
    bench.letter('c', "Sleep, and the count of bus masters (a channel, the USB pull-up)",
                 tc_sleep);
    bench.letter('d', "Stop on both regulators, woken by the RTC alarm", td_stop);
    bench.letter('e', "the timed site under a real kernel: a 500 ms deadline on the wall",
                 te_kernel);
    bench.letter('f', "the vote round, the lock, the deadline guard, the silicon's refusal",
                 tf_votes);
    bench.letter('h', "a Stop ended from outside, and the wake-up pad", th_edge);
    bench.letter('j', "a Sleep ended by an edge on the board's wire, PA6 -> PA1", tj_edge);
    bench.letter('k', "a Stop at every rate of a DynamicClock, the rate in force put back",
                 tk_dynamic);
    if constexpr (device::has_fpu) {
        bench.letter('i', "the floating-point unit across a Stop", ti_fpu);
    }
    bench.letter('w', "STANDBY, three times (the board comes back through a reset)", tw_standby,
                 false);
    bench.letter('p', "STANDBY ENDED BY THE KEY: press it within 20 s (by hand; the board comes back through "
                      "a reset)",
                 tp_key_standby, false);
    bench.letter('g', "THE INDEPENDENT WATCHDOG ACROSS A STOP (resets the board)", tg_iwdg,
                 false);
    bench.letter('r', "WHAT A STANDBY KEEPS of the SRAM, bank by bank (resets the board)",
                 tr_standby, false);
    bench.letter('x', "THE INDEPENDENT WATCHDOG THROUGH A STANDBY, the alarm armed first (resets "
                      "the board)",
                 tx_iwdg_standby, false);
    bench.letter('l', "the timed site on the LSI: one deadline on both sources (resets the backup domain twice; "
                      "a key ends a Stop the LSI does not)",
                 tl_lsi, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL96 on the crystal" : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", " site=", site_ready ? "RTC" : "FAILED",
                    brio::crlf);
        // A resume path is compiled only into an image that carries its
        // letter, so a group image does not pay for another group's.
        uint16_t bkp_magic =
            site_ready && brio::Bkp::open() ? brio::Bkp::data(r_bkp_magic).value_or(0) : 0u;
        // A leg resumes only after the reset it asked for. A leg whose
        // reset keeps the SRAM - g's watchdog or software reset, r's
        // control, a software reset - resumes on the letter record alone
        // (TestBench::resumes(); a flash ends a declared leg,
        // cmake/end_legs.tcl), so its verdicts on the reset flags can
        // fail. A leg that ends in a Standby resumes on its token, in
        // storage the Standby keeps (w's retained SRAM bank, r's and x's
        // backup registers), and on the exit RM 2.4.2 documents: SBF, set
        // on entering Standby and cleared only by CSBF, with PWR_CSR
        // "unchanged after woken up from Standby" - w by any exit, r by
        // the alarm's (WUF beside SBF, the wake-up or alarm event's flag,
        // cleared only by CWUF), x by that exit or by the independent
        // watchdog's reset (IWDGRSTF). Every leg clears the two flags
        // before it, so neither stands after a reset no Standby preceded,
        // as a programmer's is. What a gate admits is no verdict of the
        // resumed half: the judge's rule on a leg no boot resumed - the
        // run fails - is that check. A token found after any other reset -
        // a wake that never came, a hang, then a reflash - is dropped.
        const bool sbf = (boot_csr & pwr_sbf) != 0u;
        const bool alarm_exit = sbf && (boot_csr & pwr_wuf) != 0u;
        const bool iwdg = (boot_flags & brio::ResetFlag::independent_watchdog) != 0u;
        if (token.magic == token_magic &&
            (((token.letter == 'w' || token.letter == 'p') && !sbf) ||
             (token.letter == 'g' && !bench.resumes('g')))) {
            token.letter = '\0';
        }
        if (brio::test_letter_carried('r') && bkp_magic == r_magic) {
            const bool control = r_leg(static_cast<uint8_t>(
                                     brio::Bkp::data(r_bkp_leg).value_or(0))).control;
            if (control ? !bench.resumes('r') : !alarm_exit) {
                (void)brio::Bkp::data(r_bkp_magic, 0);
                bkp_magic = 0;
            }
        } else if (brio::test_letter_carried('x') && bkp_magic == x_magic &&
                   !(iwdg || alarm_exit)) {
            (void)brio::Bkp::data(r_bkp_magic, 0);
            bkp_magic = 0;
        }
        if (brio::test_letter_carried('w') && token.magic == token_magic && token.letter == 'w') {
            bench.resume_letter('w', token.pass, token.fail, token.skipped);
            tw_resume();
        } else if (brio::test_letter_carried('p') && token.magic == token_magic &&
                   token.letter == 'p') {
            bench.resume_letter('p', token.pass, token.fail, token.skipped);
            tp_resume();
        } else if (brio::test_letter_carried('g') && token.magic == token_magic &&
                   token.letter == 'g') {
            bench.resume_letter('g', token.pass, token.fail, token.skipped);
            tg_resume();
        } else if (brio::test_letter_carried('r') && bkp_magic == r_magic) {
            bench.resume_letter('r', brio::Bkp::data(r_bkp_pass).value_or(0),
                                brio::Bkp::data(r_bkp_fail).value_or(0));
            tr_resume();
        } else if (brio::test_letter_carried('x') && bkp_magic == x_magic) {
            bench.resume_letter('x', 0, 0);
            tx_resume();
        } else {
            banner();
        }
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched",
                    brio::crlf);
        bench.prompt();
    }
}
