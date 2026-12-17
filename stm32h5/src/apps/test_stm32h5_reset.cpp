// test_stm32h5_reset - the reference bench suite for the STM32H5's FAILING
// half: stm32h5/reset.hpp (the RCC's reset flags, the independent
// watchdog with its early interrupt, the window watchdog through the
// st_wwdg IP stratum, the core's fault switches, the panic breadcrumb
// across a real reset).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10; the ruler is the DWT
// on HCLK (250 MHz from the 8 MHz crystal); the LSI is weighed against it
// by SysTick borrowed on the LSI (stm32h5/clock.hpp's LseRuler).
//
// What is exercised, letter by letter:
//   a  the boot story: the reset flags as they stood at boot (taken once,
//      in main), the IWDG's running flag, the WWDG at rest, the two debug
//      freeze bits written and read back
//   b  the IWDG WITHOUT EVER STARTING IT: the LSI weighed, the keyed
//      registers written to a stopped watchdog - whether the update bits
//      cross (fact 4 of reset.hpp) - and the refusals
//   c  the WWDG WITHOUT EVER ACTIVATING IT: the gate, the configuration
//      read back and refused, the free-running counter's step and EWIF at
//      0x40 timed against 50.4.5's formula, with WDGA clear
//   d  the fault switches WITHOUT FAULTING: the three enables, the two
//      traps, a clean status
//
//   i  (by name only) THIRTEEN REAL RESETS. It reboots the board once per
//      leg and resumes from a .noinit token, so it is NOT in z. Run it with
//          brio run h562v i --app test_stm32h5_reset --expect="fail" --timeout 120
//      Legs: a software reset; an IWDG time-out with the early interrupt
//      timed, its keyless acknowledgement measured (whether it lowers the
//      flag and whether it refreshes) and the time-out judged against the
//      LSI weighed beforehand; a WWDG window violation; a WWDG time-out
//      with the early interrupt; a panic given ResetReporter (reset, with
//      no debugger, by the HardFault body its BKPT escalates into); a
//      HardFault through hard_fault_reset(); Iwdg::force_reset() and
//      Wwdg::force_reset(), each timed from the call; the IWDG armed WITH A
//      WINDOW - a refresh inside it taken, the one after it, above the
//      window, a reset; the IWDG armed and the board reset by
//      Reset::software() - whether that reset stops the watchdog; and the
//      three configurable faults, each enabled, each taken at its own
//      vector (MemManage on a fetch from the peripheral region, BusFault on
//      a load past the SRAM, UsageFault on a divide by zero under
//      DIV_0_TRP). Every resumed half judges Reset::boot_cause()'s reading
//      of the reset its leg asked for, and prints the landing words.
//
//   l  (by name only) THE LANDING PROBE, one reset a run: the WWDG armed
//      at /8 with interrupts masked (its reset a fixed count of the core's
//      clock after start()), then a phase pad of N turns and a loop storing,
//      without pause, the tag 0xA5 and a 24-bit store count to a .noinit
//      word 252 bytes into its array. The pad's and the store loop's
//      periods are measured on the DWT each run and the pad whose period is
//      coprime with the store loop's is taken, so N = 0..31 steps the store
//      loop's phase at the reset through every residue of its period. The
//      resumed half prints the phase, the landing words (stm32h5/ld's
//      .landing, SRAM1's first eight bytes, zeroed at every boot), the
//      store count the reset fell at, the other target words written and
//      the sweep's phases covered; it judges the stage alone - the WWDG
//      reset, the token intact, the loop running to the reset - and counts a
//      landing word written as a finding, never a verdict.
//   m  (by name only) letter l in leg 4's setting: the WWDG at /128 with its
//      early interrupt armed and leg 4's handler, interrupts on (SysTick
//      live); a write that lands only here points at the interrupt path.
//      The same verdicts and the early interrupt's run.
//      Each letter runs 32 times on each board for a whole sweep:
//          brio run <board> l --app test_stm32h5_reset --expect="fail" --timeout 30
//          brio run <board> m --app test_stm32h5_reset --expect="fail" --timeout 30
//   k  (by name only) THREE MORE RESETS: a clock source that never comes,
//      waited for under a running watchdog - the LSE in digital bypass with
//      nothing driving OSC32_IN, RtcDomain::lse_wait_ready() at its default
//      bound - under the IWDG without a window (served through the wait,
//      the reset after it), under a windowed WWDG (not refreshed, the wait
//      ended at half the counter's way to 0x40, the program's own refresh
//      after it), and under a windowed IWDG (the wait answering at once):
//          brio run <board> k --app test_stm32h5_reset --expect="fail" --timeout 60
//
// NOTHING IN z STARTS A WATCHDOG: both are one-way until a reset (RM0481
// 49.4.3, 50.4.3). Letter i starts both, on legs that are about to be
// reset by them.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "kernel/panic.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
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

// ---------------------------------------------------------------------------
// The token letter i lives in: .noinit (NOLOAD, neither loaded nor zeroed
// by the crt, kept across a system reset by the bench option bytes - the
// linker script says which), inline, and outside the anonymous namespace (an inline variable
// with external linkage), for the COMDAT reason the platform's
// own panic_record_ gives, and guarded by a magic word because RM0481
// promises nothing about SRAM across a reset. VOLATILE, because its reader
// is the next boot, which the compiler does not see: a leg's last stores
// lie on a path that never returns, or are overwritten before anything
// this boot reads them, and gcc may delete such stores to a plain object
// as dead; a volatile object makes every store happen, in program order
// (kernel/platform.hpp, panic_record()).
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x4855;   // "HU"
inline constexpr uint16_t token_canary = 0xC3A5;

struct Token {
    uint16_t magic;
    uint16_t canary;
    uint8_t leg;
    uint16_t pass;
    uint16_t fail;
    uint32_t lsi_hz;
    uint32_t elapsed_us;      ///< from the leg's reference instant to the last turn before the reset
    uint32_t ewif_us_1;       ///< IWDG: arm to the first EWIF
    uint32_t ewif_us_2;       ///< IWDG: acknowledgement to the second EWIF, 0 when none came
    uint8_t ack_raw_fell;     ///< IWDG: EWU fell after acknowledge() (the update crossed)
    uint8_t ack_fell;         ///< IWDG: EWIF fell after acknowledge()
    uint8_t running_at_arm;   ///< IWDG: ONF read after arm()
    uint8_t ewi_fired;        ///< WWDG: the early interrupt ran
    uint8_t ewi_counter;      ///< WWDG: T[6:0] in the handler
    uint32_t ewi_us;          ///< WWDG: start() to the handler
    uint32_t cfsr;            ///< the fault leg's banked status
    uint32_t hfsr;
    uint32_t fault_address;   ///< MMFAR or BFAR, whichever CFSR says is valid
    uint8_t vector;           ///< the fault legs: 1 MemManage, 2 BusFault, 3 UsageFault, 4 HardFault
    uint8_t stage;            ///< leg 9: 1 the in-window refresh made, 2 the early one
    uint8_t wait_done;        ///< letter k: the LSE's wait returned before the reset
    uint8_t wait_answer;      ///< letter k: what it answered (1 = ready)
    uint8_t stage_ok;         ///< letter k: the watchdog armed and the LSE bypassed
    uint8_t wwdg_t0;          ///< leg 15: the counter as the wait was entered
    uint8_t wwdg_t_after;     ///< leg 15: the counter as the wait returned
    uint8_t wwdg_served;      ///< leg 15: the program's own refresh, inside its window, taken
    uint32_t wait_us;         ///< letter k: the wait's length on the DWT
};

[[gnu::section(".noinit")]] inline volatile Token token;

/// Letters l and m's sweeps, kept across their runs, one row each: the
/// phase step N the next run takes (0..31), the runs resumed, the runs with
/// any landing word not zero, and a bit per store-loop phase a run has
/// covered. Its own magic, so that it starts at zero on a board that has
/// never run the letters and survives letter i's token being cleared.
inline constexpr uint32_t sweep_magic = 0x4C414E44u;   // "LAND"
struct SweepRow {
    uint8_t step;
    uint16_t runs;
    uint16_t hits;
    uint32_t phases;
};
struct Sweep {
    uint32_t magic;
    SweepRow row[2];
};
[[gnu::section(".noinit")]] inline volatile Sweep sweep;

/// The word letters l and m store to: the last of sixty-four in .noinit,
/// 252 bytes past the array's start - far from SRAM1's base wherever the
/// compiler places the array among the .noinit objects.
[[gnu::section(".noinit")]] inline volatile uint32_t landing_target[64];

/// The linker script's landing (stm32h5/ld/stm32h562rg.ld): SRAM1's first
/// eight bytes, which nothing in the image uses. Volatile for the reason
/// every reset-surviving object is: main() zeroes it for the next boot,
/// a reader the compiler does not see (kernel/platform.hpp,
/// panic_record()).
extern "C" volatile uint32_t __brio_landing_start[];

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

uint32_t boot_flags = 0;
bool boot_iwdg_running = false;
/// The landing words as this boot found them, read first in main() and then
/// cleared, so that each reading is the last reset's.
uint32_t landing_at_boot[2] = {};
std::optional<PanicRecord> boot_record;

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }


/// Bank a leg: what the next boot resumes it with.
void bank(uint8_t leg) {
    token.magic = token_magic;
    token.canary = token_canary;
    token.leg = leg;
    token.pass = bench.passed();
    token.fail = bench.failed();
    token.elapsed_us = 0;
}

/// Declare the leg's reset (TestBench::deliberate_leg()) and drain the
/// console so that the line leaves before the reset: the last act before
/// the reset is triggered, so that nothing a leg does before it - a
/// measurement, a print - is covered by the declaration and a hang there
/// is reported as one. The next boot resumes the leg only after this
/// declaration (TestBench::resumes()); a flash ends it
/// (cmake/end_legs.tcl).
void declare() {
    bench.deliberate_leg("the leg's reset");
    console_drain();
}

void print_flags(uint32_t f) {
    print(serial, hex(f), " =");
    if (f & ResetFlag::low_power) { print(serial, " LPWR"); }
    if (f & ResetFlag::window_watchdog) { print(serial, " WWDG"); }
    if (f & ResetFlag::independent_watchdog) { print(serial, " IWDG"); }
    if (f & ResetFlag::software) { print(serial, " SFT"); }
    if (f & ResetFlag::brownout) { print(serial, " BOR"); }
    if (f & ResetFlag::pin) { print(serial, " PIN"); }
}

/// Count elapsed microseconds from `t_ref` into the token until the reset
/// comes, the last store the one the next boot reads.
[[noreturn]] void count_until_reset(uint32_t t_ref) {
    for (;;) {
        token.elapsed_us = (CycleCounter::now() - t_ref) / cycles_per_us;
    }
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    print(serial, "  boot flags ");
    print_flags(boot_flags);
    print(serial, crlf, "  now ");
    print_flags(Reset::flags());
    print(serial, crlf, "  IWDG ONF at boot ", boot_iwdg_running, ", WWDG gate ", Wwdg::bus_clock(), crlf);
    bench.verdict("this boot named a reset source", (boot_flags & ResetFlag::all) != 0u);
    bench.verdict("take_flags() left the register empty", Reset::flags() == 0u);
    bench.verdict("the IWDG does not run at boot (IWDG_SW software mode, ONF 0)", !boot_iwdg_running);
    Iwdg::debug_freeze(true);
    Wwdg::debug_freeze(true);
    const bool both = Iwdg::debug_freeze() && Wwdg::debug_freeze();
    Iwdg::debug_freeze(false);
    Wwdg::debug_freeze(false);
    bench.verdict("DBGMCU_APB1LFZR's two freeze bits take a store from the CPU and read back",
                  both && !Iwdg::debug_freeze() && !Wwdg::debug_freeze());
}

// =============================================================================
// b - the IWDG, never started
// =============================================================================
void tb_iwdg_stopped() {
    Rcc::lsi_enable(true);
    (void)wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 2000);
    const uint32_t c = LseRuler::cycles_over(1024, SysTickClock::lsi);
    Ticker::advance(c / (SysClock::hz / 1000u));
    const uint32_t lsi = c != 0u ? static_cast<uint32_t>((1024ULL * SysClock::hz) / c) : 0u;
    print(serial, "  LSI ", lsi, " Hz over 1024 periods (", c, " cycles)", crlf);
    // DS14258 table 47: 31.4..32.6 kHz at 3.3 V, 25 C; 29.4..33.6 kHz over
    // the full range. The bench is near room temperature; the wide range
    // is the bound, the narrow one printed.
    bench.verdict("the LSI is within DS14258 table 47's 29.4..33.6 kHz", lsi >= 29'400u && lsi <= 33'600u);
    bench.verdict("ONF stays clear: nothing here starts the watchdog", !Iwdg::running());
    const uint32_t t0 = CycleCounter::now();
    const bool took = Iwdg::configure(IwdgConfig{.prescaler = IwdgPrescaler::div8, .reload = 0x0EEE});
    const uint32_t t = CycleCounter::now() - t0;
    print(serial, "  configure() on a stopped IWDG: ", took ? "crossed" : "did not cross", " in ", t,
          " cycles; SR=", hex(Iwdg::status()), " PR=", static_cast<uint32_t>(Iwdg::prescaler()), " RL=",
          hex(Iwdg::reload()), crlf);
    bench.verdict("configure() on a stopped watchdog answers in bounded time and starts nothing",
                  !Iwdg::running());
    bench.verdict("the refusals: a window or a reload below 2, an EWIT of 1",
                  !Iwdg::configure(IwdgConfig{.window = 1}) && !Iwdg::configure(IwdgConfig{.reload = 1}) &&
                      !Iwdg::configure(IwdgConfig{.early_wakeup = 1}));
}

// =============================================================================
// c - the WWDG, never activated
// =============================================================================
void tc_wwdg_idle() {
    Wwdg::bus_clock(false);
    const uint32_t dark = Wwdg::cr();
    Wwdg::bus_clock(true);
    print(serial, "  CR through the closed gate ", hex(dark), ", open ", hex(Wwdg::cr()), crlf);
    bench.verdict("the gate opens and reads back, WDGA clear", Wwdg::bus_clock() && !Wwdg::enabled());
    bench.verdict("configure() takes a legal window and reads it back",
                  Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x5A}) &&
                      Wwdg::prescaler() == WwdgPrescaler::div8 && Wwdg::window() == 0x5Au);
    bench.verdict("a window below 0x40 or above 0x7F is refused",
                  !Wwdg::configure(WwdgConfig{.window = 0x3F}) && !Wwdg::configure(WwdgConfig{.window = 0x80}));
    // The step: 4096 x 2^WDGTB PCLK cycles. At /1 a step is 4096 cycles;
    // time 32 steps from one counter edge to another: 131072 cycles, each
    // edge stamped in the turn of the polling loop that sees it, late by
    // at most one turn (TURN below), so within 64 cycles.
    //
    // THE BUDGETS, a counter that never steps failing the verdict instead
    // of hanging the suite under the mask. The first edge after the
    // configure() at /1 and the refresh, the letter having configured /8
    // above: RM0481 states no bound for it (50.4.4 says only that the
    // prescaler's state at a write to CR is unknown), and on both STM32H562
    // boards it came a whole number of /1 steps later, eight values only:
    // one step in 3 runs of 30, 122 to 128 steps (499 725 to 524 301
    // cycles) in the other 27 - up to the longest step any timebase has,
    // /128's 524 288, and past it by the poll. So it is printed, not
    // judged, and its budget only stops a hang:
    // twice that longest step, 256 x 4096 = 1 048 576 cycles (4.2 ms). The
    // 32 steps take 131 072 cycles from the crystal's clock:
    // 33 steps, 135 168 - a run that reaches it is already outside the
    // verdict's 64.
    //
    // TURN. Each turn reads the counter and the cycle counter and makes
    // both compares, so the stamp of the turn that sees an edge is that
    // edge's time, late by at most one turn. Written by hand rather than
    // through util/test_wait.hpp: there the stamp is a call and a return
    // away from the read that saw the edge. In the release listing, under
    // stm32h5/usb.hpp's cost model (six cycles an access), a turn of the
    // first loop is 8 instructions, 2 taken branches and 2 accesses (CR on
    // the APB, the cycle counter), 34 cycles; of the second 10, 1 and 2, 35
    // cycles. The stamp follows the CR read by the same instructions at
    // both ends, so the span is the true one, less up to 34 and plus up to
    // 35: inside the 64.
    constexpr uint32_t wwdg_step_cycles = 4096u;   // at /1, PCLK1 at the system clock
    constexpr uint32_t first_edge_budget = 256u * wwdg_step_cycles;
    constexpr uint32_t span_budget = 33u * wwdg_step_cycles;
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div1, .window = 0x7F});
    uint32_t armed = 0;
    uint32_t t0 = 0;
    uint32_t t1 = 0;
    bool stepped = true;
    {
        InterruptGuard g;
        Wwdg::refresh(0x7F);
        armed = CycleCounter::now();
        uint8_t c0 = Wwdg::counter();
        for (;;) {
            const uint8_t c = Wwdg::counter();
            t0 = CycleCounter::now();
            if (c != c0) {
                c0 = c;
                break;
            }
            if (t0 - armed >= first_edge_budget) {
                stepped = false;
                break;
            }
        }
        t1 = t0;
        while (stepped) {
            const uint8_t c = Wwdg::counter();
            t1 = CycleCounter::now();
            if (static_cast<uint8_t>(c0 - c) >= 32u) {
                break;
            }
            if (t1 - t0 >= span_budget) {
                stepped = false;
            }
        }
    }
    const uint32_t span = t1 - t0;
    print(serial, "  the first step after configure() and the refresh: ", t0 - armed,
          " cycles (not judged, the budget ", first_edge_budget, ")", crlf);
    print(serial, "  32 steps at /1: ", span, " cycles (4096 x 32 = 131072)", stepped ? "" : ", A BUDGET RAN OUT",
          crlf);
    bench.verdict("the counter steps every 4096 PCLK cycles at /1, WDGA clear",
                  stepped && span >= 131'072u - 64u && span <= 131'072u + 64u);
    // EWIF at 0x40: from a refresh to 0x7F, 63 steps; at /8 that is 63 x
    // 32768 = 2064384 cycles, the first step anywhere in its period (the
    // prescaler's phase at the refresh, 50.4.4), so between 62 and 63
    // steps plus one poll turn.
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    Wwdg::clear_flag();
    Wwdg::refresh(0x7F);
    const auto t_ewif = cycles_until<Ruler>([] { return Wwdg::flag(); }, 20'000);
    const uint32_t te = t_ewif.value_or(0u);
    print(serial, "  EWIF after ", te, " cycles (63 steps at /8: 2064384)", crlf);
    bench.verdict("EWIF rises at 0x40 with WDGA clear, 62..63 steps after the refresh",
                  t_ewif.has_value() && te >= 62u * 32'768u && te <= 63u * 32'768u + 64u);
    Wwdg::clear_flag();
    bench.verdict("the flag clears with a written zero (rc_w0)", !Wwdg::flag());
    Wwdg::bus_clock(false);
}

// =============================================================================
// d - the fault switches
// =============================================================================
void td_faults() {
    Faults::enable(true, true, true);
    const bool on = Faults::mem_enabled() && Faults::bus_enabled() && Faults::usage_enabled();
    Faults::enable(false, false, false);
    bench.verdict("the three configurable faults enable and disable",
                  on && !Faults::mem_enabled() && !Faults::bus_enabled() && !Faults::usage_enabled());
    Faults::divide_by_zero_trap(true);
    Faults::unaligned_trap(true);
    const bool traps = Faults::divide_by_zero_trap() && Faults::unaligned_trap();
    Faults::divide_by_zero_trap(false);
    Faults::unaligned_trap(false);
    bench.verdict("the two traps set and clear", traps && !Faults::divide_by_zero_trap() && !Faults::unaligned_trap());
    const FaultRecord r = Faults::take();
    print(serial, "  CFSR ", hex(r.cfsr), " HFSR ", hex(r.hfsr), crlf);
    bench.verdict("no fault is recorded on a clean run", Faults::read().empty());
}

// =============================================================================
// i - the eight resets
// =============================================================================

/// The IWDG leg's timing: /4 and RL 0x7FF, so RL + 1 = 2048 periods of
/// LSI / 4, 256 ms at 32 kHz; the early interrupt at EWIT 0x400, i.e.
/// when the counter reaches 0x3FF, 0x401 periods after a reload.
constexpr IwdgConfig leg_iwdg{.prescaler = IwdgPrescaler::div4, .reload = 0x7FF, .early_wakeup = 0x400};

[[noreturn]] void leg_software() {
    bank(1);
    print(serial, "  leg 1: Reset::software() with the flags cleared ...", crlf);
    declare();
    Reset::clear_flags();
    Reset::software();
}

[[noreturn]] void leg_iwdg_timeout() {
    bank(2);
    Rcc::lsi_enable(true);
    (void)wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 2000);
    const uint32_t c = LseRuler::cycles_over(2048, SysTickClock::lsi);
    token.lsi_hz = c != 0u ? static_cast<uint32_t>((2048ULL * SysClock::hz) / c) : 0u;
    print(serial, "  leg 2: LSI ", token.lsi_hz, " Hz; the IWDG at /4, RL 0x7FF, EWIT 0x400 ...", crlf);
    declare();
    InterruptGuard g;   // the tick off: nothing but this leg runs until the reset
    Reset::clear_flags();
    const uint32_t t0 = CycleCounter::now();
    token.running_at_arm = Iwdg::arm(leg_iwdg) && Iwdg::running() ? 1u : 0u;
    // configure() waited for the crossing; the reload (WINR's write, then
    // arm()'s refresh) counts from there.
    const uint32_t t_armed = CycleCounter::now();
    while (!Iwdg::flag()) {
        if (CycleCounter::now() - t0 > 400u * 1000u * cycles_per_us) {
            break;
        }
    }
    token.ewif_us_1 = (CycleCounter::now() - t_armed) / cycles_per_us;
    // acknowledge(): EWIC written without the key.
    Iwdg::acknowledge();
    const uint32_t t_ack = CycleCounter::now();
    spin_us<Ruler>(500);   // EWU's crossing: 6 LSI periods, 204 us at most
    token.ack_fell = Iwdg::flag() ? 0u : 1u;
    token.ack_raw_fell = Iwdg::busy(IWDG_SR_EWU) ? 0u : 1u;   // the update crossed
    token.ewif_us_2 = 0;
    // A second EWIF before the reset would mean the acknowledgement
    // refreshed (49.6 says an EWCR write does); without a refresh the
    // counter goes on down to its end, 0x400 periods after the first EWIF.
    for (;;) {
        const uint32_t now_us = (CycleCounter::now() - t_ack) / cycles_per_us;
        token.elapsed_us = now_us;
        if (token.ewif_us_2 == 0u && Iwdg::flag()) {
            token.ewif_us_2 = now_us;
        }
    }
}

[[noreturn]] void leg_wwdg_window() {
    bank(3);
    print(serial, "  leg 3: the WWDG with W = 0x50, started, refreshed at once (counter 0x7F) ...", crlf);
    declare();
    Reset::clear_flags();
    Wwdg::bus_clock(true);
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x50});
    Wwdg::start(0x7F);
    Wwdg::refresh(0x7F);
    count_until_reset(CycleCounter::now());
}

volatile uint32_t wwdg_t0 = 0;

[[noreturn]] void leg_wwdg_timeout() {
    bank(4);
    print(serial, "  leg 4: the WWDG at /128 with the early interrupt, never refreshed ...", crlf);
    declare();
    Reset::clear_flags();
    token.ewi_fired = 0;
    token.ewi_us = 0;
    Wwdg::bus_clock(true);
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div128, .window = 0x7F, .early_wakeup = true});
    Wwdg::clear_flag();
    Nvic::enable(Wwdg::irq());
    wwdg_t0 = CycleCounter::now();
    Wwdg::start(0x7F);
    count_until_reset(wwdg_t0);
}

[[noreturn]] void leg_panic() {
    bank(5);
    print(serial, "  leg 5: panic(assert_failed, 0x5A) through ResetReporter ...", crlf);
    declare();
    Reset::clear_flags();
    panic<P, ResetReporter>(PanicCode::assert_failed, 0x5A);
}

[[noreturn]] void leg_fault() {
    bank(6);
    token.cfsr = 0;
    token.hfsr = 0;
    print(serial, "  leg 6: an undefined instruction, the UsageFault disabled: HardFault ...", crlf);
    declare();
    Reset::clear_flags();
    (void)take_panic_record<P>();
    __builtin_trap();
}

[[noreturn]] void leg_iwdg_force() {
    bank(7);
    print(serial, "  leg 7: Iwdg::force_reset() timed ...", crlf);
    declare();
    Reset::clear_flags();
    const uint32_t t0 = CycleCounter::now();
    Iwdg::force_reset();
    count_until_reset(t0);
}

[[noreturn]] void leg_wwdg_force() {
    bank(8);
    print(serial, "  leg 8: Wwdg::force_reset() timed ...", crlf);
    declare();
    Reset::clear_flags();
    Wwdg::bus_clock(true);
    const uint32_t t0 = CycleCounter::now();
    Wwdg::force_reset();
    count_until_reset(t0);
}

/// Leg 9's timing: /4 and RL 0x7FF as leg 2, the window at 0x400 - a
/// refresh is legal only while the counter, counting DOWN, is at most WIN
/// and above 1 (49.4.4), so from 0x3FF periods after a reload to RL until
/// its 0x7FF-th. arm() with a window issues no closing refresh: the
/// counter's start is the reload the WINR write's change gives it, and the
/// leg judges that it is RL - from start()'s 0xFFF the refresh at 0x600
/// periods would find the counter at 0x9FF, above the window, a reset.
constexpr IwdgConfig leg_window{.prescaler = IwdgPrescaler::div4, .reload = 0x7FF, .window = 0x400};

[[noreturn]] void leg_iwdg_window() {
    bank(9);
    token.stage = 0;
    Rcc::lsi_enable(true);
    (void)wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 2000);
    const uint32_t c = LseRuler::cycles_over(2048, SysTickClock::lsi);
    token.lsi_hz = c != 0u ? static_cast<uint32_t>((2048ULL * SysClock::hz) / c) : 0u;
    // 0x600 periods of LSI / 4 at the rate just weighed: from RL the
    // counter then stands at 0x1FF, inside the window with 0x200 periods
    // (63 ms at 32 kHz) of margin to its opening (0x3FF periods) and to
    // the time-out (0x800), against a weighing good to a period.
    const uint32_t lsi = token.lsi_hz != 0u ? token.lsi_hz : 32'000u;
    const uint32_t in_window_cycles = static_cast<uint32_t>((0x600ULL * 4u * SysClock::hz) / lsi);
    print(serial, "  leg 9: LSI ", token.lsi_hz, " Hz; the IWDG at /4, RL 0x7FF, WIN 0x400: a refresh at 0x600 "
          "periods, then one above the window ...", crlf);
    declare();
    InterruptGuard g;
    Reset::clear_flags();
    (void)Iwdg::arm(leg_window);   // no closing refresh with a window (reset.hpp)
    const uint32_t t_armed = CycleCounter::now();
    while (CycleCounter::now() - t_armed < in_window_cycles) {
    }
    Iwdg::refresh();   // inside the window: taken, the counter back at RL
    token.ewif_us_1 = (CycleCounter::now() - t_armed) / cycles_per_us;
    token.stage = 1;
    // The reload lands within TDRefresh, 2 Tk + Tp = 6 LSI periods at /4
    // (table 546), 204 us at the 29.4 kHz floor; 500 us later the counter
    // is a few periods under RL = 0x7FF, far above WIN.
    spin_us<Ruler>(500);
    token.stage = 2;
    const uint32_t t_early = CycleCounter::now();
    Iwdg::refresh();   // above the window: a reset
    count_until_reset(t_early);
}

/// Leg 10's IWDG: the same /4 and RL 0x7FF, no window - 2048 periods,
/// 279 ms at the 29.4 kHz floor.
[[noreturn]] void leg_iwdg_software() {
    bank(10);
    print(serial, "  leg 10: the IWDG armed (2048 periods of LSI / 4), then Reset::software() ...", crlf);
    declare();
    Reset::clear_flags();
    token.running_at_arm = Iwdg::arm(leg_iwdg) && Iwdg::running() ? 1u : 0u;
    Reset::software();
}

/// The first address past the SRAM, SRAM3's end (stm32h5/device_tables.hpp:
/// 0x200A_0000 on the H562/H563, 0x2004_4000 on the H523): from there to
/// 0x2FFF_FFFF is a gap in RM0481's memory map (2.3.2, figure 2), which the
/// bus matrix answers with an error.
constexpr uintptr_t past_sram = sram3_base + sram3_bytes;
/// An address in the peripheral region, 0x4000_0000 .. 0x5FFF_FFFF, which
/// the default memory map marks execute-never (ARMv8-M, PM0264 2.2's
/// table of the memory regions): a branch there faults on the fetch.
constexpr uintptr_t xn_code = 0x4000'0000u;
volatile int32_t zero_divisor = 0;
volatile int32_t quotient = 0;

/// The three fault legs: the fault enabled alone, taken at its vector,
/// whose body banks the status and resets through hard_fault_reset().
[[noreturn]] void leg_fault_at_vector(uint8_t leg) {
    bank(leg);
    token.cfsr = 0;
    token.hfsr = 0;
    token.fault_address = 0;
    token.vector = 0;
    print(serial, "  leg ", leg, leg == 11 ? ": MemManage enabled, a branch into the peripheral region ..."
                              : leg == 12 ? ": BusFault enabled, a load past the SRAM ..."
                                          : ": UsageFault enabled, a divide by zero under DIV_0_TRP ...", crlf);
    declare();
    Reset::clear_flags();
    (void)take_panic_record<P>();
    (void)Faults::take();
    if (leg == 11) {
        Faults::enable(true, false, false);
        __DSB();
        __ISB();
        reinterpret_cast<void (*)()>(xn_code | 1u)();   // the Thumb bit set: a fetch, not a state change
    } else if (leg == 12) {
        Faults::enable(false, true, false);
        __DSB();
        __ISB();
        quotient = static_cast<int32_t>(*reinterpret_cast<volatile uint32_t*>(past_sram));
    } else {
        Faults::enable(false, false, true);
        Faults::divide_by_zero_trap(true);
        __DSB();
        __ISB();
        quotient = 100 / zero_divisor;
    }
    // No fault came: the next boot finds no software reset and no record.
    token.vector = 0xFF;
    Reset::software();
}

void ti_resets() {
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    token.elapsed_us = 0;
    leg_software();
}

bool only(uint32_t want) { return (boot_flags & ResetFlag::all) == want; }

void ti_resume() {
    bench.resume_letter('i', token.pass, token.fail);
    const uint8_t leg = token.leg;
    print(serial, crlf, "i (continued after reset ", leg, " of 13): flags ");
    print_flags(boot_flags);
    print(serial, ", ONF at boot ", boot_iwdg_running, crlf);
    // The landing words (the linker script's): printed, not judged -
    // anything but 0 is a write the program did not make.
    print(serial, "  the landing words: ", hex(landing_at_boot[0]), " ", hex(landing_at_boot[1]), crlf);
    bench.verdict("the token crossed the reset intact", token.canary == token_canary);
    // Reset::boot_cause()'s map (reset.hpp): a watchdog's flag reads
    // `watchdog`, SFTRSTF `software` - the panic's and the faults' resets
    // are hard_fault_reset()'s software ones - each warm.
    const bool by_watchdog = leg == 2 || leg == 3 || leg == 4 || leg == 7 || leg == 8 || leg == 9;
    const BootCause cause = Reset::boot_cause();
    bench.verdict(by_watchdog ? "boot_cause() reads watchdog, warm" : "boot_cause() reads software, warm",
                  cause == (by_watchdog ? BootCause::watchdog : BootCause::software) && !cold(cause));

    if (leg == 1) {
        bench.verdict("a software reset raises SFTRSTF and PINRSTF and nothing else (table 118 row 4)",
                      only(ResetFlag::software | ResetFlag::pin));
        leg_iwdg_timeout();
    }
    if (leg == 2) {
        const uint32_t lsi = token.lsi_hz;
        // The early interrupt: from the reload to the counter at EWIT - 1,
        // RL - EWIT + 1 = 0x400 periods of LSI / 4; the time-out, RL + 1 =
        // 0x800 periods from the reload (the acknowledgement does not
        // refresh), plus up to 2 periods for the reload's own crossing
        // (table 546: TDRefresh at most 2 Tk + Tp) and minus one period for
        // the prescaler's phase. The LSI was weighed against the crystal a
        // moment before; its drift over a quarter of a second is far below
        // the one-period quantization (125 us at /4, 32 kHz).
        const uint32_t period_us = lsi != 0u ? (4'000'000u + lsi / 2u) / lsi : 0u;
        const uint32_t ewi_nominal = lsi != 0u ? static_cast<uint32_t>(0x400ULL * 4'000'000u / lsi) : 0u;
        const uint32_t out_nominal = lsi != 0u ? static_cast<uint32_t>(0x800ULL * 4'000'000u / lsi) : 0u;
        print(serial, "  LSI ", lsi, " Hz, period ", period_us, " us; ONF at arm ", token.running_at_arm,
              "; EWIF after ", token.ewif_us_1, " us (", ewi_nominal, " nominal); acknowledge() (no key): flag ",
              token.ack_fell ? "fell" : "stood", ", EWU ", token.ack_raw_fell ? "crossed" : "stood",
              "; second EWIF ", token.ewif_us_2, " us after it; reset ", token.elapsed_us,
              " us after it (", out_nominal, " nominal)", crlf);
        bench.verdict("an IWDG time-out raises IWDGRSTF and PINRSTF (table 118 row 6)",
                      only(ResetFlag::independent_watchdog | ResetFlag::pin));
        bench.verdict("ONF rose at arm() and the reset put the watchdog away (ONF 0 at this boot)",
                      token.running_at_arm == 1u && !boot_iwdg_running);
        bench.verdict("EWIF 0x400 periods after the reload, within a period and the crossing",
                      token.ewif_us_1 + period_us >= ewi_nominal && token.ewif_us_1 <= ewi_nominal + 3u * period_us);
        bench.verdict("acknowledge(), a keyless EWIC store, lowers EWIF", token.ack_fell == 1u);
        bench.verdict("the keyless acknowledgement does not refresh: no second EWIF before the reset",
                      token.ewif_us_2 == 0u);
        // The reset: RL + 1 = 0x800 periods from the reload, the first
        // EWIF at 0x400 of them, so 0x400 periods after the first EWIF
        // (the acknowledgement follows it within a poll turn), less one
        // period for the prescaler's phase and plus two for the reload's
        // crossing (table 546).
        bench.verdict("the reset 0x400 periods after the acknowledgement, within a period and the crossing",
                      token.elapsed_us + period_us >= ewi_nominal && token.elapsed_us <= ewi_nominal + 3u * period_us);
        (void)out_nominal;
        leg_wwdg_window();
    }
    if (leg == 3) {
        print(serial, "  the CPU ran ", token.elapsed_us, " us after the refresh", crlf);
        bench.verdict("a refresh above the window raises WWDGRSTF and PINRSTF (table 118 row 5)",
                      only(ResetFlag::window_watchdog | ResetFlag::pin));
        leg_wwdg_timeout();
    }
    if (leg == 4) {
        // 63 steps from 0x7F to 0x40 at /128: 63 x 524288 cycles = 132.1
        // ms; the reset one step later, 64 steps = 134.2 ms. The first step
        // falls anywhere in its period (50.4.4), so each is late by up to
        // one step less; the handler's entry adds well under 1 us.
        constexpr uint32_t step_us = 524'288u / cycles_per_us;   // 2097 us
        print(serial, "  early interrupt ", token.ewi_fired ? "ran" : "DID NOT RUN", " at T=", hex(token.ewi_counter),
              ", ", token.ewi_us, " us after start(); reset ", token.elapsed_us, " us after it", crlf);
        bench.verdict("a WWDG time-out raises WWDGRSTF and PINRSTF", only(ResetFlag::window_watchdog | ResetFlag::pin));
        bench.verdict("the early interrupt ran with the counter at 0x40 or the 0x3F after it",
                      token.ewi_fired == 1u && (token.ewi_counter == 0x40u || token.ewi_counter == 0x3Fu));
        bench.verdict("EWI 62..63 steps after start(), the reset 63..64",
                      token.ewi_us >= 62u * step_us && token.ewi_us <= 63u * step_us + 50u &&
                          token.elapsed_us >= 63u * step_us && token.elapsed_us <= 64u * step_us + 50u);
        leg_panic();
    }
    if (leg == 5) {
        bench.verdict("the panic left its record: assert_failed, context 0x5A",
                      boot_record && boot_record->code == static_cast<uint8_t>(PanicCode::assert_failed) &&
                          boot_record->context == 0x5Au);
        bench.verdict("and the reset was a software one", (boot_flags & ResetFlag::software) != 0u);
        leg_fault();
    }
    if (leg == 6) {
        print(serial, "  banked CFSR ", hex(token.cfsr), " HFSR ", hex(token.hfsr), crlf);
        bench.verdict("hard_fault_reset() left kernel_fault and reset by software",
                      boot_record && boot_record->code == static_cast<uint8_t>(PanicCode::kernel_fault) &&
                          (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the fault was an escalated UsageFault, UNDEFINSTR (PM0264 4.3.12, 4.3.13)",
                      (token.cfsr & SCB_CFSR_UNDEFINSTR_Msk) != 0u && (token.hfsr & SCB_HFSR_FORCED_Msk) != 0u);
        leg_iwdg_force();
    }
    if (leg == 7) {
        // WIN = 0 written and crossed (at most 6 LSI periods, table 546),
        // the refresh crossed (2 LSI periods + one prescaled period at the
        // prescaler in force, /4 out of reset), the reset one prescaled
        // period after it (figure 679): at most 6 + 2 + 4 + 4 = 16 LSI
        // periods, 545 us at the 29.4 kHz floor.
        print(serial, "  the CPU ran ", token.elapsed_us, " us after force_reset()", crlf);
        bench.verdict("Iwdg::force_reset() raises IWDGRSTF", only(ResetFlag::independent_watchdog | ResetFlag::pin));
        bench.verdict("within 16 LSI periods of the call (545 us)", token.elapsed_us <= 545u);
        leg_wwdg_force();
    }
    if (leg == 8) {
        print(serial, "  the CPU ran ", token.elapsed_us, " us after force_reset()", crlf);
        bench.verdict("Wwdg::force_reset() raises WWDGRSTF", only(ResetFlag::window_watchdog | ResetFlag::pin));
        bench.verdict("at once: under 10 us", token.elapsed_us < 10u);
        leg_iwdg_window();
    }
    if (leg == 9) {
        // The early refresh's reset: the refresh crosses in at most 2 Tk +
        // Tp (table 546; 6 LSI periods at /4), the reset follows one Tp
        // after the counter is compared (figure 679; 4 periods), and the
        // prescaler's phase adds up to one Tp more: 14 LSI periods, 476 us
        // at the 29.4 kHz floor (leg 7 measures this path behind WVU's
        // crossing at 514 us in all). An in-window refresh that had been
        // ignored would leave the counter inside the window, the second
        // refresh legal, and the reset 2048 periods later; a counter that
        // started from 0xFFF instead of RL would have reset the board at
        // the first refresh (stage 0).
        print(serial, "  the in-window refresh at ", token.ewif_us_1, " us after arm() (stage ", token.stage,
              "); the CPU ran ", token.elapsed_us, " us after the refresh above the window", crlf);
        bench.verdict("the IWDG reset the board (IWDGRSTF and PINRSTF)",
                      only(ResetFlag::independent_watchdog | ResetFlag::pin));
        bench.verdict("arm() with a window left the counter at RL: the refresh 0x600 periods later was inside "
                      "the window and taken (no reset at it: stage 2 reached)",
                      token.stage == 2u);
        bench.at_most("the refresh above the window reset within 14 LSI periods (476 us at 29.4 kHz)",
                      token.elapsed_us, 476u, "us");
        leg_iwdg_software();
    }
    if (leg == 10) {
        // RM0481 11.3.2: a system reset - a software reset is one - sets
        // every register to its reset value but RCC_RSR's flags and the
        // backup domain's, so the IWDG comes out of it stopped (ONF 0). A
        // watchdog the reset left running would end this boot within its
        // 279 ms; the letter waits 400 ms and reads ONF again.
        const bool onf_at_boot = boot_iwdg_running;
        spin_us<Ruler>(400'000);
        print(serial, "  ONF at arm ", token.running_at_arm, ", at this boot ", onf_at_boot, ", 400 ms later ",
              Iwdg::running(), crlf);
        bench.verdict("a software reset raises SFTRSTF and PINRSTF alone", only(ResetFlag::software | ResetFlag::pin));
        bench.verdict("the software reset stopped the running IWDG (ONF 1 at arm, 0 at this boot and 400 ms later, "
                      "RM0481 11.3.2)",
                      token.running_at_arm == 1u && !onf_at_boot && !Iwdg::running());
        leg_fault_at_vector(11);
    }
    if (leg >= 11 && leg <= 13) {
        const uint8_t want = static_cast<uint8_t>(leg - 10u);   // 1 MemManage, 2 BusFault, 3 UsageFault
        const uint32_t bit = leg == 11 ? SCB_CFSR_IACCVIOL_Msk
                             : leg == 12 ? (SCB_CFSR_PRECISERR_Msk | SCB_CFSR_BFARVALID_Msk)
                                         : SCB_CFSR_DIVBYZERO_Msk;
        print(serial, "  vector ", token.vector, " (", want, " expected), banked CFSR ", hex(token.cfsr), " HFSR ",
              hex(token.hfsr), " address ", hex(token.fault_address), crlf);
        bench.verdict(leg == 11 ? "MemManage taken at its own vector: IACCVIOL, not escalated"
                      : leg == 12 ? "BusFault taken at its own vector: PRECISERR, BFAR the address, not escalated"
                                  : "UsageFault taken at its own vector: DIVBYZERO, not escalated",
                      token.vector == want && (token.cfsr & bit) == bit && (token.hfsr & SCB_HFSR_FORCED_Msk) == 0u &&
                          (leg != 12 || token.fault_address == past_sram));
        bench.verdict("hard_fault_reset() at that vector left kernel_fault and reset by software",
                      boot_record && boot_record->code == static_cast<uint8_t>(PanicCode::kernel_fault) &&
                          only(ResetFlag::software | ResetFlag::pin));
        if (leg < 13) {
            leg_fault_at_vector(static_cast<uint8_t>(leg + 1u));
        }
        // The letter takes its own records: the one this boot found (leg
        // 13's, judged above) is consumed, and nothing is left behind for
        // the next run's clean-start verdict.
        boot_record.reset();
        bench.verdict("the letter leaves no panic record behind", !take_panic_record<P>().has_value());
        token.leg = 0;
        token.magic = 0;
        bench.end_letter();
        // A line after the tally: the probe's serial bridge has been seen
        // to hold back the end of the last line before a long silence.
        print(serial, "  (letter i closed)", crlf);
    }
}

// =============================================================================
// l, m - the landing probes (by name)
// =============================================================================
constexpr uint8_t landing_leg_l = 20;
constexpr uint8_t landing_leg_m = 21;
/// The stored word: the tag 0xA5 in the top byte, a 24-bit store count
/// below it - 16.7 million stores, more than either letter makes before
/// its reset (m's 134 ms at a few cycles a store is under 9 million).
constexpr uint32_t landing_tag = 0xA5000000u;

/// The store loop: one store a turn, the count advanced, until it reaches
/// `end` - a count the probes never reach, and the timing run's limit.
/// Four instructions (str, adds, cmp, bne); its period is measured, not
/// assumed (store_period_x100()).
[[gnu::noinline]] uint32_t store_loop(volatile uint32_t* target, uint32_t first, uint32_t end) {
    asm volatile(
        "1:\n\t"
        "str %0, [%1]\n\t"
        "adds %0, %0, #1\n\t"
        "cmp %0, %2\n\t"
        "bne 1b\n\t"
        : "+r"(first)
        : "r"(target), "r"(end)
        : "cc", "memory");
    return first;
}

/// The two phase pads: `turns` turns of a two- or three-instruction loop
/// (subs, bne; nop, subs, bne). The letter takes the one whose measured
/// period is coprime with the store loop's, so that N turns step the store
/// loop's phase against the reset through every residue of its period.
[[gnu::noinline]] void pad_a(uint32_t turns) {
    asm volatile(
        "1:\n\t"
        "subs %0, %0, #1\n\t"
        "bne 1b\n\t"
        : "+r"(turns)
        :
        : "cc");
}
[[gnu::noinline]] void pad_b(uint32_t turns) {
    asm volatile(
        "1:\n\t"
        "nop\n\t"
        "subs %0, %0, #1\n\t"
        "bne 1b\n\t"
        : "+r"(turns)
        :
        : "cc");
}

/// Periods in hundredths of a cycle, measured on the DWT with interrupts
/// masked, each loop run once to warm the cache first.
uint32_t store_period_x100() {
    volatile uint32_t* const t = &landing_target[62];
    (void)store_loop(t, 0, 100);
    const uint32_t c0 = CycleCounter::now();
    (void)store_loop(t, 0, 10'000);
    return (CycleCounter::now() - c0) / 100u;
}
template <void (*Pad)(uint32_t)>
uint32_t pad_period_x100() {
    Pad(100);
    const uint32_t c0 = CycleCounter::now();
    Pad(10'000);
    return (CycleCounter::now() - c0) / 100u;
}

constexpr uint32_t gcd(uint32_t a, uint32_t b) {
    while (b != 0u) {
        const uint32_t r = a % b;
        a = b;
        b = r;
    }
    return a;
}

/// One probe run. l: the WWDG at /8, no early interrupt, interrupts
/// masked - its reset 64 steps of 4096 x 8 PCLK cycles after start()
/// (50.4.5), 2 097 152 cycles of the core's clock at 250 MHz (PCLK is
/// HCLK), so the store loop's phase at the reset is fixed for a given N.
/// m: leg 4's setting - the WWDG at /128 with its early interrupt armed
/// and leg 4's handler, interrupts on (SysTick live) - so a pattern that
/// lands only in m points at the interrupt path, not the bus at the reset.
[[noreturn]] void landing_run(uint8_t variant) {
    if (sweep.magic != sweep_magic) {
        for (volatile SweepRow& r : sweep.row) {
            r.step = 0;
            r.runs = 0;
            r.hits = 0;
            r.phases = 0;
        }
        sweep.magic = sweep_magic;
    }
    volatile SweepRow& row = sweep.row[variant];
    bank(variant == 0u ? landing_leg_l : landing_leg_m);
    token.ewi_fired = 0;
    token.ewi_us = 0;
    uint32_t p_store = 0, p_a = 0, p_b = 0;
    {
        InterruptGuard g;
        p_store = store_period_x100();
        p_a = pad_period_x100<pad_a>();
        p_b = pad_period_x100<pad_b>();
    }
    const uint32_t ps = (p_store + 50u) / 100u;
    const uint32_t pa = (p_a + 50u) / 100u;
    const uint32_t pb = (p_b + 50u) / 100u;
    const bool use_a = ps != 0u && gcd(pa, ps) == 1u;
    const uint32_t pp = use_a ? pa : pb;
    const uint32_t n = row.step;
    // The phase this run sets, a residue of the store loop's period.
    const uint32_t residue = ps != 0u ? (n * pp) % ps : 0u;
    token.lsi_hz = residue;   // carried to the resumed half (no LSI in these letters)
    print(serial, "  the landing probe ", variant == 0u ? 'l' : 'm', ": the store loop ", p_store / 100u, ".",
          p_store % 100u / 10u, p_store % 10u, " cycles a turn, pad a ", p_a / 100u, ".", p_a % 100u / 10u,
          p_a % 10u, ", pad b ", p_b / 100u, ".", p_b % 100u / 10u, p_b % 10u, "; pad ", use_a ? 'a' : 'b',
          " (gcd ", gcd(pp, ps), "), step ", n, ", phase ", residue, " of ", ps, crlf);
    declare();
    Reset::clear_flags();
    for (volatile uint32_t& w : landing_target) {
        w = 0;
    }
    Wwdg::bus_clock(true);
    volatile uint32_t* const target = &landing_target[63];
    if (variant == 0u) {
        InterruptGuard g;
        (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x7F});
        Wwdg::clear_flag();
        Wwdg::start(0x7F);
        use_a ? pad_a(n + 1u) : pad_b(n + 1u);
        (void)store_loop(target, landing_tag, landing_tag - 1u);
    } else {
        (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div128, .window = 0x7F, .early_wakeup = true});
        Wwdg::clear_flag();
        Nvic::enable(Wwdg::irq());
        wwdg_t0 = CycleCounter::now();
        Wwdg::start(0x7F);
        use_a ? pad_a(n + 1u) : pad_b(n + 1u);
        (void)store_loop(target, landing_tag, landing_tag - 1u);
    }
    for (;;) {
    }
}

void tl_landing() { landing_run(0); }
void tm_landing() { landing_run(1); }

void landing_resume(uint8_t variant) {
    const char key = variant == 0u ? 'l' : 'm';
    bench.resume_letter(key, token.pass, token.fail);
    volatile SweepRow& row = sweep.row[variant];
    const uint32_t residue = token.lsi_hz;
    // main() zeroed the landing words at the previous boot: anything there
    // now was written across this reset.
    const bool hit = landing_at_boot[0] != 0u || landing_at_boot[1] != 0u;
    uint32_t strays = 0;
    for (uint32_t i = 0; i < 63u; ++i) {
        strays += landing_target[i] != 0u ? 1u : 0u;
    }
    row.runs = static_cast<uint16_t>(row.runs + 1u);
    row.hits = static_cast<uint16_t>(row.hits + (hit ? 1u : 0u));
    if (residue < 32u) {
        row.phases |= 1u << residue;
    }
    const uint32_t step = row.step;
    row.step = static_cast<uint8_t>((step + 1u) % 32u);
    const uint32_t last = landing_target[63];
    const uint32_t count = last & 0x00FFFFFFu;
    print(serial, crlf, key, " (continued after the reset): flags ");
    print_flags(boot_flags);
    print(serial, crlf, "  step ", step, ", phase ", residue, ": the landing words ", hex(landing_at_boot[0]), " ",
          hex(landing_at_boot[1]), hit ? " - A WRITE LANDED" : "", "; the target ", hex(last), " (store ", count,
          " of the loop when the reset fell); other target words written: ", strays, crlf);
    if (variant == 1u) {
        print(serial, "  the early interrupt ", token.ewi_fired ? "ran" : "DID NOT RUN", " at T=", hex(token.ewi_counter),
              ", ", token.ewi_us, " us after start()", crlf);
    }
    print(serial, "  the sweep ", key, ": ", row.runs, " runs, ", static_cast<uint32_t>(__builtin_popcount(row.phases)),
          " distinct phases covered, ", row.hits, " with a landing word written (a finding, not judged)", crlf);
    bench.verdict("the window watchdog reset the board (WWDGRSTF and PINRSTF)",
                  only(ResetFlag::window_watchdog | ResetFlag::pin));
    bench.verdict("the token crossed the reset intact (magic and canary)",
                  token.magic == token_magic && token.canary == token_canary);
    bench.verdict("the loop ran until the reset (the target holds the tag)", (last & 0xFF000000u) == landing_tag);
    if (variant == 1u) {
        bench.verdict("the early interrupt ran before the reset (leg 4's handler)", token.ewi_fired == 1u);
    }
    token.leg = 0;
    token.magic = 0;
    bench.end_letter();
    print(serial, "  (letter ", key, " closed)", crlf);
}

// =============================================================================
// k - a dead clock source waited for under a running watchdog (by name)
// =============================================================================
//
// THE STAGE: the LSE stopped and started again in digital bypass (LSEBYP and
// LSEEXT, Rcc::lse_enable_bypass()) with nothing driving OSC32_IN - the
// board's crystal sits on the pin and drives no digital clock, so LSERDY
// never rises - then RtcDomain::lse_wait_ready() at its default bound,
// 2 000 000 polls. A poll is a load of RCC_BDCR, the IWDG key's store and the
// loop's compare and branch: four cycles at the fewest, so the polls alone
// last 2e6 x 4 / 250 MHz = 32 ms or more.
// Leg 14: the IWDG at /4, RL 79, no window: 80 periods of LSI / 4, 9.5 to
// 10.9 ms over DS14258 table 47's 29.4..33.6 kHz. The wait, timed on the DWT,
// outlasting 10.9 ms - its longest period - was served; it answers not ready,
// and the watchdog, which nothing in software stops (RM0481 49.4.3), resets
// the part after it.
// Leg 15: the WWDG at /8, W = 0x50, started at T = 0x7F: a step is 4096 x 8
// PCLK1 cycles, 131 us at 250 MHz, so 0x7F to 0x3F is 64 steps, 8.4 ms, far
// under the polls' 32 ms. The windowed WWDG is not refreshed: the wait ends
// once T has fallen half the way to 0x40 - 0x5F from 0x7F, 32 steps, 4.2 ms,
// inside the polls' time - and the program then refreshes inside its window
// before leaving it to bite.
// Leg 16: the IWDG armed WITH A WINDOW (leg 9's configuration, its update
// waited for so that WINR reads what was written): no refresh can be placed,
// so the wait asks its source once and answers not ready at once - judged
// under 100 us, a few hundred cycles of register reads, against the polls'
// 32 ms - and the IWDG resets the part 0x800 periods after its arm (279 ms at
// the LSI's floor), never refreshed.
// Without stm32h5/watchdog_wait.hpp legs 14 and 15 reset inside the wait (no
// wait_done) and leg 16's wait lasts the polls out. Each leg banks what the
// wait did in the token before the reset; the next boot judges. Every resume
// puts the LSE back on its crystal.

constexpr uint8_t source_leg_first = 14;
constexpr uint8_t source_leg_last = 16;
/// Leg 14's IWDG: 80 periods of LSI / 4, 10.9 ms at the 29.4 kHz floor.
constexpr IwdgConfig source_iwdg{.prescaler = IwdgPrescaler::div4, .reload = 79};
constexpr uint32_t source_iwdg_longest_us = 10'900;

/// The LSE taken off its crystal and put in digital bypass with nothing on
/// the pin. False when the stage did not take.
bool lse_bypassed_dead() {
    RtcDomain::unlock(true);
    Rcc::lse_disable();
    const bool fell = wait_until<Ruler>([] { return !Rcc::lse_ready(); }, 10'000);
    const bool bypass = fell && Rcc::lse_enable_bypass();
    return bypass && Rcc::lse_mode() == LseMode::bypass_digital && !Rcc::lse_ready();
}

/// The LSE back on its crystal, as the boot found the board.
void lse_restore() {
    RtcDomain::unlock(true);
    Rcc::lse_disable();
    (void)wait_until<Ruler>([] { return !Rcc::lse_ready(); }, 10'000);
    (void)Rcc::lse_enable(LseDrive::medium_high);
}

/// The wait, timed, and banked.
void timed_lse_wait() {
    token.wait_done = 0;
    token.wait_answer = 0;
    token.wait_us = 0;
    const uint32_t t0 = CycleCounter::now();
    const bool ready = RtcDomain::lse_wait_ready();
    token.wait_us = (CycleCounter::now() - t0) / cycles_per_us;
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
}

[[noreturn]] void leg_source_iwdg() {
    bank(14);
    print(serial, "  leg 14: the IWDG at /4, RL 79 (9.5..10.9 ms), then the LSE's wait with nothing on "
          "OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    const bool armed = Iwdg::arm(source_iwdg);
    token.stage_ok = dead && armed ? 1u : 0u;
    timed_lse_wait();
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void leg_source_wwdg() {
    bank(15);
    token.wwdg_served = 0;
    print(serial, "  leg 15: the WWDG at /8, W = 0x50, from 0x7F (8.4 ms), then the LSE's wait with "
          "nothing on OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    Wwdg::bus_clock(true);
    const bool configured = Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x50});
    Wwdg::start(0x7F);
    token.stage_ok = dead && configured ? 1u : 0u;
    token.wwdg_t0 = Wwdg::counter();
    timed_lse_wait();
    token.wwdg_t_after = Wwdg::counter();
    // The program's own refresh, inside its window: T at or below 0x50,
    // 15 steps (2 ms) after the mark at the most.
    if (wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 10'000)) {
        Wwdg::refresh(0x7F);
        token.wwdg_served = Wwdg::counter() > 0x70u ? 1u : 0u;
    }
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void leg_source_iwdg_window() {
    bank(16);
    print(serial, "  leg 16: the IWDG at /4, RL 0x7FF, WIN 0x400, then the LSE's wait with nothing on "
          "OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    (void)Iwdg::arm(leg_window);
    // WINR and RLR read what was written once their update has crossed into
    // the LSI's domain: a few LSI periods (table 546), 1 ms is ample.
    const bool updated = wait_until<Ruler>([] { return !Iwdg::busy(); }, 1'000);
    token.stage_ok = dead && updated && Iwdg::running() ? 1u : 0u;
    timed_lse_wait();
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

void tk_sources() {
    bench.verdict("this boot names a reset source", (boot_flags & ResetFlag::all) != 0u);
    leg_source_iwdg();
}

/// Letter k after each of its resets.
void tk_resume() {
    bench.resume_letter('k', token.pass, token.fail);
    const uint8_t leg = token.leg;
    print(serial, crlf, "k (continued after reset ", static_cast<uint8_t>(leg - 13u), " of 3): flags ");
    print_flags(boot_flags);
    print(serial, crlf);
    lse_restore();
    bench.verdict("the token crossed the reset intact", token.canary == token_canary);
    bench.verdict("the stage: the watchdog armed and the LSE put in bypass with no clock", token.stage_ok != 0u);
    print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN", ", answering ",
          token.wait_answer != 0u ? "ready" : "not ready", ", after ", token.wait_us, " us", crlf);
    if (leg == 14) {
        bench.verdict("THE LSE'S WAIT RETURNED UNDER A RUNNING IWDG: the watchdog was served through a wait "
                      "longer than its longest period (10.9 ms), the reset came after",
                      token.wait_done != 0u && token.wait_us > source_iwdg_longest_us &&
                          only(ResetFlag::independent_watchdog | ResetFlag::pin));
        bench.verdict("and the wait answered not ready: the fallback is the caller's",
                      token.wait_done != 0u && token.wait_answer == 0u);
        leg_source_wwdg();
    }
    if (leg == 15) {
        // The mark the wait ends at is computed from the counter it read on
        // entry: token.wwdg_t0 or the step after it (a step is 32768 cycles;
        // the two reads are cycles apart). T0 0x7F gives 0x5F, 0x7E gives
        // 0x5F. The return is seen at the mark or a step under it: a poll
        // takes tens of cycles.
        const auto mark_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
        const uint8_t hi = mark_of(token.wwdg_t0);
        const uint8_t lo = static_cast<uint8_t>(mark_of(static_cast<uint8_t>(token.wwdg_t0 - 1u)) - 1u);
        print(serial, "  the wait returned at T = ", hex(token.wwdg_t_after), " (entered at ", hex(token.wwdg_t0),
              "; the mark ", hex(hi), "), the program's refresh ", token.wwdg_served != 0u ? "made" : "NOT made",
              crlf);
        bench.verdict("THE LSE'S WAIT RETURNED UNDER A WINDOWED WWDG, refreshing nothing: it ended at half the "
                      "counter's way to 0x40",
                      token.wait_done != 0u && token.wait_answer == 0u && token.wwdg_t_after <= hi &&
                          token.wwdg_t_after >= lo);
        bench.verdict("and the program served its own window after it; the reset came when it stopped",
                      token.wwdg_served != 0u && only(ResetFlag::window_watchdog | ResetFlag::pin));
        leg_source_iwdg_window();
    }
    if (leg == 16) {
        bench.verdict("THE LSE'S WAIT UNDER A WINDOWED IWDG answered not ready at once (under 100 us): no "
                      "refresh can be placed, so none was tried",
                      token.wait_done != 0u && token.wait_answer == 0u && token.wait_us < 100u);
        bench.verdict("and the IWDG, never refreshed, reset the part after it",
                      only(ResetFlag::independent_watchdog | ResetFlag::pin));
        token.leg = 0;
        token.magic = 0;
        bench.end_letter();
        print(serial, "  (letter k closed)", crlf);
    }
}

void banner() {
    print(serial, crlf, "test_stm32h5_reset - the reset flags, the IWDG, the WWDG (st_wwdg), the fault "
          "switches, the breadcrumb across a reset", crlf);
    bench.menu();
}

} // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

/// Leg 4's handler: the WWDG's early interrupt. It records and does NOT
/// refresh - the leg is the reset that follows.
extern "C" void WWDG_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    if (brio::Wwdg::isr()) {
        token.ewi_counter = brio::Wwdg::counter();
        token.ewi_us = (t - wwdg_t0) / cycles_per_us;
        token.ewi_fired = 1;
        brio::Nvic::disable(brio::Wwdg::irq());
    }
}

/// The fault legs' bodies: bank the core's status and the vector taken,
/// then the breadcrumb and the reset.
[[gnu::always_inline]] inline void bank_fault(uint8_t vector) {
    const brio::FaultRecord r = brio::Faults::read();
    token.cfsr = r.cfsr;
    token.hfsr = r.hfsr;
    token.fault_address = r.address;
    token.vector = vector;
    brio::hard_fault_reset<P>();
}
extern "C" void MemManage_Handler() { bank_fault(1); }
extern "C" void BusFault_Handler() { bank_fault(2); }
extern "C" void UsageFault_Handler() { bank_fault(3); }
/// Leg 6's handler (and any fault that escalates).
extern "C" void HardFault_Handler() { bank_fault(4); }

int main() {
    landing_at_boot[0] = __brio_landing_start[0];
    landing_at_boot[1] = __brio_landing_start[1];
    __brio_landing_start[0] = 0;
    __brio_landing_start[1] = 0;
    boot_record = brio::take_panic_record<P>();
    boot_flags = brio::Reset::take_flags();
    boot_iwdg_running = brio::Iwdg::running();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story", ta_boot);
    bench.letter('b', "the IWDG, never started", tb_iwdg_stopped);
    bench.letter('c', "the WWDG, never activated", tc_wwdg_idle);
    bench.letter('d', "the fault switches", td_faults);
    bench.letter('i', "THIRTEEN REAL RESETS (by name only)", ti_resets, false);
    bench.letter('k', "THREE MORE: a dead LSE waited for under the IWDG, a windowed WWDG and a windowed IWDG "
                 "(by name only)", tk_sources, false);
    bench.letter('l', "THE LANDING PROBE, one WWDG reset a run, the phase swept (by name only)", tl_landing,
                 false);
    bench.letter('m', "THE LANDING PROBE with leg 4's early interrupt and SysTick live (by name only)", tm_landing,
                 false);

    // A leg resumes only after the reset it declared: a token found after
    // a hang and a reflash that kept the RAM is dropped, and the first
    // letter run reports the hang.
    const bool source_leg = token.leg >= source_leg_first && token.leg <= source_leg_last;
    const char resumed_key = token.leg == landing_leg_l   ? 'l'
                             : token.leg == landing_leg_m ? 'm'
                             : source_leg                 ? 'k'
                                                          : 'i';
    if (token.magic == token_magic && token.leg != 0 && !bench.resumes(resumed_key)) {
        token.magic = 0;
        token.leg = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        if (token.leg == landing_leg_l) {
            landing_resume(0);
        } else if (token.leg == landing_leg_m) {
            landing_resume(1);
        } else if (source_leg) {
            tk_resume();
        } else {
            ti_resume();
        }
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " flags=", brio::hex(boot_flags),
                    " token magic=", brio::hex(token.magic), " canary=", brio::hex(token.canary), " leg=", token.leg,
                    " landing=", brio::hex(landing_at_boot[0]), " ", brio::hex(landing_at_boot[1]),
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
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
