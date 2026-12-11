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
//      of the reset its leg asked for.
//
// NOTHING IN z STARTS A WATCHDOG: both are one-way until a reset (RM0481
// 49.4.3, 50.4.3). Letter i starts both, on legs that are about to be
// reset by them.
//
// build: boards = h562rg,h562vg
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
// promises nothing about SRAM across a reset.
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x4855;   // "HU"
inline constexpr uint16_t token_canary = 0xC3A5;

struct Token {
    /// THE LANDING WORD, a word no leg relies on, first so that it is SRAM1's
    /// first word: the token is the first object of .noinit, which the
    /// linker script places at 0x2000_0000. The program writes it 0 at the
    /// letter's start and after each print; each resumed half and the boot
    /// line print it, so that a write across a reset the program did not
    /// make to SRAM1's first word shows here, not in the magic.
    uint32_t landing;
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
};

[[gnu::section(".noinit")]] inline Token token;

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
/// comes. THROUGH A VOLATILE POINTER: a store inside a loop that never
/// exits is one gcc may sink out of it.
[[noreturn]] void count_until_reset(uint32_t t_ref) {
    // Every store the leg made to the token is in memory before the loop:
    // a compiler barrier, since the loop never returns to commit them.
    __asm volatile("" ::: "memory");
    volatile uint32_t* const elapsed = &token.elapsed_us;
    for (;;) {
        *elapsed = (CycleCounter::now() - t_ref) / cycles_per_us;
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
    __asm volatile("" ::: "memory");   // the stores above reach the token before the endless loop
    volatile uint32_t* const second = &token.ewif_us_2;
    volatile uint32_t* const elapsed = &token.elapsed_us;
    for (;;) {
        const uint32_t now_us = (CycleCounter::now() - t_ack) / cycles_per_us;
        *elapsed = now_us;
        if (*second == 0u && Iwdg::flag()) {
            *second = now_us;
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
    // The stages through a volatile pointer: two stores to one field with
    // no read between them are one store to the compiler.
    volatile uint8_t* const stage = &token.stage;
    *stage = 0;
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
    *stage = 1;
    // The reload lands within TDRefresh, 2 Tk + Tp = 6 LSI periods at /4
    // (table 546), 204 us at the 29.4 kHz floor; 500 us later the counter
    // is a few periods under RL = 0x7FF, far above WIN.
    spin_us<Ruler>(500);
    *stage = 2;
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

/// The first address past the SRAM: SRAM3 ends at 0x2009_FFFF on the
/// H562/H563 and 0x200A_0000 .. 0x2FFF_FFFF is a gap in RM0481's memory
/// map (2.3.2, figure 2), which the bus matrix answers with an error.
constexpr uintptr_t past_sram = 0x200A'0000u;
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
    token.landing = 0;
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
    // The landing word (Token): printed, not judged - anything but 0 is a
    // write the program did not make.
    print(serial, "  the landing word: ", hex(token.landing), crlf);
    token.landing = 0;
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

    // A leg resumes only after the reset it declared: a token found after
    // a hang and a reflash that kept the RAM is dropped, and the first
    // letter run reports the hang.
    if (token.magic == token_magic && token.leg != 0 && !bench.resumes('i')) {
        token.magic = 0;
        token.leg = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        ti_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " flags=", brio::hex(boot_flags),
                    " token magic=", brio::hex(token.magic), " canary=", brio::hex(token.canary), " leg=", token.leg,
                    " landing=", brio::hex(token.landing),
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
