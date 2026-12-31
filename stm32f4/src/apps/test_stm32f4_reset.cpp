// test_stm32f4_reset - the reference bench suite for the STM32F4's
// FAILING half: stm32f4/reset.hpp (the RCC's reset flags, the
// four fault vectors of this core, the panic breadcrumb across a real
// reset and the wait that serves a running watchdog). The two watchdogs
// themselves are judged by test_st_iwdg_v1 and test_st_wwdg_v1.
// The running half - the critical section, the timebase, delay_us, the
// clock tree - is test_stm32f4_platform's.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is the board's own serial bridge and
// every clock this suite measures is inside the chip.
//
// What is exercised, letter by letter:
//   a  the boot story: the reset flags read as the ACCUMULATING history
//      they are, the LSI witness and the two debug freeze bits a
//      debugger may have left standing
//   d  the four fault vectors WITHOUT FAULTING - the three configurable
//      faults' enables, the two CCR traps, the status registers
//
//   i  (by name only) SIX REAL RESETS. This letter reboots the board
//      once per leg and resumes from a .noinit token, so it is NOT in
//      `z`: `z` has to be one console session a tool can judge from a
//      single capture. Run it with
//          brio run <board> i --app test_stm32f4_reset
//                  --expect="fail" --timeout 120
//      Legs: a software reset; the IWDG's reset with the flags left
//      standing, so that they accumulate; the WWDG's with the flags
//      cleared first, so that they do not; a panic through
//      ResetReporter; a deliberate HardFault through
//      hard_fault_reset(); and a UsageFault with the fault enabled and
//      its record read.
//   j  (by name only) TWO MORE REAL RESETS, in the same .noinit token
//      and run the same way (`brio run <board> j --app test_stm32f4_reset
//      --expect="fail" --timeout 60`): a BusFault taken at its OWN
//      vector by a load from the first address past the SRAM; and an
//      unaligned word load turned into a UsageFault by UNALIGN_TRP.
//   k  (by name only) TWO MORE REAL RESETS, the same way (`brio run
//      <board> k --app test_stm32f4_reset --expect="fail" --timeout 60`):
//      the LSE's wait with no clock on its pin under a running IWDG, then
//      under a windowed WWDG - the wait must return, served or cut, and
//      the watchdog's reset come after it (the letter's own comment).
//
// NOTHING IN `z` STARTS A WATCHDOG: starting either is one-way in software
// (RM0090 21.3, 22.3). Letters i and k start them on legs that are about to
// be reset by them.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "kernel/panic.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/reset.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#if defined(STM32F411xE)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 25'000'000>;
#elif defined(STM32F429xx) || defined(STM32F469xx)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;
#else
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
#endif
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token letter i lives in
//
// INLINE, and in .noinit, for the two reasons the other strata's suites
// give: the section must survive the crt (the linker script marks
// .noinit NOLOAD and startup neither loads nor zeroes it), and gcc gives
// an inline variable with a section attribute a COMDAT group where a
// plain one gets none - the platform's own panic_record_ is a static
// inline member, so this must be inline too or the link fails with a
// section type conflict.
//
// Its magic word is not decoration: RM0090 promises nothing about SRAM
// across a reset, so every read of this object is guarded.
//
// VOLATILE, because its reader is the next boot, which the compiler does
// not see: a leg's last stores lie on a path that never returns (the
// loop the watchdog ends, the reset verb), or are overwritten before
// anything this boot reads them, and gcc may delete such stores to a
// plain object as dead - it deleted some of this suite's. A volatile
// object makes every store happen, in program order (kernel/platform.hpp,
// panic_record()).
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0xF429;
inline constexpr uint16_t token_canary = 0xC3A5;

struct Token {
    uint16_t magic;
    uint16_t canary;
    uint8_t leg;        ///< which reset we are waiting for (0 = none pending)
    uint8_t code;       ///< the PanicCode written before the reset
    uint8_t context;    ///< its context byte
    uint16_t pass;      ///< letter i's tally so far
    uint16_t fail;
    uint32_t flags_before;   ///< the flags standing when the leg started
    uint32_t fault_cfsr;     ///< legs 5, 6, 10 and 11: the wreck, read in the handler
    uint32_t fault_hfsr;
    uint32_t fault_address;
    uint8_t wait_done;       ///< legs 12 and 13: the LSE's wait returned before the reset
    uint8_t wait_answer;     ///< legs 12 and 13: what it answered (1 = ready)
    uint8_t stage_ok;        ///< legs 12 and 13: the watchdog armed and the LSE bypassed
    uint8_t wwdg_t0;         ///< leg 13: the counter as the wait was entered
    uint8_t wwdg_t_after;    ///< leg 13: the counter as the wait returned
    uint8_t wwdg_served;     ///< leg 13: the program's own refresh, inside its window, after it
    uint32_t wait_ms;        ///< leg 12: the kernel ticks the LSE's wait lasted
};
[[gnu::section(".noinit")]] inline volatile Token token;


namespace {

using namespace brio;

using P = Stm32f4Platform<>;

#if defined(STM32F429xx)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#elif defined(STM32F469xx)
constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
constexpr uint8_t console_instance = 3;
#elif defined(STM32F411xE)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#else
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
#endif

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

// What this boot was told, sampled once in main() before anything can
// disturb it.
uint32_t boot_flags = 0;
std::optional<PanicRecord> boot_record;
bool boot_lsi_on = false;        ///< LSION as the boot found it
bool boot_lsi_ready = false;     ///< LSIRDY as the boot found it
uint32_t boot_shcsr = 0;         ///< the three configurable faults' enables
uint32_t boot_ccr = 0;           ///< the two CCR traps, as the boot found them
FaultRecord boot_fault{};        ///< CFSR/HFSR as the boot found them

// ---------------------------------------------------------------------------
// The ruler: the DWT's cycle counter, started in main(); it counts with
// interrupts masked, and no letter here sleeps.
// ---------------------------------------------------------------------------
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);


/// Wait for the console to be physically empty. Called before anything
/// that reboots the board: a ring that still holds bytes loses them, and
/// a suite that loses its own last line is unreadable.
/// A wedged console (false after 200 ms) loses only the line before the
/// reset, so the answer is dropped.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

void print_flags(uint32_t f) {
    print(serial, hex(f));
    if (f & ResetFlag::low_power) print(serial, " LPWR");
    if (f & ResetFlag::window_watchdog) print(serial, " WWDG");
    if (f & ResetFlag::independent_watchdog) print(serial, " IWDG");
    if (f & ResetFlag::software) print(serial, " SFT");
    if (f & ResetFlag::power_on) print(serial, " POR");
    if (f & ResetFlag::pin) print(serial, " PIN");
    if (f & ResetFlag::brown_out) print(serial, " BOR");
    if ((f & ResetFlag::all) == 0u) print(serial, " (none)");
}

void report_boot() {
    print(serial, "  boot: RCC_CSR flags=");
    print_flags(boot_flags);
    print(serial, boot_record ? "; a panic record was pending" : "; no panic record",
          crlf);
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    report_boot();

    // A reset always leaves a trace: whatever brought the program here,
    // at least one of the seven bits stands. (An ST-LINK "reset run"
    // ends in SYSRESETREQ, so a freshly flashed board shows SFT too.)
    bench.verdict("this boot names at least one reset source",
                  (boot_flags & ResetFlag::all) != 0u);

    // READING IS NOT CLEARING. Nothing but RMVF (or a power reset) takes
    // these bits down - this is an ACCUMULATING history and not one
    // exclusive cause - so two reads in a row give the same answer, and
    // so does the sample main() took at boot. THIS LETTER NEVER WRITES
    // RMVF: it would be a one-way loss of the boot's own evidence, and
    // letter i proves the clearing on real resets (legs 2 and 3) where
    // the flags are made again a moment later.
    const uint32_t r1 = Reset::flags();
    const uint32_t r2 = Reset::flags();
    bench.verdict("the flags are unchanged by reading them", r1 == r2);
    bench.verdict("and they still hold what main() sampled at boot", r1 == boot_flags);
    bench.verdict("nothing left RMVF standing", (RCC->CSR & RCC_CSR_RMVF) == 0u);

    // PINRSTF is described as the pin's alone here (7.3.21), but the
    // NRST pad is driven low by the internal reset sources too - letter
    // i's first leg is where a SOFTWARE reset shows what it raises
    // beside SFTRSTF. Printed here, judged there.
    print(serial, "  pin_only(these flags)=", Reset::pin_only(boot_flags),
          " - PINRSTF names the pin only when it stands alone", crlf);
    bench.verdict("pin_only() is the predicate and not a bit: it is false for "
                  "any reading with a second flag in it",
                  Reset::pin_only(ResetFlag::pin) &&
                      !Reset::pin_only(ResetFlag::pin | ResetFlag::software));

    // THE LSI WITNESS, AND WHAT IT IS WORTH. A started IWDG forces the
    // LSI on and cannot be stopped (7.2.9), so LSIRDY standing with
    // LSION clear is the only sign this silicon offers that a watchdog
    // is running. THE OTHER CANDIDATE REQUESTOR DOES NOT SPOIL IT: this
    // board's backup domain - which no system reset touches - holds
    // RCC_BDCR with RTCEN set and RTCSEL naming the LSI, and LSIRDY is
    // clear all the same, so an RTC's standing select does not force the
    // oscillator on this family. Both halves are printed; the verdict is
    // that nothing is forcing it at this boot.
    const bool rtc_asks_lsi =
        (RCC->BDCR & RCC_BDCR_RTCEN) != 0u &&
        ((RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos) == 2u;
    print(serial, "  LSI  : LSION=", boot_lsi_on, " LSIRDY=", boot_lsi_ready,
          " RCC_BDCR=", hex(RCC->BDCR), " (the RTC domain ",
          rtc_asks_lsi ? "IS" : "is NOT", " asking for LSI)", crlf);
    bench.verdict("nothing forces the LSI at this boot - no watchdog is "
                  "running, and an RTC select that survives every system reset "
                  "does not raise LSIRDY by itself, which is what leaves "
                  "Iwdg::running() a usable witness here",
                  !boot_lsi_ready && !boot_lsi_on);

    // THE DEBUG FREEZE BITS. DBGMCU is at 0xE0042000, in the core's
    // private peripheral space: no bus-clock enable in front of it, so
    // reading it needs nothing but the read - which the IDCODE proves,
    // since this program opened no gate for it. What the two freeze bits
    // hold is the DEBUGGER's business (OpenOCD's stm32f4x.cfg sets them
    // at every attach and they survive every reset but a power-on), so
    // they are printed and not judged.
    print(serial, "  DBGMCU IDCODE=", hex(DBGMCU->IDCODE), " APB1FZ=",
          hex(DBGMCU->APB1FZ), ": DBG_IWDG_STOP=", Iwdg::debug_frozen(),
          " DBG_WWDG_STOP=", Wwdg::debug_frozen(),
          " (the debugger's bits; they freeze the counters only while the "
          "core is HALTED)", crlf);
    bench.verdict("the DBGMCU answers with no bus-clock enable of its own - "
                  "its IDCODE names this part",
                  (DBGMCU->IDCODE & 0xFFFu) != 0u);
}

// =============================================================================
// d - the fault vectors, without faulting
// =============================================================================
void td_faults() {
    print(serial, "  at boot: SHCSR=", hex(boot_shcsr), " CFSR=", hex(boot_fault.cfsr),
          " HFSR=", hex(boot_fault.hfsr), crlf);
    bench.verdict("the three configurable faults are DISABLED at reset, so "
                  "every fault escalates to HardFault until a program says "
                  "otherwise (PM0214 4.3.10)",
                  (boot_shcsr & (SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                                 SCB_SHCSR_USGFAULTENA_Msk)) == 0u);
    bench.verdict("and a clean boot's fault status is empty", boot_fault.empty());

    Faults::enable(true, true, true);
    const bool all_on = Faults::mem_enabled() && Faults::bus_enabled() && Faults::usage_enabled();
    Faults::enable(false, true, false);
    const bool bus_only = !Faults::mem_enabled() && Faults::bus_enabled() && !Faults::usage_enabled();
    Faults::enable(false, false, false);
    const bool all_off = !Faults::mem_enabled() && !Faults::bus_enabled() && !Faults::usage_enabled();
    print(serial, "  SHCSR after enable(1,1,1) / (0,1,0) / (0,0,0): ", all_on, " ",
          bus_only, " ", all_off, crlf);
    bench.verdict("the three enables are independent and both ways",
                  all_on && bus_only && all_off);

    const bool div_was = Faults::divide_by_zero_trap();
    const bool unalign_was = Faults::unaligned_trap();
    Faults::divide_by_zero_trap(true);
    Faults::unaligned_trap(true);
    const bool traps_on = Faults::divide_by_zero_trap() && Faults::unaligned_trap();
    Faults::divide_by_zero_trap(false);
    Faults::unaligned_trap(false);
    const bool traps_off = !Faults::divide_by_zero_trap() && !Faults::unaligned_trap();
    print(serial, "  CCR=", hex(SCB->CCR), " (DIV_0_TRP and UNALIGN_TRP were ",
          div_was, " and ", unalign_was, " at entry)", crlf);
    bench.verdict("the two CCR traps arm and disarm - a divide by zero and an "
                  "unaligned access are UsageFaults only when they are on",
                  traps_on && traps_off);
    Faults::divide_by_zero_trap(div_was);
    Faults::unaligned_trap(unalign_was);

    // The status registers, still with nothing having faulted: read is
    // non-destructive, clear takes down what stands, and the record's
    // predicates decode the words the core would have written.
    const FaultRecord r = Faults::read();
    Faults::clear();
    const FaultRecord after = Faults::read();
    bench.verdict("reading the fault status changes nothing and clearing it "
                  "leaves it empty",
                  r.empty() && after.empty() && !after.address_valid());
    bench.verdict("the record decodes the core's own bit positions",
                  FaultRecord{SCB_CFSR_DIVBYZERO_Msk, 0, 0}.usage_fault() &&
                      !FaultRecord{SCB_CFSR_DIVBYZERO_Msk, 0, 0}.mem_fault() &&
                      FaultRecord{0, SCB_HFSR_FORCED_Msk, 0}.escalated());

    // The boot state is restored: this letter must leave the board as
    // any other program would find it.
    bench.verdict("the letter leaves the three faults disabled, as the reset "
                  "left them",
                  (SCB->SHCSR & (SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                                 SCB_SHCSR_USGFAULTENA_Msk)) == 0u);
}

// =============================================================================
// i - six real resets (outside z: it reboots the board)
// =============================================================================

/// Bank a leg: what the next boot resumes it with.
void bank(uint8_t leg) {
    token.magic = token_magic;
    token.canary = token_canary;
    token.leg = leg;
    token.pass = bench.passed();
    token.fail = bench.failed();
    token.flags_before = Reset::flags();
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

/// Announce a leg, get the words out, and never come back.
[[noreturn]] void await_reset(const char* what) {
    print(serial, "  ", what, crlf);
    console_drain();
    for (;;) {
    }
}

/// Leg 1: the CPU's own SYSRESETREQ, with the flags cleared first so the
/// next boot sees exactly what this reset raises and nothing else.
[[noreturn]] void leg_software() {
    bank(1);
    print(serial, "  leg 1: Reset::software() with the flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Reset::software();
}

/// Leg 2: the IWDG's reset, the flags deliberately NOT cleared, so the
/// next boot is where the accumulation question is settled.
[[noreturn]] void leg_iwdg() {
    bank(2);
    print(serial, "  leg 2: Iwdg::force_reset(), flags left standing ...", crlf);
    declare();
    (void)Iwdg::force_reset();
    await_reset("(waiting for the watchdog)");
}

/// Leg 3: the WWDG's reset, with the flags cleared first, so the next
/// boot also proves RMVF really took the previous ones down.
[[noreturn]] void leg_wwdg() {
    bank(3);
    print(serial, "  leg 3: Wwdg::force_reset(), flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Wwdg::bus_clock(true);
    Wwdg::force_reset();
    await_reset("(waiting for the watchdog)");
}

/// Leg 4: panic() with the reporter that resets, so the breadcrumb has
/// to survive a system reset to be read at all.
[[noreturn]] void leg_panic() {
    token.code = static_cast<uint8_t>(PanicCode::assert_failed);
    token.context = 0x5A;
    bank(4);
    print(serial, "  leg 4: panic() through ResetReporter, flags cleared first ...",
          crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    panic<P, ResetReporter>(PanicCode::assert_failed, 0x5A);
}

/// Leg 5: a deliberate HardFault, caught by hard_fault_reset().
///
/// UDF, and it has to be UDF: the permanently-undefined instruction is
/// the one thing no compiler can turn into something legal. With the
/// three configurable faults disabled - the state every boot starts in -
/// it is a UsageFault that ESCALATES, so HFSR.FORCED must stand beside
/// UFSR.UNDEFINSTR in the record the handler banks.
[[noreturn]] void leg_fault() {
    token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
    token.context = 0x77;
    token.fault_cfsr = 0;
    token.fault_hfsr = 0;
    bank(5);
    print(serial, "  leg 5: UDF -> HardFault -> hard_fault_reset() ...", crlf);
    declare();
    __asm__ volatile("udf #0");
    await_reset("(the undefined instruction did not fault)");
}

/// Leg 6: the same wreck at ITS OWN VECTOR - a divide by zero with
/// DIV_0_TRP armed and UsageFault enabled, so the core takes
/// UsageFault_Handler instead of escalating.
volatile int32_t zero_divisor = 0;
volatile int32_t quotient = 0;

[[noreturn]] void leg_usage_fault() {
    token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
    token.context = 0x66;
    token.fault_cfsr = 0;
    token.fault_hfsr = 0;
    bank(6);
    print(serial, "  leg 6: a divide by zero with DIV_0_TRP and USGFAULTENA on "
          "-> UsageFault ...", crlf);
    declare();
    Faults::enable(false, false, true);
    Faults::divide_by_zero_trap(true);
    quotient = 100 / zero_divisor;
    await_reset("(the divide by zero did not fault)");
}

// =============================================================================
// j - two more real resets (outside z: it reboots the board)
// =============================================================================

/// The first address past the SRAM, from the linker script: the RAM
/// region is the whole of the part's contiguous SRAM on every part this
/// suite builds for (192, 128, 128 and 320 KB), and what lies after it
/// up to 0x3FFFFFFF is reserved in the memory map - an access there is
/// answered with a bus error by the matrix.
extern "C" uint32_t __stack_top[];

/// Leg 10: a BusFault at ITS OWN VECTOR - a word load from the first
/// address past the SRAM with BUSFAULTENA on. A load is a precise
/// access, so BFAR must hold that very address. If the load does not
/// fault the leg resets by software, and the missing record fails it.
[[noreturn]] void leg_bus_fault() {
    token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
    token.context = 0xB5;
    token.fault_cfsr = 0;
    token.fault_hfsr = 0;
    token.fault_address = 0;
    bank(10);
    print(serial, "  leg 10: a load from ", hex(reinterpret_cast<uint32_t>(__stack_top)),
          " (past the SRAM) with BUSFAULTENA on -> BusFault ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Faults::enable(false, true, false);
    quotient = static_cast<int32_t>(*reinterpret_cast<volatile uint32_t*>(__stack_top));
    print(serial, "  (the load did not fault)", crlf);
    console_drain();
    Reset::software();
}

/// Leg 11: an unaligned word load turned into a UsageFault by
/// UNALIGN_TRP. The instruction is written by hand: the compiler splits
/// any unaligned access it can see into byte loads, and an LDR is the
/// one that must reach the core. The address is the second byte of a
/// word, laundered through a volatile so nothing folds it.
volatile uint32_t aligned_word = 0x11223344u;
volatile uintptr_t odd_address = 0;

[[noreturn]] void leg_unaligned() {
    token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
    token.context = 0xA1;
    token.fault_cfsr = 0;
    token.fault_hfsr = 0;
    token.fault_address = 0;
    bank(11);
    print(serial, "  leg 11: an LDR from an odd address with UNALIGN_TRP and "
          "USGFAULTENA on -> UsageFault ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    odd_address = reinterpret_cast<uintptr_t>(&aligned_word) + 1u;
    const uintptr_t a = odd_address;
    Faults::enable(false, false, true);
    Faults::unaligned_trap(true);
    uint32_t v = 0;
    __asm__ volatile("ldr %0, [%1]" : "=r"(v) : "r"(a) : "memory");
    quotient = static_cast<int32_t>(v);
    Faults::unaligned_trap(false);
    print(serial, "  (the unaligned load did not fault)", crlf);
    console_drain();
    Reset::software();
}

// ---------------------------------------------------------------------------
// Letter k: a dead clock source waited for under a running watchdog.
//
// THE STAGE: the LSE in bypass with no clock on OSC32_IN - the board's
// crystal sits there and drives no digital clock, so LSERDY never rises -
// and RtcDomain::lse_wait_ready() at its default bound, 40 000 000 polls,
// seconds at 100 MHz (each poll a BDCR read and the watchdog's serve()).
// Leg 12: the IWDG at /32, reload 499 - 500 ms at 32 kHz, 340 to 940 ms
// over the LSI's 17..47 kHz (the datasheets', stm32f4/reset.hpp) - armed
// before the wait, which lasts longer than that even at the fewest cycles a
// poll takes (five: 40 000 000 x 5 at 100 MHz is 2 s). Leg 13:
// the WWDG at /8 with W = 0x50, started at T = 0x7F: a step is 4096 x 8
// PCLK1 cycles, 655 us at 50 MHz, so 0x7F to 0x3F is 64 steps, 42 ms.
// Without stm32f4/watchdog_wait.hpp the watchdog resets the part inside
// the wait, every run. With it: the IWDG is refreshed at every poll, the
// wait answers false and the watchdog - which nothing in software stops
// (RM0090 21.3, 22.6.1) - resets the part after it, the leg's declared
// reset; the windowed WWDG is not refreshed, the wait ends once T has
// fallen half the way to 0x40 - 0x5F from 0x7F - and the program then
// refreshes inside its window before leaving it to bite. Each leg banks
// what the wait did in the token before the reset; the next boot judges.
// Run by name: brio run <board> k --app test_stm32f4_reset --expect="fail"
// --timeout 60. Both legs restore the LSE (off, bypass off) at resume.
// ---------------------------------------------------------------------------

/// The LSE taken out of whatever ran it and put in bypass with nothing on
/// the pin. False when the backup domain would not let it (the stage).
bool lse_bypassed_dead() {
    if (!RtcDomain::unlock(true)) {
        return false;
    }
    RtcDomain::lse_enable(false);
    const bool fell = brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    const bool bypass = fell && RtcDomain::lse_bypass(true);
    RtcDomain::lse_enable(true);
    return bypass;
}

void lse_restore() {
    (void)RtcDomain::unlock(true);
    RtcDomain::lse_enable(false);
    (void)brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    (void)RtcDomain::lse_bypass(false);
}

[[noreturn]] void leg_lse_under_iwdg() {
    bank(12);
    token.wait_done = 0;
    token.wait_answer = 0;
    print(serial, "  leg 1: the IWDG at /32, reload 499 (340..940 ms), then the LSE's wait "
                  "with no clock on OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    const bool dead = lse_bypassed_dead();
    const bool armed = Iwdg::arm(IwdgConfig{IwdgPrescaler::div32, 499});
    token.stage_ok = dead && armed ? 1u : 0u;
    token.wait_ms = 0;
    const uint32_t t0 = Ticker::ticks();
    const bool ready = RtcDomain::lse_wait_ready();
    token.wait_ms = Ticker::ticks() - t0;
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void leg_lse_under_wwdg() {
    bank(13);
    token.wait_done = 0;
    token.wait_answer = 0;
    token.wwdg_served = 0;
    print(serial, "  leg 2: the WWDG at /8, W = 0x50, from 0x7F (42 ms), then the LSE's wait "
                  "with no clock on OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    const bool dead = lse_bypassed_dead();
    Wwdg::bus_clock(true);
    const bool configured = Wwdg::configure(WwdgConfig{WwdgPrescaler::div8, 0x50u, false});
    Wwdg::start(0x7Fu);
    token.stage_ok = dead && configured ? 1u : 0u;
    token.wwdg_t0 = Wwdg::counter();
    const bool ready = RtcDomain::lse_wait_ready();
    token.wwdg_t_after = Wwdg::counter();
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
    // The program's own refresh, inside its window: T at or below 0x50.
    if (brio::wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 50'000)) {
        Wwdg::refresh(0x7Fu);
        token.wwdg_served = Wwdg::counter() > 0x70u ? 1u : 0u;
    }
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

void tk_sources() {
    report_boot();
    bench.verdict("this boot names a reset source", (boot_flags & ResetFlag::all) != 0u);
    leg_lse_under_iwdg();
}

/// Letter k after each of its resets.
void tk_resume(uint8_t leg) {
    print(serial, crlf, "k (continued after reset ", static_cast<uint8_t>(leg - 11u), " of 2)", crlf);
    report_boot();
    lse_restore();
    bench.verdict("the stage: the watchdog armed and the LSE put in bypass", token.stage_ok != 0u);
    if (leg == 12) {
        print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN",
              ", answering ", token.wait_answer != 0u ? "ready" : "not ready", ", after ",
              token.wait_ms, " ms", crlf);
        // The wait outlasted the IWDG's longest period, 940 ms (/32, reload
        // 499, at the LSI's 17 kHz), so it was served: the polls alone are 2 s
        // at their fewest cycles, and the tick is the HSE's (1 ms, no error
        // to speak of against the LSI's).
        bench.verdict("THE LSE'S WAIT RETURNED UNDER A RUNNING IWDG: the watchdog was served "
                      "through a wait longer than its longest period (over 940 ms), the reset "
                      "came after",
                      token.wait_done != 0u && token.wait_ms > 940u &&
                          (boot_flags & ResetFlag::independent_watchdog) != 0u);
        bench.verdict("and the wait answered not ready: the fallback is the caller's",
                      token.wait_done != 0u && token.wait_answer == 0u);
        leg_lse_under_wwdg();
    }
    // leg 13. The floor the wait ends at is computed from the counter the
    // wait itself read on entry, token.wwdg_t0 or the step after it (a step
    // is 32768 PCLK1 cycles; the read and the wait's are cycles apart): T0
    // 0x7F gives 0x5F, 0x7E gives 0x5F. The return is seen at the floor or a
    // step under it: a poll takes tens of cycles.
    const auto floor_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
    const uint8_t hi = floor_of(token.wwdg_t0);
    const uint8_t lo = static_cast<uint8_t>(floor_of(static_cast<uint8_t>(token.wwdg_t0 - 1u)) - 1u);
    print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN", " at T = ",
          hex(token.wwdg_t_after), " (entered at ", hex(token.wwdg_t0), "; the mark ", hex(hi),
          "), the program's refresh ", token.wwdg_served != 0u ? "made" : "NOT made", crlf);
    bench.verdict("THE LSE'S WAIT RETURNED UNDER A WINDOWED WWDG, refreshing nothing: it ended "
                  "at half the counter's way to 0x40",
                  token.wait_done != 0u && token.wait_answer == 0u && token.wwdg_t_after <= hi &&
                      token.wwdg_t_after >= lo);
    bench.verdict("and the program served its own window after it; the reset came when it stopped",
                  token.wwdg_served != 0u && (boot_flags & ResetFlag::window_watchdog) != 0u);
    token.leg = 0;
    token.magic = 0;
    bench.end_letter();
}

void tj_resets() {
    report_boot();
    bench.verdict("this boot names a reset source", (boot_flags & ResetFlag::all) != 0u);
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    leg_bus_fault();
}

/// Letter j after each of its resets: judge the leg, start the next.
void tj_resume(uint8_t leg) {
    print(serial, crlf, "j (continued after reset ", static_cast<uint8_t>(leg - 9u),
          " of 2)", crlf);
    report_boot();
    // Every leg cleared the flags just before its reset, so it may show
    // its own flag and the PINRSTF every internal source raises (leg 1 of
    // letter i), and nothing else.
    const auto alone = [](uint32_t flag) {
        return (boot_flags & flag) != 0u &&
               (boot_flags & ~(flag | ResetFlag::pin)) == 0u;
    };

    if (leg == 10) {
        const FaultRecord r{token.fault_cfsr, token.fault_hfsr, token.fault_address};
        print(serial, "  the wreck as the handler read it: CFSR=", hex(r.cfsr),
              " HFSR=", hex(r.hfsr), " address=", hex(r.address), crlf);
        bench.verdict("a BusFault reaches its OWN vector when SHCSR enables it, "
                      "and hard_fault_reset() resets from there",
                      alone(ResetFlag::software));
        bench.verdict("the record says kernel_fault with this leg's context",
                      boot_record && boot_record->code == token.code &&
                          boot_record->context == token.context);
        bench.verdict("CFSR names a PRECISE data bus error with a valid BFAR "
                      "(BFSR.PRECISERR, BFSR.BFARVALID)",
                      r.bus_fault() && (r.cfsr & SCB_CFSR_PRECISERR_Msk) != 0u &&
                          r.address_valid());
        bench.verdict("and BFAR is the very address loaded: the first one past "
                      "the SRAM",
                      r.address == reinterpret_cast<uint32_t>(__stack_top));
        bench.verdict("nothing escalated (HFSR.FORCED clear), and the enable "
                      "did not survive the reset",
                      !r.escalated() &&
                          (boot_shcsr & SCB_SHCSR_BUSFAULTENA_Msk) == 0u);
        leg_unaligned();
    }

    // leg 11: the last boot.
    const FaultRecord r{token.fault_cfsr, token.fault_hfsr, token.fault_address};
    print(serial, "  the wreck as the handler read it: CFSR=", hex(r.cfsr),
          " HFSR=", hex(r.hfsr), " address=", hex(r.address), "; CCR at this boot=",
          hex(boot_ccr), crlf);
    bench.verdict("an unaligned LDR with UNALIGN_TRP on is a UsageFault at its "
                  "own vector, and the same body resets from there",
                  alone(ResetFlag::software));
    bench.verdict("the record says kernel_fault with this leg's context",
                  boot_record && boot_record->code == token.code &&
                      boot_record->context == token.context);
    bench.verdict("CFSR names the unaligned access (UFSR.UNALIGNED), with no "
                  "address (a UsageFault has none) and nothing escalated",
                  (r.cfsr & SCB_CFSR_UNALIGNED_Msk) != 0u && !r.address_valid() &&
                      !r.escalated());
    bench.verdict("the trap did not survive the reset: CCR's UNALIGN_TRP is "
                  "clear at this boot",
                  (boot_ccr & SCB_CCR_UNALIGN_TRP_Msk) == 0u);
    bench.verdict("the token crossed both resets intact",
                  token.magic == token_magic && token.canary == token_canary);

    token.leg = 0;
    token.magic = 0;
    boot_record.reset();   // judged: a second run in this boot starts clean
    bench.end_letter();
}

void ti_resets() {
    report_boot();
    bench.verdict("this boot names a reset source", (boot_flags & ResetFlag::all) != 0u);
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    leg_software();
}

/// Everything after a reset. Called from main() instead of the banner,
/// and it either starts the next leg (never returning) or closes the
/// letter.
void ti_resume() {
    const uint8_t leg = token.leg;
    bench.resume_letter(leg >= 12u ? 'k' : (leg >= 10u ? 'j' : 'i'), token.pass, token.fail);

    if (leg >= 12u) {
        tk_resume(leg);
        return;
    }
    if (leg >= 10u) {
        tj_resume(leg);
        return;
    }
    print(serial, crlf, "i (continued after reset ", leg, " of 6)", crlf);
    report_boot();

    if (leg == 1) {
        bench.verdict("Reset::software() resets the device and raises SFTRSTF",
                      (boot_flags & ResetFlag::software) != 0u);
        // WHAT A SOFTWARE RESET RAISES BESIDE ITS OWN BIT. 7.3.21
        // describes PINRSTF as the NRST pin's, but the pad is driven by
        // the internal sources too - this is the leg that shows what
        // this silicon really does, with the flags cleared a moment
        // before and the pin untouched.
        print(serial, "  a software reset raised: ");
        print_flags(boot_flags);
        print(serial, crlf);
        bench.verdict("PINRSTF is raised BY THE SOFTWARE RESET TOO - the NRST "
                      "pad is driven by the internal sources, so the bit names "
                      "the pin only when it stands alone",
                      (boot_flags & ResetFlag::pin) != 0u);
        bench.verdict("and nothing else came with them - no supply flag, no "
                      "watchdog",
                      (boot_flags & ~(ResetFlag::software | ResetFlag::pin)) == 0u);
        leg_iwdg();
    }

    if (leg == 2) {
        bench.verdict("Iwdg::force_reset() raises IWDGRSTF",
                      (boot_flags & ResetFlag::independent_watchdog) != 0u);

        // THE ACCUMULATION QUESTION, ANSWERED. This leg did not clear
        // the flags, so leg 1's SFTRSTF must still be standing beside
        // the new IWDGRSTF.
        print(serial, "  flags standing when the leg started: ");
        print_flags(token.flags_before);
        print(serial, crlf);
        bench.verdict("THE FLAGS ACCUMULATE: leg 1's SFTRSTF is still here "
                      "beside the new IWDGRSTF, because nothing wrote RMVF in "
                      "between (7.3.21 - a history, not a cause)",
                      (boot_flags & ResetFlag::software) != 0u &&
                          (boot_flags & ResetFlag::independent_watchdog) != 0u);

        leg_wwdg();
    }

    if (leg == 3) {
        bench.verdict("Wwdg::force_reset() raises WWDGRSTF",
                      (boot_flags & ResetFlag::window_watchdog) != 0u);
        bench.verdict("RMVF really took the earlier flags down: neither SFTRSTF "
                      "nor IWDGRSTF is standing",
                      (boot_flags &
                       (ResetFlag::software | ResetFlag::independent_watchdog)) == 0u);
        leg_panic();
    }

    if (leg == 4) {
        // NOTE what had to happen for this to work at all: panic() ends
        // in break_here(), which is BKPT, and with no debugger attached
        // that escalates into HardFault_Handler - so the reset here may
        // have come from ResetReporter or from hard_fault_reset(), and
        // either way the RECORD must still say what panic() reported.
        // That is why the fault body refuses to overwrite a valid one.
        bench.verdict("a panic through ResetReporter resets the device",
                      (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the breadcrumb survived the reset (SRAM is promised "
                      "nowhere, so this is a measurement)",
                      boot_record.has_value());
        bench.verdict("its code is the one panic() was given",
                      boot_record && boot_record->code == token.code);
        bench.verdict("its context byte came through untouched",
                      boot_record && boot_record->context == token.context);
        bench.verdict("a software reset and a watchdog reset are "
                      "DISTINGUISHABLE at the next boot",
                      (boot_flags & ResetFlag::watchdog) == 0u);
        leg_fault();
    }

    if (leg == 5) {
        const FaultRecord r{token.fault_cfsr, token.fault_hfsr, token.fault_address};
        print(serial, "  the wreck as the handler read it: CFSR=", hex(r.cfsr),
              " HFSR=", hex(r.hfsr), " address=", hex(r.address), crlf);
        bench.verdict("a HardFault reaches hard_fault_reset() and resets",
                      (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the record it left says kernel_fault",
                      boot_record && boot_record->code == token.code);
        bench.verdict("with the context byte the body was given",
                      boot_record && boot_record->context == token.context);
        bench.verdict("and the FAULT record says what the core saw: an "
                      "undefined instruction, ESCALATED to HardFault because "
                      "UsageFault was disabled (HFSR.FORCED)",
                      r.usage_fault() && (r.cfsr & SCB_CFSR_UNDEFINSTR_Msk) != 0u &&
                          r.escalated());
        leg_usage_fault();
    }

    if (leg == 6) {
        const FaultRecord r{token.fault_cfsr, token.fault_hfsr, token.fault_address};
        print(serial, "  the wreck as the handler read it: CFSR=", hex(r.cfsr),
              " HFSR=", hex(r.hfsr), " address=", hex(r.address), crlf);
        bench.verdict("a UsageFault reaches its OWN vector when SHCSR enables "
                      "it, and the same body resets from there",
                      (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the record says kernel_fault with this leg's context",
                      boot_record && boot_record->code == token.code &&
                          boot_record->context == token.context);
        bench.verdict("CFSR names the divide by zero (UFSR.DIVBYZERO), which "
                      "only DIV_0_TRP makes a fault at all",
                      (r.cfsr & SCB_CFSR_DIVBYZERO_Msk) != 0u);
        bench.verdict("and NOTHING escalated: an enabled configurable fault is "
                      "taken at its own vector, so HFSR.FORCED is clear",
                      !r.escalated());
        bench.verdict("the enables did not survive the reset: SHCSR is back at "
                      "its reset value",
                      (boot_shcsr & SCB_SHCSR_USGFAULTENA_Msk) == 0u);
    }

    bench.verdict("the token crossed all six resets intact",
                  token.magic == token_magic && token.canary == token_canary);

    token.leg = 0;
    token.magic = 0;
    boot_record.reset();   // judged: a second run in this boot starts clean
    bench.end_letter();
}

// =============================================================================
// The menu
// =============================================================================
void banner() {
    print(serial, crlf, "test_stm32f4_reset - the reset flags and the fault "
          "vectors (RM0090 7.3.21, PM0214 4.3), clk=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
//
// An unbound vector here is a SILENT death - the crt's default handler
// is a spin loop - so every line this suite can raise is bound.
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#endif

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

/// The whole point of stm32f4/reset.hpp's fault body: a crash becomes a
/// note the next boot can read, instead of a spin nobody sees. The
/// STATUS registers are read into the suite's own token first - the
/// driver owns no storage for them, by design - and then the body writes
/// the panic record and resets.
static void bank_fault_and_reset() {
    const brio::FaultRecord r = brio::Faults::take();
    if (token.magic == token_magic) {
        token.fault_cfsr = r.cfsr;
        token.fault_hfsr = r.hfsr;
        token.fault_address = r.address;
    }
    brio::hard_fault_reset<P>(token.context);
}

extern "C" void HardFault_Handler() { bank_fault_and_reset(); }
extern "C" void BusFault_Handler() { bank_fault_and_reset(); }
extern "C" void UsageFault_Handler() { bank_fault_and_reset(); }

int main() {
    // Sampled FIRST: the flags are not cleared by reading, but the panic
    // record is fetch-and-clear and must be taken exactly once.
    boot_flags = brio::Reset::flags();
    boot_record = brio::take_panic_record<P>();
    boot_lsi_on = brio::Rcc::lsi_enabled();
    boot_lsi_ready = brio::Rcc::lsi_ready();
    boot_shcsr = SCB->SHCSR;
    boot_ccr = SCB->CCR;
    boot_fault = brio::Faults::read();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    brio::enable_interrupts();

    bench.letter('a', "the boot story: the flags as the history they are", ta_boot);
    bench.letter('d', "the fault vectors, without faulting", td_faults);
    bench.letter('i', "SIX REAL RESETS (reboots the board)", ti_resets, false);
    bench.letter('j', "TWO MORE REAL RESETS: two faults at "
                 "their own vectors (reboots the board)", tj_resets, false);
    bench.letter('k', "TWO MORE: a dead LSE waited for under the IWDG, then under a windowed WWDG "
                 "(reboots the board)", tk_sources, false);

    // A pending token means a leg of letter i, j or k is waiting to be
    // judged: resume it instead of printing a banner nobody asked for -
    // only after the reset the leg declared, never after a hang and a
    // reflash that kept the RAM, which drops the token (the first letter
    // run then reports the hang).
    const bool pending = token.magic == token_magic && token.leg != 0;
    if (pending && !bench.resumes(token.leg >= 12u ? 'k' : (token.leg >= 10u ? 'j' : 'i'))) {
        token.magic = 0;
        token.leg = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        ti_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", " flags=",
                    brio::hex(boot_flags), brio::crlf);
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
