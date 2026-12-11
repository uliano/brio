// test_vx03_rubato_frame - the preemptive kernel's scheduler FRAME on the
// CH32V203 and the CH32V303, register by register: the two naked vector
// bodies and the thread-mode entry of qingke/schedule.hpp (scheduler_trap,
// scheduler_thread, scheduler_return) run over a STAND-IN for the kernel,
// whose activate() writes over every caller-saved integer register, so
// that what the request's round trip keeps is the bodies' doing alone.
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp).
// test_vx03_rubato runs the real kernel through the same bodies and shows
// that no register its dispatches and the interrupted code use is lost;
// this image asks the narrower question that suite cannot: are ALL sixteen
// registers the entry stores - x1, x5..x7, x10..x17, x28..x31, the set the
// hardware prologue saves - given back, and the stack pointer with them,
// whatever the scheduler does with them in between. The kernel is not
// here: Frame below has the members the bodies name (Platform, its
// ceiling, activate()) and nothing else, and the request is the
// platform's own, a store into PFIC_IPSR0's software-interrupt bit and a
// fence.i (qingke/schedule.hpp: on the V4B and the V4F no instruction
// retires behind the fence.i before the trap).
//
// BOTH PROLOGUES. The bodies differ with the hardware prologue
// (CH32VX03_HPE=ON, the presets' default: the MRET pops the sixteen the
// hardware pushed) and without it (OFF: the bodies' two scratch registers
// saved by hand in the block and below it). The image says which it was
// built with on its banner; the bench builds it both ways and runs it
// twice (a configure with -DCH32VX03_HPE=OFF beside the preset's).
//
// NOTHING TO WIRE, NOTHING LIT: the console is the probe's serial (USART1
// on PA9/PA10), and no other pad is configured.
//
// What is exercised, letter by letter:
//   a  THE FRAME: 64 trials, each loading sixteen patterns of its own into
//      the sixteen registers, making the request from thread mode, and
//      storing the sixteen after the return; the stand-in's activate()
//      writes over all of them and reads the base and the ceiling. Every
//      trial judged: one run of the stand-in, the base the ceiling held,
//      the ceiling 0 inside the run and back after it, all sixteen
//      patterns found again, the stack pointer as it was, MIE set again
//   b  THE EXIT'S SECOND REQUEST: the stand-in hands back a count one off
//      the platform's quiet-post count on its first run, so the exit pends
//      the software interrupt again before its MRET; the request is taken
//      over the interrupted code's first instruction and the stand-in runs
//      twice, the sixteen patterns and the stack pointer still whole
//
// build: boards = v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stddef.h>
#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/schedule.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/platform.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using P = Ch32vx03RubatoPlatform<>;
using SysClock = Clock<ClockSource::pll, 144'000'000>;
constexpr SysClock clock;

using Serial = Uart<1, P>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The pattern a register's slot `k` holds in trial `t`: distinct across
/// the sixteen and across trials, neither zero nor all ones, and never a
/// value the stand-in writes (0xC1Bxxxxx below).
constexpr uint32_t pattern(uint32_t t, uint32_t k) {
    return 0x5A000000UL ^ (t << 12) ^ (k << 4) ^ ((t * 0x9E37UL) & 0x0FFFUL) ^ 0x3u;
}
static_assert(pattern(0, 0) != pattern(0, 1) && pattern(1, 0) != pattern(0, 0));

/// The stand-in for the kernel: what the scheduler bodies name of their
/// Kernel - its Platform (whose ceiling the trap and the exit move) and
/// activate(base) - and nothing else.
struct Frame {
    using Platform = P;
    static inline volatile uint32_t runs = 0;
    static inline volatile uint8_t base_seen = 0;
    static inline volatile uint8_t ceiling_seen = 0xFF;
    /// Added to the count the next run hands back, then zeroed: letter b's
    /// moved count.
    static inline volatile uint8_t count_skew = 0;

    /// Called by scheduler_thread<Frame>() with MIE set, in thread mode.
    /// It writes over every caller-saved integer register - the ABI lets a
    /// called function do exactly that - and hands back the quiet-post
    /// count (plus the skew once), so the exit finds the count still and
    /// returns, or moved and pends again.
    [[gnu::noinline]] static Activation activate(uint8_t base) {
        runs = runs + 1u;
        base_seen = base;
        ceiling_seen = P::ceiling;
        __asm__ volatile(
            "li t0, 0xC1B00005\n\t" "li t1, 0xC1B00006\n\t" "li t2, 0xC1B00007\n\t"
            "li a1, 0xC1B00011\n\t" "li a2, 0xC1B00012\n\t" "li a3, 0xC1B00013\n\t"
            "li a4, 0xC1B00014\n\t" "li a5, 0xC1B00015\n\t" "li a6, 0xC1B00016\n\t"
            "li a7, 0xC1B00017\n\t" "li t3, 0xC1B0001C\n\t" "li t4, 0xC1B0001D\n\t"
            "li t5, 0xC1B0001E\n\t" "li t6, 0xC1B0001F\n\t" "li a0, 0xC1B00010\n\t"
            ::: "t0", "t1", "t2", "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "t3", "t4", "t5", "t6",
                "memory");
        const uint8_t count = static_cast<uint8_t>(quiet_posts<P> + count_skew);
        count_skew = 0;
        return {count, false};
    }
};

/// What one trial stores after the return: the sixteen registers in the
/// entry's order, the stack pointer, the stack pointer before the request
/// and mstatus.
struct FrameOut {
    uint32_t regs[16];
    uint32_t sp_after;
    uint32_t sp_before;
    uint32_t mstatus;
};
static_assert(offsetof(FrameOut, sp_after) == 64u && offsetof(FrameOut, mstatus) == 72u);

/// One trial, in assembly so that no compiler-made code stands between
/// the loads, the request and the stores: the sixteen loaded from `in`,
/// the request made (the store into PFIC_IPSR0, then fence.i - the
/// platform's own request_scheduler(), spelled out), and the sixteen, the
/// stack pointer and mstatus stored to `out`. s0..s4 hold the anchors and
/// are saved and given back, as the ABI asks of any function. Called from
/// thread mode with MIE set.
[[gnu::naked, gnu::noinline]] void frame_trial(const uint32_t* /*in, a0*/, FrameOut* /*out, a1*/,
                                               volatile uint32_t* /*ipsr, a2*/, uint32_t /*bit, a3*/) {
    __asm__ volatile(
        "addi sp, sp, -32\n\t"
        "sw ra, 28(sp)\n\t" "sw s0, 24(sp)\n\t" "sw s1, 20(sp)\n\t" "sw s2, 16(sp)\n\t"
        "sw s3, 12(sp)\n\t" "sw s4, 8(sp)\n\t"
        "mv s0, a0\n\t" "mv s1, a1\n\t" "mv s2, a2\n\t" "mv s3, a3\n\t" "mv s4, sp\n\t"
        "lw ra, 0(s0)\n\t"  "lw t0, 4(s0)\n\t"  "lw t1, 8(s0)\n\t"  "lw t2, 12(s0)\n\t"
        "lw a0, 16(s0)\n\t" "lw a1, 20(s0)\n\t" "lw a2, 24(s0)\n\t" "lw a3, 28(s0)\n\t"
        "lw a4, 32(s0)\n\t" "lw a5, 36(s0)\n\t" "lw a6, 40(s0)\n\t" "lw a7, 44(s0)\n\t"
        "lw t3, 48(s0)\n\t" "lw t4, 52(s0)\n\t" "lw t5, 56(s0)\n\t" "lw t6, 60(s0)\n\t"
        "sw s3, 0(s2)\n\t"   // the request: the software interrupt pended
        "fence.i\n\t"        // and nothing retires behind it before the trap
        "nop\n\t" "nop\n\t" "nop\n\t" "nop\n\t"
        "sw ra, 0(s1)\n\t"  "sw t0, 4(s1)\n\t"  "sw t1, 8(s1)\n\t"  "sw t2, 12(s1)\n\t"
        "sw a0, 16(s1)\n\t" "sw a1, 20(s1)\n\t" "sw a2, 24(s1)\n\t" "sw a3, 28(s1)\n\t"
        "sw a4, 32(s1)\n\t" "sw a5, 36(s1)\n\t" "sw a6, 40(s1)\n\t" "sw a7, 44(s1)\n\t"
        "sw t3, 48(s1)\n\t" "sw t4, 52(s1)\n\t" "sw t5, 56(s1)\n\t" "sw t6, 60(s1)\n\t"
        "sw sp, 64(s1)\n\t"
        "sw s4, 68(s1)\n\t"
        "csrr t0, mstatus\n\t"
        "sw t0, 72(s1)\n\t"
        "lw ra, 28(sp)\n\t" "lw s0, 24(sp)\n\t" "lw s1, 20(sp)\n\t" "lw s2, 16(sp)\n\t"
        "lw s3, 12(sp)\n\t" "lw s4, 8(sp)\n\t"
        "addi sp, sp, 32\n\t"
        "ret\n\t");
}

/// What one trial found.
struct TrialResult {
    uint32_t runs;
    uint8_t base;
    uint8_t ceiling_inside;
    uint8_t ceiling_after;
    uint8_t lost;          ///< registers whose pattern did not come back
    uint8_t first_lost;    ///< the first such slot, 16 when none
    bool sp_kept;
    bool mie;
};

TrialResult run_trial(uint32_t t, uint8_t skew) {
    uint32_t in[16];
    for (uint32_t k = 0; k < 16u; ++k) {
        in[k] = pattern(t, k);
    }
    FrameOut out{};
    // The ceiling the trap reads into the block: a value of the trial's
    // own, never 0 (what the trap stores) nor 255 (the loop's base).
    const uint8_t ceiling = static_cast<uint8_t>(1u + (t % 200u));
    P::ceiling = ceiling;
    Frame::count_skew = skew;
    Frame::ceiling_seen = 0xFF;
    const uint32_t runs0 = Frame::runs;
    frame_trial(in, &out, &pfic()->IPSR[0], 1UL << static_cast<uint8_t>(Irq::software));
    TrialResult r{};
    r.runs = Frame::runs - runs0;
    r.base = Frame::base_seen;
    r.ceiling_inside = Frame::ceiling_seen;
    r.ceiling_after = P::ceiling;
    r.first_lost = 16;
    for (uint8_t k = 0; k < 16u; ++k) {
        if (out.regs[k] != in[k]) {
            ++r.lost;
            if (r.first_lost == 16u) {
                r.first_lost = k;
            }
        }
    }
    r.sp_kept = out.sp_after == out.sp_before;
    r.mie = (out.mstatus & 8u) != 0u;
    P::ceiling = 255;
    return r;
}

constexpr const char* reg_names[16] = {"ra", "t0", "t1", "t2", "a0", "a1", "a2", "a3",
                                       "a4", "a5", "a6", "a7", "t3", "t4", "t5", "t6"};

void report(const char* what, uint32_t trials, uint32_t bad_runs, uint32_t bad_ceiling, uint32_t lost,
            uint8_t first_lost, uint32_t bad_sp, uint32_t bad_mie) {
    print(serial, "  ", what, ": ", trials, " trials - runs off ", bad_runs, ", base or ceiling off ", bad_ceiling,
          ", registers lost ", lost, first_lost < 16u ? " (first: " : "", first_lost < 16u ? reg_names[first_lost] : "",
          first_lost < 16u ? ")" : "", ", stack pointer moved ", bad_sp, ", MIE clear after ", bad_mie, crlf);
}

/// a: 64 trials, the stand-in run once each.
void ta_frame() {
    constexpr uint32_t trials = 64;
    uint32_t bad_runs = 0, bad_ceiling = 0, lost = 0, bad_sp = 0, bad_mie = 0;
    uint8_t first_lost = 16;
    for (uint32_t t = 0; t < trials; ++t) {
        const TrialResult r = run_trial(t, 0);
        const uint8_t ceiling = static_cast<uint8_t>(1u + (t % 200u));
        bad_runs += r.runs != 1u ? 1u : 0u;
        bad_ceiling += (r.base != ceiling || r.ceiling_inside != 0u || r.ceiling_after != ceiling) ? 1u : 0u;
        lost += r.lost;
        if (first_lost == 16u) {
            first_lost = r.first_lost;
        }
        bad_sp += r.sp_kept ? 0u : 1u;
        bad_mie += r.mie ? 0u : 1u;
    }
    report("the frame", trials, bad_runs, bad_ceiling, lost, first_lost, bad_sp, bad_mie);
    bench.verdict("every request ran the stand-in exactly once (the trap taken, the entry run, the exit taken)",
                  bad_runs == 0u);
    bench.verdict("the stand-in got the ceiling as base, read the ceiling 0 the trap stored, and the exit put the "
                  "base back",
                  bad_ceiling == 0u);
    bench.verdict("ALL SIXTEEN caller-saved registers came back with their patterns in every trial, over a "
                  "scheduler that wrote over each of them",
                  lost == 0u);
    bench.verdict("the stack pointer came back as it was, and MIE set again, in every trial",
                  bad_sp == 0u && bad_mie == 0u);
}

/// b: the exit's second request.
void tb_second_request() {
    constexpr uint32_t trials = 16;
    uint32_t bad_runs = 0, bad_ceiling = 0, lost = 0, bad_sp = 0, bad_mie = 0;
    uint8_t first_lost = 16;
    for (uint32_t t = 0; t < trials; ++t) {
        const TrialResult r = run_trial(1000u + t, 1);
        const uint8_t ceiling = static_cast<uint8_t>(1u + ((1000u + t) % 200u));
        bad_runs += r.runs != 2u ? 1u : 0u;
        bad_ceiling += (r.base != ceiling || r.ceiling_inside != 0u || r.ceiling_after != ceiling) ? 1u : 0u;
        lost += r.lost;
        if (first_lost == 16u) {
            first_lost = r.first_lost;
        }
        bad_sp += r.sp_kept ? 0u : 1u;
        bad_mie += r.mie ? 0u : 1u;
    }
    report("a count that moved", trials, bad_runs, bad_ceiling, lost, first_lost, bad_sp, bad_mie);
    bench.verdict("a count handed back one off the platform's made the exit pend again: the stand-in ran twice "
                  "per request, the second over the interrupted code's first instruction",
                  bad_runs == 0u);
    bench.verdict("and the second run saw the same base and the ceiling 0, the base back after it",
                  bad_ceiling == 0u);
    bench.verdict("ALL SIXTEEN registers, the stack pointer and MIE whole across the two runs",
                  lost == 0u && bad_sp == 0u && bad_mie == 0u);
}

void banner() {
    print(serial, crlf, "test_vx03_rubato_frame on ", device::part_name,
          " - the scheduler's frame over a stand-in kernel, built ",
#if defined(BRIO_CH32_HPE) && BRIO_CH32_HPE
          "with the hardware prologue (CH32VX03_HPE=ON)",
#else
          "without the hardware prologue (CH32VX03_HPE=OFF)",
#endif
          crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }
BRIO_CH32_SCHEDULER_VECTOR(software_handler) { brio::scheduler_trap<Frame>(); }
BRIO_CH32_SCHEDULER_VECTOR(ecall_m_handler) { brio::scheduler_return<Frame>(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::scheduler_init();
    brio::enable_interrupts();

    bench.letter('a', "the frame: sixteen patterns across a request, over a scheduler that writes every one",
                 ta_frame);
    bench.letter('b', "the exit's second request: a moved count, two runs, the frame still whole",
                 tb_second_request);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL144" : "FAILED", " tick=",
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
        bench.prompt();
    }
}
