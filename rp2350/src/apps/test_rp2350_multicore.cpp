// test_rp2350_multicore - the reference bench suite for TWO KERNELS ON
// TWO CORES, ON EITHER INSTRUCTION SET: rp2350/multicore.hpp (the launch
// of core 1 through the bootrom's FIFO protocol, the SIO doorbell, core
// 1 back into the ROM through the power-on state machine),
// util/inbox.hpp (the bridge: send, the inbox, the bell-first drain, a
// crossing reply), the platform per core (Rp2350Platform<0> and <1>: two
// tickers, two breadcrumbs, the mispost check on the queues) and the
// kernel's two static checks behind them (design/kernel.md section 12).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// Every letter runs on both architectures and is judged the same way.
// Where a verdict must say something different of the two halves, its own
// text says it - which happens once here, in letter b: on the Cortex-M33
// half the two tickers are two SysTicks, core-private counters of clk_sys
// cycles; on the Hazard3 half they are two comparators against ONE shared
// microsecond counter, which is also this suite's ruler.
//
// NOTHING TO WIRE. The console is core 0's, UART0 through the Debug
// Probe's bridge on GP0/GP1; core 1 has no console here and speaks
// through the bridge only - which is the point: every fact about core 1
// below was carried by an event that crossed. A second console for core
// 1 is the chip's own USB CDC port, whose chapter is not written yet.
//
// THE PROGRAM. Core 0 runs the console loop and, letter by letter, one
// kernel of its own (`Tenuto<P0, Origin>` stepped by hand: init_all()
// and step(), the host tests' way). Core 1 is launched at boot into a
// real `Tenuto<P1, Echo, Beat>::run()`: Echo answers every Ping it is
// sent with a Pong sent back, halts on a Halt (a panic on core 1), Beat
// sends one Tick per millisecond of ITS ticker while told to. ONE bell
// vector name serves both cores and both architectures - `isr_sio_bell`,
// interrupt 26, core-local - and the one timebase vector ticks the
// ticker of the core that took it. The ruler is the platform timer, the
// microsecond counter both cores and both architectures share.
//
// THE FAULT VECTORS ARE DELIBERATELY NOT BOUND: letter g kills core 1
// with a panic, and what must happen then is that core 1 alone stops -
// the crt's weak handler spinning - while core 0 goes on reporting. An
// app that bound fault_reset() would reboot the chip instead.
//
// What is exercised, letter by letter:
//   a  the launch: core 1 came up on the bootrom's protocol after the
//      reset launch() begins with (its CPUID and the ruler's stamp
//      written by its entry, the time it all took), and the protocol
//      alone at a running core 1 is REFUSED within its bounded wait -
//      it is not in the ROM, and only the reset puts it there
//   b  two tickers: core 1's ticker advances at 1000 Hz against the
//      ruler, beside core 0's, each on its own counter
//   c  the round trip: 64 Pings one at a time, each Pong back in order,
//      the latency of a crossing and its return on the ruler
//   d  a burst at the inbox: 200 Pings in a row into an inbox of 16,
//      whatever a full one drops counted by the sender, every ACCEPTED
//      one answered in order, no Pong lost on the way back - and the
//      account that says where the rest went, which on this chip is the
//      receiving AO's own QUEUE and not the ring
//   e  both directions at once: core 1's Beat at 1 kHz on its own time
//      events into core 0's inbox while core 0 pumps Pings for a second
//      - the counts consistent, no mispost, no overflow on the return
//   f  the mispost: a post<Echo>() from core 0 - Echo's queue is core
//      1's - is refused and counted, the queue untouched; and its mirror,
//      a send<Origin>() from core 0 - Origin's own core - refused and
//      counted in the inbox's missends, the inbox untouched
//   g  core 1 dies and is brought back: a Halt sent, core 1's panic
//      breadcrumb read by core 0 from core 1's own record, core 1 put
//      back into the ROM through the power-on state machine and
//      launched again, answering Pings as before
//   h  saturation: as fast as the inbox takes them, the losses counted
//      where they happen and the two accounts balancing - a run bounded
//      by a COUNT, because an overflow counter is sixteen bits and
//      saturates, and a loss it could not count is a loss the account
//      cannot see
//   j  THE TWO CHANNELS ARE TWO: the bell's eight flags and their
//      acknowledge, the mailbox FIFO's depth MEASURED (the datasheet
//      says four in one place and eight in another), the launch refused
//      while the mailbox interrupt would eat its echoes - and a whole
//      relaunch with the bell interrupt left ENABLED, which is what the
//      doorbell buys over the RP2040's FIFO bell
//   k  CORE 1'S OWN CHANNELS: core 1 ringing its OWN bell; the mailbox
//      FIFO as a program's channel UNDER LOAD beside the bell - 4096
//      sequence words into core 1's FIFO vector while Pings cross the
//      inbox; and a pin's interrupt aimed at PROC 1 - edges on a free
//      pad core 0 drives, taken by core 1's vector and never core 0's
//
// build: boards = weact2350b,weact2350b-rv,weact2350a,weact2350a-rv
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "rp2350/clock.hpp"
#include "rp2350/core.hpp"
#include "rp2350/mtime.hpp"
#include "rp2350/multicore.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/platform.hpp"
#include "rp2350/ticker.hpp"
#include "rp2350/uart.hpp"
#include "util/inbox.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using SysClock = Clock<ClockSource::pll, 150'000'000UL>;
constexpr SysClock clock;
using P0 = Rp2350Platform<0>;
using P1 = Rp2350Platform<1>;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the platform timer's microsecond count (rp2350/mtime.hpp): one bus
/// read, the same on both architectures, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Mtime::micros(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);

const char* arch_name() {
    return core_kind == CoreKind::hazard3 ? "RISC-V Hazard3" : "Arm Cortex-M33";
}

// ---- the events that cross ----------------------------------------------------
struct Ping {
    uint16_t n;
};
struct Pong {
    uint16_t n;
};
struct Halt {
    uint8_t context;
};
struct Beating {
    bool on;
};
struct Tick {};
/// Letter k: a chore for core 1, and its report.
struct Chore {
    uint8_t what;
};
struct Chored {
    uint8_t what;
    uint32_t value;
};

/// Letter k's counts, kept by the vectors by the core that took them.
volatile uint32_t bells_on_core0 = 0;
volatile uint32_t bells_on_core1 = 0;
volatile uint32_t pin_edges_on_core0 = 0;
volatile uint32_t pin_edges_on_core1 = 0;
volatile uint32_t mailbox_words = 0;
volatile uint32_t mailbox_next = 0;
volatile uint32_t mailbox_out_of_order = 0;
volatile uint32_t fifo_entries0 = 0;
volatile uint32_t fifo_entries1 = 0;

// ---- core 0: the origin of every Ping, the home of every answer --------------
struct Origin : Fsm<Origin, Pong, Tick, Chored> {
    static inline EventQueue<Event, 32, P0> queue;
    static constexpr uint8_t inbox_depth = 16;

    static inline uint32_t pongs = 0;
    static inline uint16_t last_pong = 0;
    static inline bool in_order = true;
    static inline uint32_t last_pong_us = 0;
    static inline uint32_t ticks_seen = 0;
    static inline uint32_t chores = 0;
    static inline Chored last_chore{};

    static void reset_counts() {
        pongs = 0;
        last_pong = 0;
        in_order = true;
        ticks_seen = 0;
    }
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return match(
            e, [](Entry) { return handled(); },
            [](Pong p) {
                if (pongs != 0u && p.n != static_cast<uint16_t>(last_pong + 1u)) {
                    in_order = false;
                }
                last_pong = p.n;
                ++pongs;
                last_pong_us = Ruler::now();
                return handled();
            },
            [](Tick) {
                ++ticks_seen;
                return handled();
            },
            [](Chored c) {
                last_chore = c;
                ++chores;
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

// ---- core 1: the echo, and the metronome on core 1's own time -----------------
struct Echo : Fsm<Echo, Ping, Halt, Chore> {
    static inline EventQueue<Event, 32, P1> queue;
    static constexpr uint8_t inbox_depth = 16;
    static inline volatile uint32_t seen = 0;   // Pings dispatched, for core 0's account
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return match(
            e, [](Entry) { return handled(); },
            [](Ping p) {
                seen = seen + 1u;
                send<Origin>(Pong{p.n});
                return handled();
            },
            [](Halt h) {
                panic<P1>(PanicCode::assert_failed, h.context);
                return handled();
            },
            [](Chore c) {
                uint32_t value = 0;
                switch (c.what) {
                case 0:   // pins on: GP6's rising edge towards proc 1, the line in THIS core's controller
                    PinIrq::clear(6, pin_events(PinEvent::edge_high));
                    PinIrq::enable(6, pin_events(PinEvent::edge_high), PinIrqTarget::proc1);
                    Irq::enable(PinIrq::irq());
                    break;
                case 1:   // pins off
                    PinIrq::disable(6, pin_events(PinEvent::edge_high), PinIrqTarget::proc1);
                    Irq::disable(PinIrq::irq());
                    break;
                case 2:   // the mailbox's vector on, in THIS core's controller
                    mailbox_words = 0;
                    mailbox_next = 0;
                    mailbox_out_of_order = 0;
                    // What this core's FIFO_ST carried in: a sticky flag
                    // standing would assert the line with no data at all
                    // (3.1.5: VLD | ROE | WOF). The launch's ROE is cleared
                    // by Core1's entry shim; this letter judges that it is
                    // gone, and clears anything else before the line opens.
                    value = (SioMailbox::read_on_empty() ? 1u : 0u) | (SioMailbox::write_on_full() ? 2u : 0u) |
                            (SioMailbox::readable() ? 4u : 0u);
                    SioMailbox::clear_errors();
                    (void)SioMailbox::drain();
                    Irq::clear_pending(SioMailbox::irq());
                    Irq::enable(SioMailbox::irq());
                    break;
                case 3:   // off, the count reported
                    Irq::disable(SioMailbox::irq());
                    value = mailbox_words;
                    break;
                case 4: {   // this core's own bell, rung by this core
                    const uint32_t b = bells_on_core1;
                    SioDoorbell<1>::ring();
                    // The answer is dropped: the count goes back to core
                    // 0, whose verdict judges it (one entry).
                    (void)brio::wait_until<Ruler>([b] { return bells_on_core1 != b; }, 1'000u);
                    value = bells_on_core1 - b;
                    break;
                }
                default:
                    break;
                }
                send<Origin>(Chored{c.what, value});
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

struct Beat : Fsm<Beat, Beating, Tick> {
    static inline EventQueue<Event, 8, P1> queue;
    static inline TimeEvent<P1, Beat, Tick> metronome{Tick{}};
    static inline volatile uint32_t sent = 0;   // core 1 counts, core 0 subtracts
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return match(
            e, [](Entry) { return handled(); },
            [](Beating b) {
                if (b.on) {
                    metronome.arm_every(1);
                } else {
                    metronome.disarm();
                }
                return handled();
            },
            [](Tick) {
                send<Origin>(Tick{});
                sent = sent + 1u;
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

using K0 = Tenuto<P0, Origin>;
using K1 = Tenuto<P1, Echo, Beat>;
using Drain0 = Inboxes<Origin>;
using Drain1 = Inboxes<Echo, Beat>;

// What core 1's entry writes for core 0 to read: plain words, written
// once before anything else runs on core 1.
volatile uint32_t core1_cpuid = 0xFFu;
volatile uint32_t core1_started_us = 0;
volatile uint32_t core1_runs = 0;
volatile uint32_t core1_vectors = 0;
uint32_t launch_us = 0;
bool launch_ok = false;

/// A stack top of the suite's own, for the two letters that PROBE the
/// launch protocol at a core 1 that is running: protocol() writes its
/// sixteen-byte frame below whatever it is given before the first word
/// goes out, and core 1's real stack is in use.
alignas(16) uint32_t probe_stack[8];
uint32_t probe_stack_top() {
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(probe_stack + 8));
}

[[noreturn]] void core1_entry() {
    core1_cpuid = P1::core_id();
    core1_started_us = Ruler::now();
    core1_runs = core1_runs + 1u;
    core1_vectors = core_vector_base();   // what the shim adopted, read on core 1
    // Core 1's own timebase. On the Hazard3 half this restarts the tick
    // generator the shared microsecond counter rides on, so a span
    // measured across a launch is short by that restart - microseconds,
    // and the ruler stays monotonic.
    (void)CoreTicker<1>::init(clock);
    Drain1::enable();   // core 1's bell, in ITS controller
    enable_interrupts();
    K1::run();
}

/// The counters that only ever grow (a queue's overflows and misposts,
/// an inbox's overflows, Echo's seen), snapped at a letter's start so
/// the letter speaks in deltas.
struct Counts {
    uint16_t echo_q_over, echo_q_mis, beat_q_over, origin_q_over, origin_q_mis;
    uint16_t echo_in_over, origin_in_over, beat_in_over;
    uint32_t echo_seen;
    static Counts now() {
        return {Echo::queue.overflows(),   Echo::queue.misposts(),   Beat::queue.overflows(),
                Origin::queue.overflows(), Origin::queue.misposts(), Inbox<Echo>::overflows(),
                Inbox<Origin>::overflows(), Inbox<Beat>::overflows(), Echo::seen};
    }
    Counts since(const Counts& b) const {
        return {static_cast<uint16_t>(echo_q_over - b.echo_q_over),
                static_cast<uint16_t>(echo_q_mis - b.echo_q_mis),
                static_cast<uint16_t>(beat_q_over - b.beat_q_over),
                static_cast<uint16_t>(origin_q_over - b.origin_q_over),
                static_cast<uint16_t>(origin_q_mis - b.origin_q_mis),
                static_cast<uint16_t>(echo_in_over - b.echo_in_over),
                static_cast<uint16_t>(origin_in_over - b.origin_in_over),
                static_cast<uint16_t>(beat_in_over - b.beat_in_over),
                echo_seen - b.echo_seen};
    }
};

/// Serve core 0's kernel until `pongs` reaches `target` or `budget_us`
/// runs out (brio::wait_until on the ruler, a kernel step in each turn):
/// false on the time-out, which every caller judges or states.
bool serve_until(uint32_t target, uint32_t budget_us) {
    return brio::wait_until<Ruler>(
        [target] {
            if (Origin::pongs >= target) {
                return true;
            }
            (void)K0::step();
            return false;
        },
        budget_us);
}

/// Core 1 reset and launched again, WITH CORE 0'S BELL LEFT ENABLED: the
/// launch protocol is the mailbox FIFO's and the bell is another line
/// (rp2350/multicore.hpp), so nothing has to be masked around it. The
/// inboxes and core 1's queues are emptied because the AOs behind them
/// are about to start their lives over.
void relaunch_core1() {
    Inbox<Echo>::clear();
    Inbox<Beat>::clear();
    Inbox<Origin>::clear();
    while (Echo::queue.pop()) {
    }
    while (Beat::queue.pop()) {
    }
    core1_cpuid = 0xFFu;
    const uint32_t t0 = Ruler::now();
    launch_ok = Core1::launch(&core1_entry);
    launch_us = Ruler::now() - t0;
}

// =============================================================================
// a - the launch, and a second one refused
// =============================================================================
void ta_launch() {
    print(serial, "  core 1: launch ", launch_ok ? "completed" : "FAILED", " in ", launch_us,
          " us; its entry wrote CPUID ", core1_cpuid, ", started at t=", core1_started_us,
          " us, with its vector base at ", hex(core1_vectors), "; this core is ", P0::core_id(),
          " on ", arch_name(), crlf);
    bench.verdict("core 1 came up on the bootrom's protocol and wrote its CPUID",
                  launch_ok && core1_cpuid == 1u);
    bench.verdict("the entry shim ran on core 1: Core1::entered()", Core1::entered());
    bench.verdict("core 1's vector base is this core's - one table, two cores",
                  core1_vectors == core_vector_base() && core1_vectors != 0u);
    bench.verdict("this console runs on core 0", P0::core_id() == 0u && P0::on_own_core());
    bench.verdict("the launch took under 10 ms", launch_us < 10'000u);

    Origin::reset_counts();
    send<Echo>(Ping{1});
    bench.verdict("core 1's kernel answers a Ping before the second launch is tried",
                  serve_until(1, 20'000u));
    const uint32_t runs_before = core1_runs;
    const uint32_t started_before = core1_started_us;
    const uint32_t t0 = Ruler::now();
    // The protocol alone, no reset - and onto a stack of this suite's,
    // because core 1 is standing on its own.
    const bool again = Core1::protocol(&core1_entry, probe_stack_top());
    const uint32_t took = Ruler::now() - t0;
    print(serial, "  the protocol alone at the running core 1: ", again ? "ACCEPTED" : "refused",
          " after ", took, " us; core 1's entry stamp ", started_before, " -> ", core1_started_us,
          " (", core1_started_us == started_before ? "not re-run" : "RE-RUN", ", entry runs ",
          runs_before, " -> ", core1_runs, "); responses:");
    for (uint32_t i = 0; i < Core1::trace_count; ++i) {
        print(serial, " ", hex(Core1::trace[i]));
    }
    print(serial, crlf);
    bench.verdict("a running core 1 does not answer the protocol: refused within its bounded "
                  "wait (launch() resets it first, which is why it works at boot)",
                  !again && core1_runs == runs_before);
}

// =============================================================================
// b - two tickers
// =============================================================================
void tb_tickers() {
    const uint32_t c0 = CoreTicker<0>::ticks();
    const uint32_t c1 = CoreTicker<1>::ticks();
    brio::spin_us<Ruler>(500'000u);
    const uint32_t d0 = CoreTicker<0>::ticks() - c0;
    const uint32_t d1 = CoreTicker<1>::ticks() - c1;
    print(serial, "  over 500 ms of the ruler: core 0's ticker +", d0, ", core 1's +", d1,
          "; the two run on ",
          core_kind == CoreKind::hazard3
              ? "two comparators against the one shared microsecond counter"
              : "two SysTicks, each counting its own core's clk_sys",
          crlf);
    bench.verdict("core 1's ticker runs at 1000 Hz on its own counter, within 0.2 %",
                  d1 >= 499u && d1 <= 501u);
    bench.verdict("and core 0's beside it", d0 >= 499u && d0 <= 501u);

    // THE PROOF THAT THEY ARE TWO: stop this core's and watch the other
    // go on. pause() is the calling core's own - SysTick's interrupt
    // enable on one half, mie.MTIE on the other - so core 1's is
    // untouched by it. Core 0 has no time event running here, and the
    // console does not read the clock: 100 ms of stopped kernel time
    // costs this suite nothing.
    const uint32_t p0 = CoreTicker<0>::ticks();
    const uint32_t p1 = CoreTicker<1>::ticks();
    CoreTicker<0>::pause();
    brio::spin_us<Ruler>(100'000u);
    const uint32_t frozen = CoreTicker<0>::ticks() - p0;
    const uint32_t ran = CoreTicker<1>::ticks() - p1;
    CoreTicker<0>::resume();
    const uint32_t p2 = CoreTicker<0>::ticks();
    brio::spin_us<Ruler>(20'000u);
    const uint32_t again = CoreTicker<0>::ticks() - p2;
    print(serial, "  core 0's ticker paused for 100 ms of the ruler: it advanced ", frozen,
          " ticks, core 1's ", ran, "; after the resume core 0's advanced ", again,
          " in 20 ms", crlf);
    bench.verdict("they are two timebases and not one: core 0's stops where core 0 stops it "
                  "and core 1's runs on",
                  frozen == 0u && ran >= 99u && ran <= 101u);
    bench.verdict("and core 0's takes up again after the pause", again >= 19u && again <= 21u);
}

// =============================================================================
// c - the round trip
// =============================================================================
void tc_round_trip() {
    Origin::reset_counts();
    const Counts c0 = Counts::now();
    uint32_t lo = UINT32_MAX;
    uint32_t hi = 0;
    uint32_t sum = 0;
    bool all = true;
    for (uint16_t n = 1; n <= 64u; ++n) {
        const uint32_t t0 = Ruler::now();
        send<Echo>(Ping{n});
        if (!serve_until(n, 20'000u)) {
            all = false;
            break;
        }
        const uint32_t rt = Origin::last_pong_us - t0;
        lo = rt < lo ? rt : lo;
        hi = rt > hi ? rt : hi;
        sum += rt;
    }
    print(serial, "  64 Pings one at a time: ", Origin::pongs, " Pongs, ",
          Origin::in_order ? "in order" : "OUT OF ORDER", "; round trip min ", lo, " avg ",
          Origin::pongs ? sum / Origin::pongs : 0u, " max ", hi, " us", crlf);
    bench.verdict("every Ping is answered by its Pong, in order",
                  all && Origin::pongs == 64u && Origin::in_order);
    bench.verdict("a crossing and its return take under 100 us but for the first (the cold "
                  "cache on both cores)",
                  sum - hi < 64u * 100u && lo < 100u);
    const Counts d = Counts::now().since(c0);
    bench.verdict("no overflow either way, no mispost",
                  d.echo_in_over == 0u && d.origin_in_over == 0u && d.echo_q_mis == 0u &&
                      d.origin_q_over == 0u && d.echo_q_over == 0u);
}

// =============================================================================
// d - a burst at the inbox
// =============================================================================
void td_burst() {
    Origin::reset_counts();
    const Counts c0 = Counts::now();
    uint32_t accepted = 0;
    for (uint16_t n = 1; n <= 200u; ++n) {
        if (Inbox<Echo>::send(Ping{n})) {
            ++accepted;
        }
    }
    (void)serve_until(accepted, 50'000u);
    const uint32_t t1 = Ruler::now();
    while (Ruler::now() - t1 < 5'000u) {
        (void)K0::step();
    }
    const Counts d = Counts::now().since(c0);
    const uint16_t dropped = d.echo_in_over;
    const uint32_t lost_at_echo_queue = d.echo_q_over;
    const uint32_t lost_at_return = d.origin_in_over;
    const uint32_t lost_at_origin_queue = d.origin_q_over;
    print(serial, "  200 Pings in a row into an inbox of ", Inbox<Echo>::capacity(), ": ", accepted,
          " accepted, ", dropped, " dropped and counted by the sender; Echo dispatched ",
          d.echo_seen, "; ", Origin::pongs, " Pongs back, ",
          Origin::in_order ? "in order" : "OUT OF ORDER", "; lost at Echo's queue ",
          lost_at_echo_queue, ", at the return inbox ", lost_at_return, ", at Origin's queue ",
          lost_at_origin_queue, "; misposts ", d.echo_q_mis, "/", d.origin_q_mis, crlf);
    bench.verdict("the sender counts what a full inbox drops",
                  accepted + dropped == 200u && accepted >= Inbox<Echo>::capacity());
    bench.verdict("THE ACCOUNT BALANCES: every accepted Ping is a Pong back or a loss counted "
                  "where it happened (a queue or an inbox), nothing silent",
                  accepted == Origin::pongs + lost_at_echo_queue + lost_at_return +
                                  lost_at_origin_queue);
    bench.verdict("the Pongs that came back are in order", Origin::in_order);
    bench.verdict("no mispost anywhere", d.echo_q_mis == 0u && d.origin_q_mis == 0u);
}

// =============================================================================
// e - both directions at once
// =============================================================================
void te_both_ways() {
    // PACED: a Ping every 20 us (50000 a second) while core 1's metronome
    // ticks at 1 kHz - a load both kernels serve without a loss, so the
    // counts must match exactly. Saturation is letter h's.
    Origin::reset_counts();
    const Counts c0 = Counts::now();
    const uint32_t beat_before = Beat::sent;
    send<Beat>(Beating{true});
    const uint32_t t0 = Ruler::now();
    uint32_t sent = 0;
    uint16_t n = 0;
    uint32_t next_at = t0;
    while (Ruler::now() - t0 < 1'000'000u) {
        if (static_cast<int32_t>(Ruler::now() - next_at) >= 0) {
            next_at += 20u;
            if (Inbox<Echo>::send(Ping{static_cast<uint16_t>(n + 1u)})) {
                ++n;
                ++sent;
            }
        }
        (void)K0::step();
    }
    send<Beat>(Beating{false});
    (void)serve_until(sent, 50'000u);
    const uint32_t t1 = Ruler::now();
    while (Ruler::now() - t1 < 20'000u) {
        (void)K0::step();
    }
    const Counts d = Counts::now().since(c0);
    const uint32_t fired = Beat::sent - beat_before;
    print(serial, "  one second, both ways, a Ping every 20 us: ", sent, " Pings sent, ",
          Origin::pongs, " Pongs back (", Origin::in_order ? "in order" : "OUT OF ORDER", "), ",
          Origin::ticks_seen, " Ticks from core 1's metronome (", fired,
          " sent); Echo inbox overflows ", d.echo_in_over, ", Echo queue overflows ",
          d.echo_q_over, ", Beat queue overflows ", d.beat_q_over, ", return overflows ",
          d.origin_in_over, ", Origin queue overflows ", d.origin_q_over, crlf);
    bench.verdict("every Ping sent came back as its Pong, in order",
                  Origin::pongs == sent && Origin::in_order);
    bench.verdict("core 1's metronome on its own time events delivered about a thousand "
                  "Ticks across the bridge (within 2 %)",
                  Origin::ticks_seen >= 980u && Origin::ticks_seen <= 1020u &&
                      Origin::ticks_seen == fired);
    bench.verdict("nothing was lost anywhere and nothing was misposted",
                  d.echo_in_over == 0u && d.echo_q_over == 0u && d.beat_q_over == 0u &&
                      d.origin_in_over == 0u && d.origin_q_over == 0u && d.echo_q_mis == 0u &&
                      d.origin_q_mis == 0u);
}

// =============================================================================
// f - the mispost
// =============================================================================
void tf_mispost() {
    const uint16_t before = Echo::queue.misposts();
    post<Echo>(Ping{0xFFFFu});   // Echo's queue is core 1's: refused here
    print(serial, "  post<Echo>() from core 0: misposts ", before, " -> ", Echo::queue.misposts(),
          crlf);
    bench.verdict("a post to the other core's queue is refused and counted",
                  Echo::queue.misposts() == before + 1u);
    // The mirror: a send<Origin>() from core 0, Origin's own core, where an
    // event for Origin is post<Origin>()'s (util/inbox.hpp, "The one sending
    // core"). Refused before the mask: false, counted, nothing of the inbox
    // written.
    const uint16_t ms_before = Inbox<Origin>::missends();
    const bool pending_before = Inbox<Origin>::pending();
    const bool taken = send<Origin>(Pong{0xFFFEu});
    const uint16_t ms_after = Inbox<Origin>::missends();
    const bool pending_after = Inbox<Origin>::pending();
    print(serial, "  send<Origin>() from core 0: ", taken ? "TAKEN" : "refused", ", missends ", ms_before, " -> ",
          ms_after, ", inbox pending ", pending_before ? 1 : 0, " -> ", pending_after ? 1 : 0, crlf);
    bench.verdict("a send from the receiving object's own core is refused and counted, its inbox untouched",
                  !taken && ms_after == ms_before + 1u && !pending_before && !pending_after);
    Origin::reset_counts();
    send<Echo>(Ping{1});
    bench.verdict("and neither AO saw its refused event: the next Ping's Pong is the first, from core 1",
                  serve_until(1, 20'000u) && Origin::last_pong == 1u && Origin::pongs == 1u &&
                      Inbox<Origin>::missends() == ms_after);
}

// =============================================================================
// g - core 1 halts on a panic, is reset and launched again
// =============================================================================
void tg_panic_and_relaunch() {
    (void)take_panic_record<P1>();
    print(serial, "  sending Halt ...", crlf);
    send<Echo>(Halt{0x11});
    brio::spin_us<Ruler>(10'000u);   // core 1's panic is its next dispatch
    const auto record = take_panic_record<P1>();
    print(serial, "  a Halt sent: core 1's breadcrumb ", record ? "code " : "NONE",
          record ? record->code : 0u, " context ", record ? hex(record->context) : hex(0u),
          "; core 0's own record ", take_panic_record<P0>() ? "SET" : "untouched", crlf);
    bench.verdict("core 1's panic wrote core 1's breadcrumb, read by core 0",
                  record && record->code == static_cast<uint8_t>(PanicCode::assert_failed) &&
                      record->context == 0x11u);
    Origin::reset_counts();
    send<Echo>(Ping{5});
    const bool dead = !serve_until(1, 20'000u);
    bench.verdict("a halted core 1 answers nothing", dead);

    print(serial, "  resetting core 1 ...", crlf);
    const uint32_t r0 = Ruler::now();
    const bool reset_ok = Core1::reset();
    const uint32_t reset_us = Ruler::now() - r0;
    print(serial, "  core 1 into the ROM through the power-on state machine: ",
          reset_ok ? "drained and waiting" : "NO ANSWER", " after ", reset_us, " us; FRCE_OFF now ",
          hex(Psm::held()), crlf);
    bench.verdict("Core1::reset() puts core 1 back into the bootrom's wait loop", reset_ok);
    bench.verdict("and leaves the power-on state machine holding nothing - erratum RP2350-E19 "
                  "wants every FRCE_OFF bit but PROC1 clear at a reboot, and this leaves that "
                  "one clear too",
                  Psm::held() == 0u);
    print(serial, "  launching ...", crlf);
    relaunch_core1();
    print(serial, "  launched again in ", launch_us, " us, CPUID ", core1_cpuid, crlf);
    bench.verdict("core 1 launches again and answers", launch_ok && core1_cpuid == 1u);
    Origin::reset_counts();
    send<Echo>(Ping{7});
    bench.verdict("the first Ping after the relaunch comes back",
                  serve_until(1, 20'000u) && Origin::last_pong == 7u);
}

// =============================================================================
// h - saturation
// =============================================================================
void th_saturation() {
    // AS FAST AS THE INBOX TAKES THEM, the metronome running: what
    // saturation does is a fact to state - losses, each counted where it
    // happens, the lower-priority AO of core 1 starved by pack order -
    // and the one verdict is the account.
    //
    // THE RUN IS BOUNDED BY A COUNT AND NOT BY A TIME, because an
    // overflow counter is sixteen bits and SATURATES rather than wrap
    // (kernel/event_queue.hpp): a loss it could not count would make the
    // account below false for a reason that is not a fault. Flat out,
    // core 0 offers some forty Pings for every one core 1 dispatches, so
    // this many leaves the drop counts a comfortable margin under
    // 65535 - and the last verdict checks that margin held rather than
    // assuming it. The counters are monotone, so this letter is a
    // measurement ONCE PER BOOT: asked twice it spends the margin, and
    // then says so instead of pretending.
    constexpr uint32_t offered = 40'000;
    Origin::reset_counts();
    const Counts c0 = Counts::now();
    const uint32_t beat_before = Beat::sent;
    send<Beat>(Beating{true});
    const uint32_t t0 = Ruler::now();
    uint32_t sent = 0;
    uint16_t n = 0;
    while (sent < offered && Ruler::now() - t0 < 500'000u) {
        if (Inbox<Echo>::send(Ping{static_cast<uint16_t>(n + 1u)})) {
            ++n;
            ++sent;
        }
        (void)K0::step();
    }
    const uint32_t flat_out_us = Ruler::now() - t0;
    send<Beat>(Beating{false});
    (void)serve_until(sent, 50'000u);
    const uint32_t t1 = Ruler::now();
    while (Ruler::now() - t1 < 20'000u) {
        (void)K0::step();
    }
    const Counts d = Counts::now().since(c0);
    const uint32_t fired = Beat::sent - beat_before;
    print(serial, "  ", offered, " Pings offered flat out in ", flat_out_us, " us: ", sent,
          " accepted (", d.echo_in_over, " refused), Echo dispatched ", d.echo_seen, ", ",
          Origin::pongs, " Pongs back; lost at Echo's queue ", d.echo_q_over,
          ", at the return inbox ", d.origin_in_over, ", at Origin's queue ", d.origin_q_over,
          " (Pongs and Ticks alike); Beat dispatched ", fired, " Ticks, ", d.beat_q_over,
          " starved by pack order, ", Origin::ticks_seen, " seen", crlf);
    // Two accounts: what core 0 accepted is what Echo dispatched plus what
    // Echo's queue dropped; what core 1 sent (Pongs and Ticks) is what
    // Origin dispatched plus what the return inbox and Origin's queue
    // dropped.
    bench.verdict("under saturation every loss is counted where it happened and the two "
                  "accounts balance: accepted = Echo's dispatches + its queue's drops; core 1's "
                  "Pongs and Ticks = Origin's dispatches + the return drops",
                  sent == d.echo_seen + d.echo_q_over &&
                      d.echo_seen + fired ==
                          Origin::pongs + Origin::ticks_seen + d.origin_in_over + d.origin_q_over);
    bench.verdict("no mispost under saturation", d.echo_q_mis == 0u && d.origin_q_mis == 0u);
    bench.verdict("and no counter saturated, so the account above counted every loss there was "
                  "- an overflow counter stops at 65535 rather than wrap",
                  Echo::queue.overflows() != UINT16_MAX && Beat::queue.overflows() != UINT16_MAX &&
                      Origin::queue.overflows() != UINT16_MAX &&
                      Inbox<Echo>::overflows() != UINT16_MAX &&
                      Inbox<Origin>::overflows() != UINT16_MAX);
}

// =============================================================================
// j - the bell and the mailbox are two channels
// =============================================================================
void tj_two_channels() {
    // 1. The bell, watched with its interrupt off so it can be seen
    //    standing at all - with it on, the handler answers it in the
    //    store's own shadow.
    (void)SioDoorbell<0>::disable();
    const bool clear_before = !SioDoorbell<0>::pending();
    SioDoorbell<0>::ring();   // core 0 ringing core 0: DOORBELL_IN_SET
    const bool stood = SioDoorbell<0>::pending();
    const uint32_t raised = SioDoorbell<0>::pop_all();
    const bool gone = !SioDoorbell<0>::pending();
    const bool re_enabled = SioDoorbell<0>::enable();
    print(serial, "  the bell of core 0, rung by core 0: was ", clear_before ? "clear" : "SET",
          ", stood ", stood ? "yes" : "NO", ", pop_all took ", hex(raised), " of ",
          hex(SioDoorbell<0>::flags), ", now ", gone ? "clear" : "STILL SET", crlf);
    bench.verdict("a ring raises this core's own bell flag and pop_all acknowledges exactly it",
                  clear_before && stood && raised == SioDoorbell<0>::bell && gone && re_enabled);
    bench.verdict("the bell of the OTHER core cannot be enabled from here: one line number "
                  "serves both cores, so the verb refuses rather than arm the wrong one",
                  !SioDoorbell<1>::enable());

    // 2. The other core's bell, read from here through the outbound
    //    register's read-back: core 1 answers its bells, so after a round
    //    trip none stands.
    Origin::reset_counts();
    send<Echo>(Ping{1});
    const bool answered = serve_until(1, 20'000u);
    const bool core1_bell_clear = !SioDoorbell<1>::pending();
    bench.verdict("core 1 acknowledges its bell: after a round trip nothing stands in the "
                  "outbound register's read-back",
                  answered && core1_bell_clear);

    // 3. The mailbox FIFO, whose depth the datasheet gives twice and
    //    differently (3.1.5 says four entries, the FIFO_ST register
    //    description says eight): MEASURE it. The words stay unread -
    //    core 1 is in its kernel, not in the ROM - and the reset below
    //    is what clears them, core 1's own boot code draining its FIFO
    //    before it answers.
    SioMailbox::clear_errors();
    uint32_t depth = 0;
    while (SioMailbox::push(0xA5A50000u + depth) && depth < 64u) {
        ++depth;
    }
    const bool refused = !SioMailbox::push(0xDEADBEEFu);
    const bool no_wof = !SioMailbox::write_on_full();
    print(serial, "  the mailbox FIFO towards core 1 took ", depth,
          " words before it was full (the datasheet says four in 3.1.5 and eight in the "
          "FIFO_ST register description); the next push was ",
          refused ? "refused" : "ACCEPTED", ", the sticky write-on-full flag ",
          no_wof ? "clear" : "SET", crlf);
    bench.verdict("the outgoing mailbox has room for a whole number of words and then says so",
                  depth >= 4u && depth <= 8u);
    bench.verdict("brio's push refuses on a full FIFO instead of raising the sticky "
                  "write-on-full flag a bare store would",
                  refused && no_wof);

    // 4. The launch refuses while this core's mailbox interrupt is on -
    //    its handler would eat the protocol's echoes. Safe to try: the
    //    check is the first thing protocol() does, so no word is pushed,
    //    and the line is raised by the INCOMING FIFO, which is empty. The
    //    pending bit is cleared first, because on the Arm half the
    //    controller LATCHED every assertion of that line while it was
    //    disabled - and the launches above asserted it at every echo.
    bool guard_ok = false;
    if (!SioMailbox::readable() && !SioMailbox::read_on_empty() && !SioMailbox::write_on_full()) {
        Irq::clear_pending(SioMailbox::irq());
        Irq::enable(SioMailbox::irq());
        guard_ok = !Core1::protocol(&core1_entry, probe_stack_top());
        Irq::disable(SioMailbox::irq());
    }
    bench.verdict("the launch refuses to run while the mailbox interrupt is enabled on this core",
                  guard_ok);

    // 5. THE WHOLE RELAUNCH WITH THE BELL INTERRUPT LEFT ENABLED. On the
    //    RP2040 the bell was the mailbox and this had to be masked; here
    //    the two are two lines and two registers.
    const bool bell_on_before = Irq::enabled(SioDoorbell<0>::irq());
    relaunch_core1();
    const bool bell_on_after = Irq::enabled(SioDoorbell<0>::irq());
    Origin::reset_counts();
    send<Echo>(Ping{9});
    const bool alive = serve_until(1, 20'000u) && Origin::last_pong == 9u;
    print(serial, "  relaunched in ", launch_us, " us with core 0's bell interrupt ",
          bell_on_before ? "enabled" : "DISABLED", " throughout (", bell_on_after ? "still on" : "OFF",
          " after); core 1 ", alive ? "answers" : "IS SILENT", crlf);
    bench.verdict("a launch completes with the bell interrupt enabled: the protocol is the "
                  "mailbox's channel and the bell is another line",
                  bell_on_before && bell_on_after && launch_ok && alive);
}

// -----------------------------------------------------------------------------
/// THE THIRD CHANNEL, THE SELF-BELL AND THE PINS ON CORE 1: what core 1
/// is asked to do (Chores) and what it says it did (Chored); the counts
/// its vectors keep, by the core that took them.
constexpr uint8_t chore_pins_on = 0;
constexpr uint8_t chore_pins_off = 1;
constexpr uint8_t chore_mailbox_on = 2;
constexpr uint8_t chore_mailbox_off = 3;
constexpr uint8_t chore_ring_self = 4;
constexpr uint8_t edge_pin = 6;   ///< a free pad of both packages and both boards, no wire: core 0 drives it through SIO

/// Rising edges on edge_pin until `edges` more were seen (or a bound),
/// each level held 20 us.
void walk_pin(uint32_t edges) {
    for (uint32_t i = 0; i < edges; ++i) {
        Pin<edge_pin>::set();
        brio::spin_us<Ruler>(20u);
        Pin<edge_pin>::clear();
        brio::spin_us<Ruler>(20u);
    }
}

/// Send a chore to core 1 and serve core 0's kernel until it reports, at
/// most 20 ms: false on the time-out or a report of another chore.
bool chore(uint8_t what) {
    const uint32_t before = Origin::chores;
    send<Echo>(Chore{what});
    const bool reported = brio::wait_until<Ruler>(
        [before] {
            if (Origin::chores != before) {
                return true;
            }
            (void)K0::step();
            return false;
        },
        20'000u);
    return reported && Origin::last_chore.what == what;
}

void tk_core1_channels() {
    // THE SELF-BELL: core 1's Echo rings core 1's own bell (DOORBELL_IN_SET,
    // the CPUID choice's fourth case); its vector runs on core 1 once,
    // core 0's not at all.
    const uint32_t b0 = bells_on_core0;
    const bool rang = chore(chore_ring_self);
    print(serial, "  core 1 rings its own bell: ", rang ? Origin::last_chore.value : 0u, " entry(ies) of its bell vector on core 1, ",
          bells_on_core0 - b0, " on core 0 meanwhile (the chore's report itself rings core 0 once)", crlf);
    bench.verdict("SioDoorbell<1>::ring() from core 1 rings core 1's own bell: its vector runs there once",
                  rang && Origin::last_chore.value == 1u);

    // THE MAILBOX UNDER LOAD BESIDE THE BELL: 4096 sequence words through
    // the FIFO into core 1's mailbox vector while a Ping crosses the
    // inbox every 64 words - two channels carrying traffic at once. One
    // word every 2 us: at full speed the FIFO never empties, core 1's
    // vector never returns and its kernel never turns (measured: the
    // Pings piled up in Echo's queue and 31 of 64 were dropped there) -
    // a load the channel takes and a program would not give it.
    Origin::reset_counts();
    const Counts k0 = Counts::now();
    SioMailbox::clear_errors();
    const bool mb_on = chore(chore_mailbox_on);
    const uint32_t carried = Origin::last_chore.value;
    uint32_t pushed = 0;
    uint16_t pings = 0;
    const uint32_t t0 = Ruler::now();
    uint32_t next_at = t0;
    while (pushed < 4096u && Ruler::now() - t0 < 500'000u) {
        if (Ruler::now() - next_at < 0x8000'0000u && SioMailbox::push(pushed)) {
            ++pushed;
            next_at += 2u;
            if ((pushed & 63u) == 0u) {
                send<Echo>(Ping{++pings});
            }
        }
        (void)K0::step();
    }
    // The answer is dropped: the verdict below judges pongs == pings.
    (void)serve_until(pings, 100'000u);
    const bool wof = SioMailbox::write_on_full();
    const bool mb_off = chore(chore_mailbox_off);
    const uint32_t got = Origin::last_chore.value;
    const Counts d = Counts::now().since(k0);
    print(serial, "  the accounts: Echo saw ", d.echo_seen, " Pings; inbox overflows echo ", d.echo_in_over, " origin ", d.origin_in_over,
          "; queue overflows echo ", d.echo_q_over, " origin ", d.origin_q_over, "; next ", mailbox_next, "; fifo entries core0 ",
          fifo_entries0, " core1 ", fifo_entries1, crlf);
    print(serial, "  4096 words through the mailbox into core 1's FIFO vector, ", pings, " Pings beside them: ", pushed,
          " pushed, ", got, " taken in sequence, ", mailbox_out_of_order, " out of sequence; ", Origin::pongs, " Pongs ",
          Origin::in_order ? "in order" : "OUT OF ORDER", ", WOF ", wof, "; core 1's FIFO_ST carried in ", hex(carried),
          " (1 ROE, 2 WOF, 4 VLD)", crlf);
    bench.verdict("core 1's FIFO_ST carries no sticky flag in - the launch's ROE cleared by the entry shim",
                  mb_on && carried == 0u);
    bench.verdict("THE MAILBOX AND THE BELL AT ONCE: every word of 4096 through the FIFO into core 1's vector in sequence, "
                  "every Ping beside them answered in order, no write on a full FIFO, no inbox overflow",
                  mb_on && mb_off && pushed == 4096u && got == 4096u && mailbox_out_of_order == 0u &&
                      Origin::pongs == pings && Origin::in_order && !wof && d.echo_in_over == 0u && d.origin_in_over == 0u);

    // THE PINS TOWARDS PROC 1: GP6's rising edge enabled towards core 1
    // by core 1 (and the bank's line open in core 1's controller), core
    // 0 driving the pad through SIO; core 0's own line open too, with no
    // event enabled towards proc 0 - so its vector must stay quiet.
    (void)Pin<edge_pin>::output(false);
    pin_edges_on_core0 = 0;
    pin_edges_on_core1 = 0;
    Irq::enable(PinIrq::irq());
    const bool pins_on = chore(chore_pins_on);
    walk_pin(25);
    brio::spin_us<Ruler>(1000u);   // the last edge's entry, well inside
    const uint32_t on1 = pin_edges_on_core1;
    const uint32_t on0 = pin_edges_on_core0;
    const bool pins_off = chore(chore_pins_off);
    Irq::disable(PinIrq::irq());
    (void)Pin<edge_pin>::release();
    print(serial, "  25 rising edges on GP", edge_pin, " towards proc 1: ", on1, " taken by core 1's vector, ", on0,
          " by core 0's", crlf);
    bench.verdict("PinIrqTarget::proc1: a pin's events reach core 1's line alone - 25 edges, 25 entries on core 1, none on core 0",
                  pins_on && pins_off && on1 == 25u && on0 == 0u);
}

void banner() {
    print(serial, crlf,
          "test_rp2350_multicore - two kernels on two cores (rp2350/multicore.hpp, "
          "util/inbox.hpp) on ",
          arch_name(), ", clk=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

}   // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() {
    if (brio::core_id() == 0u) {
        brio::CoreTicker<0>::tick();
    } else {
        brio::CoreTicker<1>::tick();
    }
}
/// ONE NAME, BOTH CORES: SIO_IRQ_BELL is core-local and carries the same
/// number on each, so the core that took it decides which drain runs.
extern "C" void isr_sio_bell() {
    if (brio::core_id() == 0u) {
        bells_on_core0 = bells_on_core0 + 1u;
        Drain0::isr();
    } else {
        bells_on_core1 = bells_on_core1 + 1u;
        Drain1::isr();
    }
}
/// Letter k: the mailbox's words, taken on core 1 and checked for
/// sequence.
extern "C" void isr_sio_fifo() {
    if (brio::core_id() == 0u) {
        fifo_entries0 = fifo_entries0 + 1u;
    } else {
        fifo_entries1 = fifo_entries1 + 1u;
    }
    uint32_t v = 0;
    while (brio::SioMailbox::pop(v)) {
        if (v != mailbox_next) {
            mailbox_out_of_order = mailbox_out_of_order + 1u;
        }
        mailbox_next = v + 1u;
        mailbox_words = mailbox_words + 1u;
    }
    // The line is VLD | ROE | WOF: a handler that only drains would storm
    // on a sticky flag. Cleared here, after the drain.
    if (brio::SioMailbox::read_on_empty() || brio::SioMailbox::write_on_full()) {
        brio::SioMailbox::clear_errors();
    }
}
/// Letter k: the bank's line, by the core that took it.
extern "C" void isr_io_bank0() {
    if (brio::core_id() == 1u) {
        if (brio::PinIrq::status(6, brio::PinIrqTarget::proc1).has(brio::PinEvent::edge_high)) {
            brio::PinIrq::clear(6, brio::pin_events(brio::PinEvent::edge_high));
            pin_edges_on_core1 = pin_edges_on_core1 + 1u;
        }
    } else {
        pin_edges_on_core0 = pin_edges_on_core0 + 1u;
        brio::PinIrq::clear(6, brio::pin_events(brio::PinEvent::edge_high));
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool ruler_ok = brio::Mtime::start(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    K0::init_all();
    relaunch_core1();
    Drain0::enable();
    brio::enable_interrupts();

    bench.letter('a', "the launch of core 1, and a second one refused", ta_launch);
    bench.letter('b', "two tickers, one per core", tb_tickers);
    bench.letter('c', "the round trip, 64 Pings one at a time", tc_round_trip);
    bench.letter('d', "a burst at the inbox, and where the losses land", td_burst);
    bench.letter('e', "both directions at once for a second", te_both_ways);
    bench.letter('f', "a post to the other core's queue, a send to this core's inbox: refused", tf_mispost);
    bench.letter('g', "core 1 halts on a panic, is reset and launched again",
                 tg_panic_and_relaunch);
    bench.letter('h', "saturation: the losses counted where they happen", th_saturation);
    bench.letter('j', "the bell and the mailbox are two channels", tj_two_channels);
    bench.letter('k', "core 1's own channels: the self-bell, the mailbox under load, the pins towards proc 1",
                 tk_core1_channels);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL150" : "FAILED",
                    " ruler=", ruler_ok ? "1us" : "FAILED", " tick=", tick_ok ? "1kHz" : "FAILED",
                    " core1=", launch_ok ? "up" : "FAILED", brio::crlf);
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
