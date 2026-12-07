// The whole of kernel/, util/ and gfx/ over this platform: every
// framework header instantiated once against Rp2350Platform, the proof
// that they compile unchanged on this family - and here, uniquely, the
// proof is taken TWICE, once through each of the two compilers this chip
// answers to, which is the strongest statement this project can make
// that nothing above the target strata knows an instruction set.
#include "rp2350/platform.hpp"

#include "kernel/active_object.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/panic.hpp"
#include "kernel/post.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/analog.hpp"
#include "util/bench.hpp"
#include "util/block_stream.hpp"
#include "util/bus_master.hpp"
#include "util/clock.hpp"
#include "util/crc.hpp"
#include "util/cycle_count.hpp"
#include "util/i2c_bus.hpp"
#include "util/input_scanner.hpp"
#include "util/line_reader.hpp"
#include "util/meter_sampler.hpp"
#include "util/nv_heap.hpp"
#include "util/nv_journal.hpp"
#include "util/nv_record.hpp"
#include "util/persistent_panic.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"
#include "util/pwm_channel.hpp"
#include "util/quadrature.hpp"
#include "util/rgb_lamp.hpp"
#include "util/ring.hpp"
#include "util/sha256.hpp"
#include "util/spi_bus.hpp"
#include "util/stream.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/timestamp.hpp"
#include "util/trace.hpp"
#include "util/wire.hpp"

#include "gfx/counting.hpp"
#include "gfx/draw.hpp"
#include "gfx/font_5x7.hpp"
#include "gfx/pen.hpp"
#include "gfx/text.hpp"

#include "devices/dcs.hpp"
#include "devices/dcs_link.hpp"
#include "devices/ili9481.hpp"

using namespace brio;
using P = Rp2350Platform<>;

struct Ping {};
struct Echo : Fsm<Echo, Ping, Turned> {
    static inline EventQueue<Event, 4, P> queue;
    static inline TimeEvent<P, Echo, Ping> tick{Ping{}};
    static void init() { start(&idle); }
    static Status idle(const Event& e) {
        return match(e, [](Entry) { tick.arm_every(ticks_from_ms<P>(10)); return handled(); },
                     [](Ping) { return handled(); },
                     [](Turned) { return handled(); },
                     [](auto) { return unhandled(); });
    }
};

// Two contacts a knob would drive, and the decoder over them: pure util,
// so what this proves is that the compiler takes it.
struct PadA { static bool read() { return false; } };
struct PadB { static bool read() { return true; } };
using Knob = Quadrature<P, Subscribers<Echo>, PadA, PadB>;
static_assert(ActiveObject<Knob>);

using Loop = Tenuto<P, Echo>;
using Log = Ring<uint8_t, 64, P>;
using Latch = MeterLatch<uint16_t, P, 0>;

// The bench grammar over this platform: the idle adapter is a Platform the
// kernel can take, and the meter, the counters and the line instantiate.
// The ruler here is the platform timer's microsecond, only so that the
// templates have one; a bench app names its own.
struct BenchRuler {
    static uint32_t now() { return Mtime::micros(); }
    static uint32_t hz() { return 1'000'000u; }
};
using BenchP = BenchIdle<P, BenchRuler>;
static_assert(CycleRuler<BenchRuler> && Platform<BenchP> && IdleWindow<BenchP>);
struct BenchSink {
    static bool write_byte(uint8_t) { return true; }
};
IsrMeter<BenchRuler, BenchP> bench_meter;
/// The waits' ruler: the same microsecond, its rate a constant as the
/// waits require; and a console for them to drain.
struct WaitRuler {
    static uint32_t now() { return Mtime::micros(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
struct IdleConsole {
    static bool tx_idle() { return true; }
};

void util_all_verbs() {
    Loop::init_all();
    (void)Loop::step();
    post<Echo>(Ping{});
    Log log;
    (void)log.push(1);
    (void)log.pop();
    Latch::store(1);
    (void)Latch::take();
    (void)crc16(nullptr, 0);
    (void)ticks_from_ms<P>(5);
    TimeEvents<P>::process();
    (void)TimeEvents<P>::next_deadline();
    Stopwatch<BenchRuler> watch;
    watch.start();
    const BenchCounters before = bench_counters<BenchP>(bench_meter);
    bench_meter.enter();
    bench_meter.leave();
    BenchP::idle();
    const BenchCounters after = bench_counters<BenchP>(bench_meter);
    bench_line(BenchSink{}, "op", 16u, bench_sample(watch.elapsed(), before, after),
               BenchRuler::hz(), 11520u);

    // the test letters' waits (util/test_wait.hpp)
    (void)wait_until<WaitRuler>([] { return IdleConsole::tx_idle(); }, 1'000);
    (void)cycles_until<WaitRuler>([] { return IdleConsole::tx_idle(); }, 1'000);
    spin_us<WaitRuler>(10);
    (void)wait_ticks<P>([] { return IdleConsole::tx_idle(); }, ticks_from_ms<P>(5));
    (void)console_drain<WaitRuler, IdleConsole>();
    TickWitness<P> witness;
    (void)witness.quiet();
    (void)witness.ticks();
    static_assert(span_fits<24>(1000) && since_clamped(5, 3) == 2);

    // the typed verdicts, what a letter owes, the record's verbs and the
    // timed window (util/testbench.hpp, util/test_wait.hpp)
    {
        TestBench<BenchSink, 8> typed;
        typed.owes(6);
        (void)typed.within("a span", uint32_t{150}, 100, 200, "us");
        (void)typed.at_least("a count", uint8_t{7}, 256);
        (void)typed.at_most("a drift", int16_t{-2}, 3u, "ppm");
        (void)typed.equals("entries", uint16_t{4}, -1);
        typed.skip_rest("no peer here");
        if (decltype(typed)::resumes('a')) {
            typed.resume_letter('a', 1, 0);
        }
        typed.deliberate_end("a reset");
        typed.deliberate_leg("a leg's reset");
        auto window = TimedWindow<WaitRuler, IdleConsole, P>::open();
        WindowTally runs;
        (void)runs.add(window.state());
        window.reopen();
        (void)window.ticks();
        typed.end_letter();
    }
}

// gfx/ is target-independent, so what this adds is the COMPILER's
// verdict: every C++23 construct the surfaces and the primitives are
// written with, accepted here too.
namespace {
using GfxPanel = Framebuffer<Mono, 128, 64>;
std::array<uint8_t, GfxPanel::bytes> gfx_bits;
GfxPanel gfx_panel{gfx_bits};
static_assert(Surface<GfxPanel> && ReadableSurface<GfxPanel>);
static_assert(Surface<Viewport<GfxPanel>> && !ReadableSurface<Viewport<GfxPanel>>);
} // namespace

void gfx_verbs() {
    clear(gfx_panel, 0);
    rect(gfx_panel, 0, 0, 128, 64, 1);
    line(gfx_panel, -20000, -20000, 20000, 20000, 1);
    Viewport<GfxPanel> window(gfx_panel, 8, 8, 48, 24);
    fill_rect(window, -5, -5, 100, 100, 1);
    const std::array<GfxPanel::Color, 4> run{1, 0, 1, 0};
    window.write_run(46, 3, run);
    circle(gfx_panel, 64, 32, 30, 1);
    fill_circle(gfx_panel, 64, 32, 20, 1);
    round_rect(gfx_panel, 2, 2, 124, 60, 12, 1);
    fill_round_rect(gfx_panel, 20, 20, 40, 24, 200, 1);
    static_assert(isqrt(65535UL * 65535UL) == 65535u);
    Knob::init(1);
    (void)Knob::queue.pop();
    Knob::stop();
    (void)Knob::lost();
    static_assert(quadrature_step(0b00, 0b01).value() == 1);
    static_assert(!quadrature_step(0b00, 0b11).has_value());
    text<Font5x7>(gfx_panel, 2, 2, "brio", 1, 0);
    text_field<Font5x7>(gfx_panel, 2, 12, "3.30", 8, 1, 0);
    Pen<GfxPanel> pen(gfx_panel, 1, 0);
    pen.move_to(4, 30);
    pen.line_to(60, 44);
    pen.circle(30, 30, 6);
    pen.text<Font5x7>("V=");
    pen.text_field<Font5x7>("12.5", 6);
}
