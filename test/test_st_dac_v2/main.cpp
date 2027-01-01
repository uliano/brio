// The suite of ST's digital-to-analog converter, versions 2, 4, 6 and 7
// (test/st/dac_v2_suite.hpp), on the block's model
// (brio/host/sim_dac_v2.hpp): the letters a board runs, for each version and
// for the shapes an instance comes in (two channels with pads, one, two with
// no pad and no buffer), on cores of several speeds and buses of several
// rates. A letter must pass on all of them, and the driver must break no rule
// of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can count or stage: the register accesses of
// each verb, an interrupt in the middle of one, a wait that cannot run, and
// that the model does report each breach it claims to.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_dac_v2.hpp"
#include "../st/dac_v2_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

/// A timer that gives the converter's first trigger input an edge every so
/// often.
struct Metronome {
    uint64_t period = 0, at = SimBus::never;
    void (*edge)() = nullptr;

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at; }
    void run() {
        at = SimBus::now() + period;
        edge();
    }
};
Metronome metronome;

template <typename Table, uint32_t core_hz, uint32_t divider = 1>
struct Desk {
    using Chip = Table;
    using Clock = SimClock<core_hz>;
    static constexpr Clock clock{};
    static constexpr uint32_t bus_divider = divider;
    static constexpr uint32_t bus_hz = core_hz / divider;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void enable(uint8_t line) { SimBus::enable(line); }
    static void disable(uint8_t line) { SimBus::disable(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    static constexpr SimDacTrigger absent = SimDacTrigger::absent;
    static constexpr SimDacStep absent_step = SimDacStep::absent;
    static constexpr DacEdge<SimDacTrigger> edges[] = {
        {"the first edge", SimDacTrigger::edge, [] { return true; },
         [] { SimBus::idle(); Chip::block.pulse(Chip::edge_code); }, [] {}},
        {"the other edge", SimDacTrigger::other_edge, [] { return true; },
         [] { SimBus::idle(); Chip::block.pulse(Chip::other_code); }, [] {}},
    };
    static constexpr DacEdge<SimDacStep> step_edge{
        "a step", SimDacStep::edge, [] { return true; },
        [] { SimBus::idle(); Chip::block.step_pulse(Chip::step_code); }, [] {}};
    static void pace(uint32_t period) {
        metronome.period = period;
        metronome.at = period == 0u ? SimBus::never : SimBus::now() + period;
        metronome.edge = [] { Chip::block.pulse(Chip::edge_code); };
    }

    static constexpr bool loops = requires { Chip::stream_level; };
    template <uint8_t ch>
    using Engine = std::conditional_t<loops, SimDmaPlayer<ch + 1u, uint32_t>, SimDmaTx<ch + 1u, uint32_t>>;
    template <uint8_t ch>
    static void arm(volatile void* data) {
        Engine<ch>::stop();
        Engine<ch>::arm(data, Chip::dma_request(ch));
    }
    template <uint8_t ch>
    static bool start(const uint32_t* table, uint16_t n) {
        if constexpr (loops) {
            return Engine<ch>::start(table, n);
        } else {
            return Engine<ch>::start(std::span<const uint32_t>(table, n));
        }
    }

    static uint32_t slow_period() { return 2000; }

    // A perfect ADC of twelve bits at 3.3 V. The model's buffer is off by a
    // millivolt a trim step, five steps at most here (6.2 codes), and the
    // model and the ADC round once each.
    static constexpr bool reads_pads = true;
    static constexpr uint32_t level_buffered = 8, level_unbuffered = 2;
    static uint32_t level(uint8_t ch) {
        const int32_t mv = Chip::block.pad(ch, 3300);
        return mv < 0 ? 0xFFFFu : (static_cast<uint32_t>(mv) * 4096u + 1650u) / 3300u;
    }
};

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register every cycle", {.access = 1}, {}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 6, .jitter = 4}},
    {"slow", {.access = 60, .jitter = 20, .latency = 40, .seed = 5}, {.beat = 12, .jitter = 10}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// What the manuals leave open, as the letters are run: one way, and all the
/// others at once.
const SimDacPace one_way{};
const SimDacPace other_way{.request_stands = true, .busy_at_mode = true, .ready_fall = 150, .pair_waits = true};

template <typename D>
void power(const Core& core, const SimDacPace& open = one_way) {
    using Chip = typename D::Chip;
    SimDacPace pace = open;
    pace.bus_divider = D::bus_divider;
    pace.bus_hz = D::bus_hz;
    pace.trim_settle = D::Clock::hz / 20'000u - 1u;
    Chip::reset(core.pace, pace, core.dma);
    metronome = {};
    SimBus::attach(metronome);
    SimBus::handler(Chip::irq(), &DacV2Suite<D>::isr);
    // A loop engine's laps are nobody's business here: its interrupt is
    // taken and counted.
    SimDma::wire(1, 1);
    SimDma::wire(2, 2);
    SimBus::handler(1, [] { (void)D::template Engine<0>::service(); (void)D::template Engine<0>::complete(); });
    SimBus::handler(2, [] { (void)D::template Engine<1>::service(); (void)D::template Engine<1>::complete(); });
}

/// `skips` lists the letters that have a leg this version or this shape has
/// not.
template <typename D>
void suite(const std::string& skips, const SimDacPace& open = one_way) {
    using Suite = DacV2Suite<D>;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<D>(core, open);
                const SimScore s = D::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                CHECK((s.skipped != 0u) == (skips.find(l.key) != std::string::npos));
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
    // As a board is given them: all, all again, then backwards, with no
    // power cycle. Then once more with a console that takes a board's time.
    for (const bool timed : {false, true}) {
        const char* const name = timed ? "the same, a line costing what it costs on a board"
                                       : "the letters one after another, forth, again, and back";
        SUBCASE(name) {
            power<D>(cores[1], open);
            if (timed) {
                SimConsole::take_time(D::Clock::hz);
            }
            const auto& all = D::bench.letters();
            std::vector<SimLetter> order(all.begin(), all.end());
            order.insert(order.end(), all.begin(), all.end());
            order.insert(order.end(), all.rbegin(), all.rend());
            for (const SimLetter& l : order) {
                const SimScore s = D::bench.run(l);
                INFO(l.key << "\n" << s.text);
                CHECK(s.fail == 0u);
            }
            SimConsole::take_no_time();
            const auto broken = SimBus::take_breaches();
            INFO("breaches:\n" << joined(broken));
            CHECK(broken.empty());
        }
    }
}

/// One letter on a machine just reset.
template <typename D>
SimScore letter(char key, const SimDacPace& open) {
    if (D::bench.letters().empty()) {
        DacV2Suite<D>::letters();
    }
    power<D>(cores[1], open);
    for (const SimLetter& l : D::bench.letters()) {
        if (l.key == key) {
            return D::bench.run(l);
        }
    }
    return {};
}

} // namespace

TEST_CASE("version 2, its bus at a quarter of the core's clock") {
    suite<Desk<SimDac<DacV2Regs>, 180'000'000, 4>>("jklmnp");
}
TEST_CASE("version 2 with one channel") { suite<Desk<SimDac<DacV2Regs, 1>, 100'000'000, 2>>("jklmnp"); }
TEST_CASE("version 4") { suite<Desk<SimDacStreams<DacV4Regs>, 64'000'000>>("klp"); }
TEST_CASE("version 6 on a bus of 250 MHz") { suite<Desk<SimDacStreams<DacV6Regs>, 250'000'000>>("p"); }
TEST_CASE("version 6 on a bus of 100 MHz") { suite<Desk<SimDacStreams<DacV6Regs>, 100'000'000>>("p"); }
TEST_CASE("version 7") { suite<Desk<SimDacStreams<DacV7Regs>, 170'000'000>>(""); }
TEST_CASE("version 7 with one channel") { suite<Desk<SimDacStreams<DacV7Regs, 1>, 16'000'000>>(""); }
TEST_CASE("version 7 with neither pad nor buffer") { suite<Desk<SimDacStreams<DacV7Regs, 2, 0>, 170'000'000>>("v"); }

// The same letters where the block takes the other way at every question the
// manuals leave open: a request that outlives DMAEN, BWST up from the write of
// the mode, a ready flag that falls late, a pair's selector that an underrun
// leaves alone.
TEST_CASE("version 4, the other way") { suite<Desk<SimDacStreams<DacV4Regs>, 64'000'000>>("klp", other_way); }
TEST_CASE("version 6, the other way") { suite<Desk<SimDacStreams<DacV6Regs>, 250'000'000>>("p", other_way); }
TEST_CASE("version 7, the other way") { suite<Desk<SimDacStreams<DacV7Regs>, 170'000'000>>("", other_way); }

TEST_CASE("the letters say which way the block took") {
    using D = Desk<SimDacStreams<DacV6Regs>, 250'000'000>;
    const auto says = [](char key, const SimDacPace& open, const char* text) {
        const SimScore s = letter<D>(key, open);
        INFO(s.text);
        return s.fail == 0u && s.text.find(text) != std::string::npos;
    };
    CHECK(says('i', one_way, "the request was withdrawn"));
    CHECK(says('i', other_way, "the request stood"));
    CHECK(says('n', one_way, "BWST was down after the write of the mode"));
    CHECK(says('n', other_way, "BWST stood after the write of the mode"));
    CHECK(says('k', one_way, "converts the first of the old pair"));
    CHECK(says('k', other_way, "converts the second of the old pair"));
    CHECK(says('o', other_way, "was seen down"));
    CHECK(says('o', {.ready_fall = 100'000'000}, "still up after 100 us"));
}

TEST_CASE_TEMPLATE("a trimming whose comparison never changes fails its letter", R, DacV4Regs, DacV6Regs, DacV7Regs) {
    using D = Desk<SimDacStreams<R>, 64'000'000>;
    CHECK(letter<D>('m', {.best = {32, 32}}).fail == 2u);   // never up: 31 on both channels
    CHECK(letter<D>('m', {.best = {0, 0}}).fail == 2u);     // always up: 0
    CHECK(letter<D>('m', {.best = {1, 30}}).fail == 0u);
}

// =============================================================================
// What no board shows
// =============================================================================

namespace {

template <typename Table, uint32_t hz = 64'000'000>
struct Machine {
    using Chip = Table;
    using Dac = DacV2<Table>;
    using Config = typename Dac::Config;
    static constexpr SimClock<hz> clock{};
    static void power(const SimDacPace& pace = {}) {
        SimDacPace p = pace;
        p.bus_hz = hz;
        Chip::reset({.access = 8}, p);
        CHECK(Dac::init(clock));
        if constexpr (Chip::pads > 0u) {
            CHECK(Dac::claim_pad(0));
        }
    }
    static uint64_t accesses(void (*fn)()) {
        const uint64_t before = SimBus::accesses();
        fn();
        return SimBus::accesses() - before;
    }
    static Config on(SimDacTrigger t, bool dma = false) {
        Config c{};
        if constexpr (requires { c.trigger_enable; }) {
            c.trigger_enable = true;
        } else {
            c.triggered = true;
        }
        c.trigger = t;
        c.dma = dma;
        return c;
    }
    /// The breaches so far, taken, and whether they are one, with `word` in it.
    static bool one_breach(const char* word) {
        const auto b = SimBus::take_breaches();
        INFO(joined(b));
        CHECK(b.size() == 1u);
        return b.size() == 1u && b.front().find(word) != std::string::npos;
    }
};
using V2 = Machine<SimDac<DacV2Regs>>;
using V4 = Machine<SimDacStreams<DacV4Regs>>;
using V6 = Machine<SimDacStreams<DacV6Regs>>;
using V7 = Machine<SimDacStreams<DacV7Regs>>;
using Inside = Machine<SimDacStreams<DacV7Regs, 2, 0>>;

} // namespace

TEST_CASE_TEMPLATE("the data verbs and the interrupt's body, in register accesses", M, V2, V4, V6, V7) {
    using Dac = typename M::Dac;
    M::power();
    CHECK(M::accesses([] { CHECK(Dac::write(0, 1)); }) == 1u);
    SimBus::advance(100);
    CHECK(M::accesses([] { CHECK(Dac::write_left(1, 16)); }) == 1u);
    CHECK(M::accesses([] { CHECK(Dac::write8(0, 1)); }) == 1u);
    SimBus::advance(100);
    CHECK(M::accesses([] { CHECK(Dac::write_dual(1, 2)); }) == 1u);
    CHECK(M::accesses([] { CHECK(Dac::trigger(0)); }) == 1u);
    CHECK(M::accesses([] { Dac::trigger_both(); }) == 1u);
    CHECK(M::accesses([] { (void)Dac::code(0); }) == 1u);
    CHECK(M::accesses([] { (void)Dac::output(1); }) == 1u);
    CHECK(M::accesses([] { CHECK_FALSE(Dac::write(0, 4096)); }) == 0u);
    CHECK(M::accesses([] { CHECK_FALSE(Dac::configure(2, {})); }) == 0u);
    CHECK(M::accesses([] { CHECK(Dac::isr() == 0u); }) == 2u);      // the enables, the flags
    CHECK(SimBus::take_breaches().empty());

    // The underrun: and one store that takes it back.
    auto c = M::on(SimDacTrigger::edge, true);
    c.underrun_interrupt = true;
    CHECK(Dac::configure(0, c));
    M::Chip::block.pulse(M::Chip::edge_code);
    SimBus::advance(100);
    M::Chip::block.pulse(M::Chip::edge_code);
    SimBus::advance(100);
    CHECK(M::accesses([] { CHECK(Dac::isr() == Dac::Flag::underrun(0)); }) == 3u);
    CHECK_FALSE(Dac::underrun(0));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("where each mode leads the output") {
    struct Row {
        DacV4Mode mode;
        bool pad, inside;
    };
    // Table 193 of RM0440, "Channel output modes summary".
    constexpr Row rows[] = {
        {DacV4Mode::pin_buffered, true, false},
        {DacV4Mode::pin_and_internal_buffered, true, true},
        {DacV4Mode::pin_unbuffered, true, false},
        {DacV4Mode::internal_unbuffered, false, true},
        {DacV4Mode::sample_hold_pin_buffered, true, false},
        {DacV4Mode::sample_hold_pin_and_internal_buffered, true, true},
        {DacV4Mode::sample_hold_pin_and_internal_unbuffered, true, true},
        {DacV4Mode::sample_hold_internal_unbuffered, false, true},
    };
    V4::power();
    for (const Row& r : rows) {
        CHECK(V4::Dac::configure(0, {.mode = r.mode}));
        CHECK(V4::Dac::enable(0, true));
        CHECK(V4::Dac::write(0, 2048));
        SimBus::advance(1000);
        CHECK((V4::Chip::block.pad(0, 3300) >= 0) == r.pad);
        CHECK((V4::Chip::block.inside(0, 3300) >= 0) == r.inside);
        CHECK(dac_mode_drives_pin(r.mode) == r.pad);
        CHECK(V4::Dac::enable(0, false));
        CHECK(V4::Chip::block.pad(0, 3300) == -1);
    }
    // An instance with no pad takes the two that need none, and its default is
    // one of them.
    Inside::power();
    for (const Row& r : rows) {
        CHECK(Inside::Dac::config_valid({.mode = r.mode}) == !r.pad);
    }
    CHECK(Inside::Dac::configure(0, {}));
    CHECK(Inside::Dac::enable(0, true));
    CHECK(Inside::Dac::write(0, 2048));
    SimBus::advance(1000);
    CHECK(Inside::Chip::block.inside(0, 3300) == 1650);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the pads: by number, by type, and none for a channel without") {
    V4::power();
    using Out1 = V4::Dac::Out1;
    using Out2 = V4::Dac::Out2;
    const auto analog = [] {
        return (SimPads::mode(Out1::name) == SimPadMode::analog ? 1u : 0u) |
               (SimPads::mode(Out2::name) == SimPadMode::analog ? 2u : 0u);
    };
    // A pad is analog from the chip's reset, so each is made an input first.
    Out1::input();
    Out2::input();
    CHECK(analog() == 0u);
    CHECK(V4::Dac::claim_pad(1));
    CHECK(analog() == 2u);
    CHECK(V4::Dac::claim_pad(0));
    CHECK(analog() == 3u);
    CHECK_FALSE(V4::Dac::claim_pad(2));
    Out1::input();
    Out2::input();
    V4::Dac::claim_pad<Out2>();
    CHECK(analog() == 2u);
    V4::Dac::claim_pad<Out1>();
    CHECK(analog() == 3u);
    V4::Dac::release_pad<Out2>();
    CHECK(V4::Dac::release_pad(0));
    using One = Machine<SimDacStreams<DacV7Regs, 1>>;
    One::power();
    CHECK_FALSE(One::Dac::claim_pad(1));
}

TEST_CASE("the time base stopped: a trimming asks before it touches the trim") {
    V4::power();
    CHECK(V4::Dac::configure(0, {}));
    SimChip::refuse_waits = true;
    CHECK_FALSE(V4::Dac::calibrate(V4::clock, 0).has_value());
    CHECK(V4::Dac::trim(0) == 16u);
    CHECK_FALSE(V4::Dac::calibrating(0));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a trimming that never crosses ends at the last code, and one that crosses at once at the first") {
    V4::power({.best = {32, 0}});
    CHECK(V4::Dac::configure(0, {}));
    CHECK(V4::Dac::configure(1, {}));
    CHECK(V4::Dac::calibrate(V4::clock, 0) == uint8_t{31});
    CHECK(V4::Dac::trim(0) == 31u);
    CHECK(V4::Dac::calibrate(V4::clock, 1) == uint8_t{0});
    CHECK(V4::Dac::trim(1) == 0u);
}

TEST_CASE("a kernel clock the converter may not run on: init() refuses and touches nothing") {
    V6::Chip::reset({.access = 8});
    V6::Chip::clock_fits = false;
    CHECK_FALSE(V6::Dac::init(V6::clock));
    CHECK_FALSE(V6::Dac::bus_clock());
    V6::Chip::clock_fits = true;
    CHECK(V6::Dac::init(V6::clock));
}

namespace {
/// A core at 250 MHz over a bus at half of it.
struct Halved : SimClock<250'000'000> {
    static constexpr uint32_t hclk_hz = 125'000'000;
};
} // namespace

TEST_CASE("the interface's code at each side of its limits, and the update time with it") {
    static_assert(dac_hfsel(79'999'999) == 0u && dac_hfsel(80'000'000) == 1u && dac_hfsel(159'999'999) == 1u &&
                  dac_hfsel(160'000'000) == 2u);
    static_assert(V6::Dac::update_cycles(SimClock<64'000'000>{}) == 3u &&
                  V6::Dac::update_cycles(SimClock<100'000'000>{}) == 5u &&
                  V6::Dac::update_cycles(SimClock<250'000'000>{}) == 7u);
    // The bus's rate decides, where the clock tells it from the core's.
    static_assert(V6::Dac::update_cycles(Halved{}) == 5u);
    static_assert(dac_wave_amplitude(0) == 1u && dac_wave_amplitude(11) == 4095u && dac_wave_amplitude(15) == 4095u);
}

TEST_CASE("an output that never wakes: enable() gives up, the channel left on") {
    V6::power({.wakeup = 1'000'000});
    CHECK(V6::Dac::configure(0, {}));
    const uint64_t before = SimBus::accesses();
    CHECK_FALSE(V6::Dac::enable(0, true, 50));
    CHECK(SimBus::accesses() - before <= 50u + 5u);   // CR four times, the old flag once
    CHECK(V6::Dac::enabled(0));
    CHECK_FALSE(V6::Dac::ready(0));
}

TEST_CASE("sample-and-hold: the times wait for the last one to cross, and for ever without the slow clock") {
    V4::power({.slow = 2000});
    CHECK(V4::Dac::configure(0, {.mode = DacV4Mode::sample_hold_pin_buffered}));
    CHECK(V4::Dac::sample_hold(0, 5, 6, 7));
    CHECK(V4::Dac::busy(0));
    CHECK_FALSE(V4::Dac::busy(1));
    CHECK_FALSE(V4::Dac::sample_hold(0, 8, 9, 10));
    CHECK(V4::Dac::sample_hold(1, 8, 9, 10));
    SimBus::advance(6000);
    CHECK_FALSE(V4::Dac::busy(0));
    CHECK(V4::Dac::sample_hold(0, 8, 9, 10));
    CHECK(SimBus::take_breaches().empty());

    V4::power({.slow = 0});
    CHECK(V4::Dac::sample_hold(0, 5, 6, 7));
    SimBus::advance(1'000'000);
    CHECK(V4::Dac::busy(0));
    // A channel being trimmed takes no times.
    V4::power();
    CHECK(V4::Dac::configure(0, {}));
    CHECK(V4::Dac::calibration_mode(0, true));
    CHECK_FALSE(V4::Dac::sample_hold(0, 5, 6, 7));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("configure() ends a trimming") {
    V4::power();
    CHECK(V4::Dac::configure(0, {}));
    CHECK(V4::Dac::calibration_mode(0, true));
    CHECK(V4::Dac::configure(0, {.mode = DacV4Mode::pin_unbuffered}));
    CHECK_FALSE(V4::Dac::calibrating(0));
    CHECK(V4::Dac::config(0).mode == DacV4Mode::pin_unbuffered);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("release() from anything, and twice in a row with init() between") {
    V7::power();
    auto c = V7::on(SimDacTrigger::edge, true);
    c.wave = DacV7Wave::triangle;
    c.amplitude = 9;
    c.underrun_interrupt = true;
    CHECK(V7::Dac::configure(0, c));
    CHECK(V7::Dac::configure(1, {}));
    CHECK(V7::Dac::claim_pad(1));
    CHECK(V7::Dac::enable(0, true));
    CHECK(V7::Dac::enable(1, true));
    V7::Dac::release();
    CHECK_FALSE(V7::Dac::bus_clock());
    // What it left behind the gate: nothing on, no wave, no request.
    V7::Dac::bus_clock(true);
    CHECK_FALSE(V7::Dac::enabled(0));
    CHECK_FALSE(V7::Dac::enabled(1));
    CHECK(V7::Dac::config(0).wave == DacV7Wave::none);
    CHECK_FALSE(V7::Dac::config(0).dma);
    CHECK(V7::Dac::init(V7::clock));
    CHECK_FALSE(V7::Dac::enabled(0));
    CHECK_FALSE(V7::Dac::enabled(1));
    V7::Dac::release();
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a trigger while a verb runs: every verb that stops a stream, met by an edge at each access") {
    // The edge falls ever later across the verb. Whatever the verb was doing,
    // the channel ends off, asking for nothing, its flag down, and a stream
    // set again plays from its first sample.
    static const uint32_t table[4] = {100, 200, 300, 400};
    using Engine = SimDmaPlayer<1, uint32_t>;
    for (uint32_t delay = 0; delay < 40u; ++delay) {
        CAPTURE(delay);
        V4::power();
        SimDma::wire(1, 1);
        SimBus::handler(1, [] { (void)Engine::service(); });
        const auto c = V4::on(SimDacTrigger::edge, true);
        REQUIRE(V4::Dac::configure(0, c));
        REQUIRE(V4::Dac::claim_stream<0, Engine>(table));
        CHECK(V4::Dac::enable(0, true));
        CHECK(Engine::start(table, 4));
        Engine::stop();                       // nobody answers from here
        V4::Chip::block.pulse(V4::Chip::edge_code);
        SimBus::advance(50);
        metronome = {.period = 1'000'000, .at = SimBus::now() + delay,
                     .edge = [] { V4::Chip::block.pulse(V4::Chip::edge_code); }};
        SimBus::attach(metronome);
        CHECK(V4::Dac::stop_dma(0));
        SimBus::advance(60);
        metronome.at = SimBus::never;
        CHECK_FALSE(V4::Dac::enabled(0));
        CHECK_FALSE(V4::Dac::underrun(0));
        CHECK_FALSE(V4::Chip::block.request(0));
        REQUIRE(V4::Dac::configure(0, c));
        REQUIRE(V4::Dac::claim_stream<0, Engine>(table));
        CHECK(V4::Dac::enable(0, true));
        CHECK(Engine::start(table, 4));
        for (const uint32_t want : {400u, 100u, 200u, 300u, 400u}) {
            V4::Chip::block.pulse(V4::Chip::edge_code);
            SimBus::advance(100);
            CHECK(V4::Dac::output(0) == want);
        }
        CHECK_FALSE(V4::Dac::underrun(0));
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a stream is claimed at the table's level, or at the program's") {
    static const uint32_t table[4] = {1, 2, 3, 4};
    using Engine = SimDmaPlayer<2, uint32_t>;
    V6::power();
    REQUIRE(V6::Dac::configure(1, V6::on(SimDacTrigger::edge, true)));
    CHECK(V6::Dac::claim_stream<1, Engine>(table, SimDmaPriority::low));
    CHECK(SimDma::priority(2) == SimDmaPriority::low);
    CHECK(V6::Dac::code(1) == 4u);
    CHECK(V6::Dac::code(0) == 0u);
    CHECK(V6::Dac::claim_stream<1, Engine>(table));
    CHECK(SimDma::priority(2) == V6::Chip::stream_level);
}

TEST_CASE("the addresses a DMA channel is given are the description's registers") {
    auto& r = V6::Dac::regs();
    const auto same = [](volatile void* given, auto& word) { return given == static_cast<volatile void*>(&word); };
    CHECK(same(V6::Dac::data_address_12r(0), r.DHR12R1));
    CHECK(same(V6::Dac::data_address_12r(1), r.DHR12R2));
    CHECK(same(V6::Dac::data_address_12l(0), r.DHR12L1));
    CHECK(same(V6::Dac::data_address_12l(1), r.DHR12L2));
    CHECK(same(V6::Dac::data_address_8r(0), r.DHR8R1));
    CHECK(same(V6::Dac::data_address_8r(1), r.DHR8R2));
    CHECK(same(V6::Dac::data_address_dual_12r(), r.DHR12RD));
}

namespace {
/// A table whose family has a selector for the slow clock.
struct WithHoldClock : SimDacStreams<DacV6Regs> {
    enum class HoldClock : uint8_t { external, internal };
    static inline HoldClock chosen = HoldClock::external;
    static void hold_clock(HoldClock c) { chosen = c; }
};
} // namespace

TEST_CASE("the slow clock's choice reaches the table") {
    DacV2<WithHoldClock>::hold_clock(WithHoldClock::HoldClock::internal);
    CHECK(WithHoldClock::chosen == WithHoldClock::HoldClock::internal);
}

TEST_CASE("both codes of the triangle are read as it") {
    // 14.5.1 of RM0090, WAVE1: "1x: Triangle wave generation enabled".
    V2::power();
    V2::Dac::regs().CR = DacV2Regs::Cr::ten1 | DacV2Regs::Cr::wave1.of(3);
    CHECK(V2::Dac::config(0).wave == DacV2Wave::triangle);
    CHECK(V2::Dac::wave(0) == DacV2Wave::triangle);
}

TEST_CASE("the model reports what it says it does") {
    // The gate closed.
    V6::Chip::reset({.access = 8});
    (void)V6::Dac::output(0);
    CHECK(V6::one_breach("gate closed"));
    CHECK(V6::Dac::write(0, 1));
    CHECK(V6::one_breach("gate closed"));

    // Data, and a trigger, before the ready flag.
    V6::power();
    CHECK(V6::Dac::configure(0, {}));
    (void)V6::Dac::enable(0, true, 0);
    CHECK(V6::Dac::write(0, 1));
    CHECK(V6::one_breach("before channel 1 is ready"));
    V6::power();
    CHECK(V6::Dac::configure(0, V6::on(SimDacTrigger::software)));
    (void)V6::Dac::enable(0, true, 0);
    CHECK(V6::Dac::trigger(0));
    CHECK(V6::one_breach("before channel 1 is ready"));

    // Two changes of the output too close: 5 bus cycles apart at least on a
    // bus of 100 MHz.
    using Fast = Machine<SimDacStreams<DacV6Regs>, 100'000'000>;
    Fast::power();
    SimBus::pace({.access = 4});
    CHECK(Fast::Dac::write(0, 1));
    CHECK(Fast::Dac::write(0, 2));
    SimBus::advance(10);
    CHECK(Fast::one_breach("inside its update time"));

    // The interface set for a slower bus.
    Fast::Chip::reset({.access = 8}, {.bus_hz = 200'000'000});
    CHECK(Fast::Dac::init(Fast::clock));
    CHECK(Fast::Dac::claim_pad(0));
    CHECK(Fast::Dac::enable(0, true));
    CHECK(Fast::one_breach("slower bus"));

    // A pad that is not analog.
    V2::power();
    V2::Dac::Out1::input();
    CHECK(V2::Dac::enable(0, true));
    CHECK(V2::one_breach("not analog"));

    // A wave without its trigger, written past the driver.
    V2::power();
    V2::Dac::regs().CR = DacV2Regs::Cr::wave1.of(DacV2Regs::Cr::noise);
    CHECK(V2::one_breach("no trigger"));

    // The description's locks: a mode on a running channel, a trigger code
    // too, and a register half as wide.
    V4::power();
    CHECK(V4::Dac::enable(0, true));
    V4::Dac::regs().MCR = 1;
    CHECK(V4::one_breach("MODE1"));
    V4::Dac::regs().CR = DacV4Regs::Cr::en1 | DacV4Regs::Cr::tsel1.of(3);
    CHECK(V4::one_breach("TSEL1"));
    store16(V4::Dac::regs().DHR12R1, 5);
    CHECK(V4::one_breach("2 bytes wide"));
}

TEST_CASE("version 2 keeps a request that DMAEN no longer covers, until its gate is closed and it is reset") {
    const auto standing = []<typename M>(M) {
        M::power();
        CHECK(M::Dac::configure(0, M::on(SimDacTrigger::edge, true)));
        M::Chip::block.pulse(M::Chip::edge_code);
        SimBus::advance(100);
        CHECK(M::Chip::block.request(0));
        CHECK(M::Dac::stop_dma(0));
        return M::Chip::block.request(0);
    };
    CHECK(standing(V2{}));
    CHECK_FALSE(standing(V4{}));
    CHECK(standing(V2{}));
    // A reset with the gate open is not the errata's way out; the gate closed
    // before it is.
    CHECK(V2::Dac::init(V2::clock));
    CHECK(V2::Chip::block.request(0));
    V2::Dac::release();
    CHECK(V2::Dac::init(V2::clock));
    CHECK_FALSE(V2::Chip::block.request(0));
}
