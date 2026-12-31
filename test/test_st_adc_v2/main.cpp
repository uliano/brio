// The suite of ST's ADC, version 2 (test/st/adc_v2_suite.hpp), on the block's
// model (brio/host/sim_adc_v2.hpp): the letters a board runs, on three desks -
// one with everything, one whose part has the least a chip of this block has
// (no source of voltages, no second point of temperature, a slower road), one
// with no timer and no DMA - under cores from one that reads a register in a
// cycle to one that takes two hundred. A letter must pass on all of them, in any
// order, and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or see: a clock that stands, a wait
// the kernel refuses, a verb at every instant of a conversion, the factor the
// calibration must end at, how many conversions a result took, a DMA late for
// one datum; and the sampler of util/analog_sampler.hpp over this converter.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/platform.hpp"
#include "host/sim_adc_v2.hpp"
#include "st/bdma_v1.hpp"
#include "util/analog_sampler.hpp"
#include "util/ring.hpp"
#include "../st/adc_v2_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

constexpr auto longest = AdcSampleTime::cycles160_5;

struct FullDesk {
    using Chip = SimAdc;
    using Clock = SimClock<SimAdcV2::core_hz>;
    static constexpr Clock clock{};
    using Road = AdcV2Road<Chip>;

    static constexpr Road usual{.mode = AdcClockMode::pclk_div4};
    static constexpr Road slow{.mode = AdcClockMode::async, .source = SimAdcClock::quarter, .prescaler = AdcPresc::div2};
    static constexpr Road others[]{{.mode = AdcClockMode::pclk_div2},
                                   {.mode = AdcClockMode::async, .source = SimAdcClock::core, .prescaler = AdcPresc::div6},
                                   {.mode = AdcClockMode::async, .source = SimAdcClock::quarter, .prescaler = AdcPresc::div1},
                                   {.mode = AdcClockMode::async, .source = SimAdcClock::core, .prescaler = AdcPresc::div64}};
    static constexpr uint16_t others_error = 0;
    /// 64 MHz, 62.5 kHz, and a source that stands.
    static constexpr Road refused[]{{.mode = AdcClockMode::pclk_div1},
                                    {.mode = AdcClockMode::async, .source = SimAdcClock::quarter, .prescaler = AdcPresc::div256},
                                    {.mode = AdcClockMode::async, .source = SimAdcClock::stated, .stated_hz = 8'000'000}};
    static constexpr AdcV2Internal<Chip> internals[]{{"the supply", SimAdcInput::vrefint, 1, 3280, 3320},
                                                     {"the sensor", SimAdcInput::temperature, 1, 255, 285},
                                                     {"the battery", SimAdcInput::vbat, 3, 2985, 3015}};

    static constexpr bool source = true;
    static constexpr SimPinSel pad_a{'A', 1};
    static constexpr SimPinSel pad_b{'B', 1};
    static constexpr uint8_t channel_a = 1;
    static constexpr uint8_t channel_b = 9;
    static bool source_on() { return true; }
    static void source_set(uint8_t which, uint16_t code) {
        SimAnalog::drive_code(which == 0u ? pad_a.name() : pad_b.name(), code, 64);
        SimBus::advance(80);
    }
    static void source_off() {}
    /// The model's counts are exact but for its noise, a count either way, and
    /// the rounding of a voltage in whole microvolts, one more.
    static constexpr uint32_t source_error = 2;
    static constexpr uint32_t repeat = 2;

    static constexpr bool paced = true;
    static constexpr SimAdcTrigger trigger = SimAdcTrigger::pacer;
    static inline SimAdcPacer pacer{};
    static void pace(uint32_t period, uint32_t high) {
        SimBus::idle();
        pacer.start(period, high);
    }
    static void pace_off() {
        SimBus::idle();
        pacer.stop();
    }

    using Ring = BdmaV1RxEngine<SimAdc, 1, 1, uint16_t>;
    using Block = BdmaV1RxEngine<SimAdc, 1, 2, uint16_t>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    using Console = SimConsole;
    static inline SimBench bench{};
    static void blanks() {}
};

/// The least a part has: nothing to make a voltage with, no second point of
/// temperature, and the asynchronous road.
struct SmallDesk : FullDesk {
    static constexpr Road usual{.mode = AdcClockMode::async, .source = SimAdcClock::quarter};
    static constexpr Road slow{.mode = AdcClockMode::async, .source = SimAdcClock::core, .prescaler = AdcPresc::div12};
    static constexpr Road others[]{{.mode = AdcClockMode::pclk_div4},
                                   {.mode = AdcClockMode::async, .source = SimAdcClock::quarter, .prescaler = AdcPresc::div16}};
    static constexpr bool source = false;
    static inline SimBench bench{};
    static void blanks() { SimAdc::Factory::ts_cal2_blank = true; }
};
/// The same with no timer and no DMA.
struct BareDesk : SmallDesk {
    static constexpr bool paced = false;
    using Ring = SimNoEngine;
    using Block = SimNoEngine;
    static inline SimBench bench{};
};

template <typename Desk>
void machine(const SimPace& pace) {
    using Suite = AdcV2Suite<Desk>;
    SimAdc::power_on(pace, SimDmaPace{.beat = 4});
    Desk::blanks();
    Desk::pacer.attach();
    BdmaV1<SimAdc, 1>::bus_clock(true);
    SimBus::handler(SimAdc::line_first, &Suite::ring_isr);
    SimBus::handler(SimAdc::line_pair, &Suite::block_isr);
    SimBus::handler(SimAdc::irq(), &Suite::isr);
    SimPin<FullDesk::pad_a>::analog();
    SimPin<FullDesk::pad_b>::analog();
}

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"slower than a short conversion", {.access = 48, .seed = 9}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
void whole() {
    if (Desk::bench.letters().empty()) {
        AdcV2Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                machine<Desk>(core.pace);
                const SimScore s = Desk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the ADC, version 2, on a desk with everything") { whole<FullDesk>(); }
TEST_CASE("the suite of the ADC, version 2, with the least a part has") { whole<SmallDesk>(); }
TEST_CASE("the suite of the ADC, version 2, with no timer and no DMA") { whole<BareDesk>(); }

TEST_CASE("the letters twice, backwards and in pairs, on a converter powered on once") {
    if (FullDesk::bench.letters().empty()) {
        AdcV2Suite<FullDesk>::letters();
    }
    CHECK(letter_orders(FullDesk::bench, [] { machine<FullDesk>({.access = 8, .jitter = 3, .latency = 6, .seed = 21}); }) == "");
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using One = AdcV2<SimAdc>;
using Config = AdcV2Config<SimAdc>;
// A trigger whose timer the chip has not would leave the converter waiting for
// ever; unarmed, its name stands for nothing.
static_assert(!adc_config_valid(Config{.trigger = SimAdcTrigger::absent, .trigger_edge = AdcEdge::rising}) &&
              adc_config_valid(Config{.trigger = SimAdcTrigger::absent}));
constexpr uint8_t pad_a = FullDesk::channel_a;
constexpr uint8_t pad_b = FullDesk::channel_b;

bool up(const SimPace& pace, const Config& c, uint32_t stated = 16'000'000) {
    machine<FullDesk>(pace);
    FullDesk::source_set(0, 2300);
    FullDesk::source_set(1, 3300);
    return One::init(FullDesk::clock, c, stated);
}
bool near(uint32_t v, uint32_t code) { return v + 2u >= code && v <= code + 2u; }
void clean() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("the calibration's factor less one: init() gives the one back, and stops at seven bits") {
    // 15.3.3, step 4: read less one, "must be incremented by one and written
    // back"; its note: past 0x7F, 0x7F.
    for (const uint8_t due : {uint8_t{0x01}, uint8_t{0x37}, uint8_t{0x7F}, uint8_t{0x80}}) {
        CAPTURE(due);
        SimAdc::factor = due;
        CHECK(up({.access = 8}, {.sample1 = longest}));
        CHECK(One::calibration() == (due > 0x7Fu ? 0x7Fu : due));
        clean();
    }
    SimAdc::factor = 0x37;
}

TEST_CASE("the enable's store lost just after a calibration: given again") {
    for (const AdcPresc p : {AdcPresc::div1, AdcPresc::div16, AdcPresc::div64}) {
        CHECK(up({.access = 1}, {.clock_mode = AdcClockMode::async, .prescaler = p}));
        CHECK(One::flag(AdcFlag::ready));
        clean();
    }
}

TEST_CASE("a clock that stands: every wait ends, and says so") {
    REQUIRE(up({.access = 8}, {.clock_mode = AdcClockMode::async, .sample1 = longest}));
    REQUIRE(One::select_channel(pad_a));
    One::interrupts(AdcFlag::overrun, true);
    REQUIRE(One::vrefint(true));
    One::start();
    SimAdc::model().async(0);
    uint16_t v = 0;
    CHECK_FALSE(One::stop(100));
    CHECK_FALSE(One::disable(100));
    CHECK_FALSE(One::select_channel(pad_b));
    CHECK(One::selected() == pad_a);
    CHECK_FALSE(One::read(v, 100));
    CHECK_FALSE(One::release());
    CHECK(One::bus_clock());
    CHECK(One::interrupts() == AdcFlag::overrun);
    CHECK(One::vrefint());
    (void)SimBus::take_breaches();   // commands to a converter with no clock

    SimAdc::model().async(4);
    REQUIRE(One::disable());
    SimAdc::model().async(0);
    CHECK_FALSE(One::enable(100));
    SimAdc::model().async(4);
    REQUIRE(One::enable());
    REQUIRE(One::disable());
    SimAdc::model().async(0);
    CHECK_FALSE(One::calibrate(100));
    CHECK_FALSE(One::configure({.clock_mode = AdcClockMode::async}));   // a calibration stands
    (void)SimBus::take_breaches();
}

TEST_CASE("channels that are never acknowledged: told, and the converter not started on them") {
    REQUIRE(up({.access = 8}, {.clock_mode = AdcClockMode::async, .sample1 = longest}));
    REQUIRE(One::select_channel(pad_a));
    SimAdc::model().async(0);
    CHECK_FALSE(One::select_channel(pad_b, 100));
    CHECK_FALSE(One::converting());
    SimAdc::model().async(4);
    REQUIRE(One::disable());
    SimAdc::model().async(0);
    // The selector is written again by configure(), which starts the clock:
    // one that stands behind the RCC is what `stated` is here.
    SimAdc::stated_runs = true;
    CHECK_FALSE(One::configure({.clock_mode = AdcClockMode::async, .async_source = SimAdcClock::stated, .ordered_sequence = true}, 0));
    (void)SimBus::take_breaches();
}

TEST_CASE("a wait the kernel refuses: the regulator is not taken for up") {
    machine<FullDesk>({.access = 8});
    SimChip::refuse_waits = true;
    CHECK_FALSE(One::init(FullDesk::clock, {}));
    CHECK_FALSE(One::enabled());
    clean();
}

TEST_CASE("a source whose rate the table does not know: judged by what the program states") {
    const Config c{.clock_mode = AdcClockMode::async, .async_source = SimAdcClock::stated};
    machine<FullDesk>({.access = 8});
    CHECK_FALSE(One::init(FullDesk::clock, c, 8'000'000));   // it does not run
    CHECK_FALSE(One::bus_clock());
    SimAdc::stated_runs = true;
    CHECK_FALSE(One::init(FullDesk::clock, c, 139'999));
    CHECK_FALSE(One::init(FullDesk::clock, c, 35'000'001));
    CHECK(One::init(FullDesk::clock, c, 8'000'000));
    CHECK(One::adc_hz(64'000'000, 8'000'000) == 8'000'000);
    REQUIRE(One::disable());
    // configure() judges by the same statement.
    Config slower = c;
    slower.prescaler = AdcPresc::div64;
    CHECK_FALSE(One::configure(slower));
    slower.prescaler = AdcPresc::div32;
    CHECK(One::configure(slower));
    clean();
}

TEST_CASE("PCLK undivided behind a divided bus is refused") {
    constexpr SimClock<32'000'000> half{};
    const Config c{.clock_mode = AdcClockMode::pclk_div1, .sample1 = longest};
    machine<FullDesk>({.access = 8});
    SimAdc::duty_ok = false;
    CHECK_FALSE(One::clock_ok());
    CHECK_FALSE(One::init(half, c));
    CHECK(One::init(half, {.sample1 = longest}));
    SimAdc::duty_ok = true;
    CHECK(One::clock_ok());
    CHECK(One::init(half, c));
    (void)SimBus::take_breaches();   // the model's own core runs at 64 MHz: too fast for this road
}

TEST_CASE("the supply and the temperature from the factory's words, worked by hand") {
    // The model's words, taken at 3000 mV: VREFINT 1655 (1212 / 3000 x 4096 =
    // 1654.8), the sensor 1038 at 30 degrees (1037.7) and 1379 at 130.
    REQUIRE(up({.access = 8}, {.sample1 = longest}));
    CHECK(One::vdda_mv(1655) == 3000);
    CHECK(One::vdda_mv(1504) == 3301);   // 3000 x 1655 / 1504 = 3301.2
    CHECK(One::vdda_mv(1379) == 3600);   // 3600.4
    CHECK(One::vdda_mv(1501) == 3308);   // 3307.8
    CHECK(One::vdda_mv(0) == 0);
    CHECK(One::temperature_centi_c(1038, 3000) == 3000);
    CHECK(One::temperature_centi_c(1379, 3000) == 13000);
    // The same point at another supply: 944 x 3300 / 3000 = 1038.4.
    CHECK(One::temperature_centi_c(944, 3300) == 3000);
    CHECK(One::temperature_centi_c(1038, 0) == INT32_MIN);
    SimAdc::Factory::ts_cal2_blank = true;
    CHECK(One::temperature_centi_c(1038, 3000) == INT32_MIN);
    CHECK(One::vdda_mv(1655) == 3000);   // which needs the reference's word alone
    SimAdc::Factory::vrefint_blank = true;
    CHECK(One::vdda_mv(1655) == 0);
    clean();
}

TEST_CASE("a conversion stopped at every instant, then one read: a new result") {
    REQUIRE(up({.access = 1}, {.sample1 = AdcSampleTime::cycles7_5}));
    for (uint32_t at = 0; at < 60; ++at) {   // a conversion is 40 cycles of the core and its latency
        REQUIRE(One::select_channel(pad_a));
        One::start();
        SimBus::advance(at);
        CHECK(One::stop());
        REQUIRE(One::select_channel(pad_b));
        CHECK(near(One::read(), 3300));
    }
    clean();
}

TEST_CASE("another channel asked of a running converter at every instant: no result under the wrong name") {
    REQUIRE(up({.access = 1}, {.sample1 = AdcSampleTime::cycles7_5, .continuous = true, .wait = true}));
    REQUIRE(One::select_channel(pad_a));
    One::start();
    bool a = true;
    for (uint32_t at = 0; at < 120; ++at) {
        SimBus::advance(at % 7u * 50u + at);
        a = !a;
        REQUIRE(One::select_channel(a ? pad_a : pad_b));
        while (!One::ready()) {
        }
        CHECK(near(One::result(), a ? 2300 : 3300));
    }
    clean();
}

TEST_CASE("a disable at every instant after an enable") {
    REQUIRE(up({.access = 1}, {.sample1 = AdcSampleTime::cycles7_5}));
    for (uint32_t at = 0; at < 80; ++at) {
        REQUIRE(One::disable());
        REQUIRE(One::enable());
        REQUIRE(One::select_channel(pad_a));
        One::start();
        SimBus::advance(at);
        CHECK(One::disable());
        CHECK_FALSE(One::converting());
    }
    clean();
}

TEST_CASE("auto-off: the converter wakes for each conversion, and is not calibrated on the way") {
    REQUIRE(up({.access = 8}, {.sample1 = AdcSampleTime::cycles7_5, .auto_off = true}));
    REQUIRE(One::select_channel(pad_a));
    const uint32_t before = SimAdc::model().wakes();
    for (uint8_t i = 0; i < 5u; ++i) {
        CHECK(near(One::read(), 2300));
        SimBus::advance(100);
    }
    CHECK(SimAdc::model().wakes() - before == 5u);
    clean();
}

TEST_CASE("the DMA late for the last datum of a sequence: the next start does not take it from it") {
    static uint16_t data[30];
    using Late = FullDesk::Block;
    REQUIRE(up({.access = 1}, {.sample1 = AdcSampleTime::cycles7_5, .ordered_sequence = true, .dma = true, .dma_circular = true}));
    SimAdc::dma_pace({.beat = 30});
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::sequence_ordered(order, 2));
    Late::arm(One::data_address(), One::dma_request);
    REQUIRE(Late::start(std::span<uint16_t>(data)));
    for (uint8_t i = 0; i < 15u; ++i) {
        One::start();
        while (!One::sequence_done()) {
        }
        One::clear_flags(AdcFlag::sequence_done);
    }
    SimBus::advance(200);
    for (uint8_t i = 0; i < 30u; ++i) {
        CAPTURE(i);
        CHECK(near(data[i], i % 2u == 0u ? 2300 : 3300));
    }
    Late::stop();
    clean();
}

TEST_CASE("the DMA late once in a stream, the overrun told by interrupt: no sample under another channel") {
    alignas(4) static uint16_t ring[64];
    static uint32_t entries;
    static uint32_t handed;
    using Ring = FullDesk::Ring;
    using View = HardwareRing<ring, Ring>;
    constexpr uint32_t period = 4000;
    REQUIRE(up({.access = 8}, {.sample1 = AdcSampleTime::cycles39_5, .ordered_sequence = true, .dma = true, .dma_circular = true,
                               .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising,
                               .low_frequency_trigger = true}));   // it rests from the overrun to the way back
    // The natural handler: it looks at the answer, and no more.
    entries = handed = 0;
    SimBus::handler(SimAdc::irq(), [] {
        ++entries;
        handed |= One::isr();
    });
    SimBus::handler(SimAdc::line_first, [] { Ring::count_marks(Ring::service()); });
    SimAdc::Interrupts::enable(SimAdc::irq());
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::sequence_ordered(order, 2));
    Ring::arm(One::data_address(), One::dma_request, ring);
    REQUIRE(Ring::start());
    // The watchdog is off: its enable is there to be left alone.
    One::interrupts(AdcFlag::overrun | AdcFlag::watchdog1, true);
    One::start();
    FullDesk::pace(period, period / 2u);
    SimBus::advance(3u * period + period / 2u);
    CHECK(entries == 0u);
    // A beat longer than a conversion, 208 cycles of the core, for one period.
    SimAdc::dma_pace({.beat = 700});
    SimBus::advance(period);
    SimAdc::dma_pace({.beat = 4});
    SimBus::advance(6u * period);
    const auto in_order = [] {
        for (uint32_t i = 0; i < View::count(); ++i) {
            CAPTURE(i);
            CHECK(near(ring[i], i % 2u == 0u ? 2300 : 3300));
        }
    };
    CHECK(entries == 1u);
    CHECK(handed == AdcFlag::overrun);
    CHECK(One::overrun());
    CHECK_FALSE(One::converting());
    CHECK(One::interrupts() == AdcFlag::watchdog1);
    CHECK(View::count() >= 6u);
    CHECK(View::count() <= 8u);
    in_order();
    // The way back, the timer never stopped.
    CHECK(One::stop());
    Ring::stop();
    One::discard();
    One::interrupts(AdcFlag::overrun, true);
    REQUIRE(Ring::start());
    View::clear();
    One::start();
    SimBus::advance(8u * period);
    CHECK(View::count() >= 14u);
    in_order();
    CHECK(entries == 1u);
    CHECK_FALSE(One::overrun());
    FullDesk::pace_off();
    CHECK(One::stop());
    Ring::stop();
    clean();
}

// The sampler's subscriber: how many samples of each input, and how many that
// are not that input's voltage.
struct Reader : Fsm<Reader, AnalogSample> {
    using Base = Fsm<Reader, AnalogSample>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 8, HostPlatform> queue;
    static inline uint32_t taken[2];
    static inline uint32_t wrong;
    static void init() {
        taken[0] = taken[1] = wrong = 0;
        Base::start(&reading);
    }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status reading(const Event& e) {
        return match(
            e,
            [](AnalogSample s) {
                ++taken[s.index];
                wrong += near(s.value, s.index == 0u ? 2300 : 3300) ? 0u : 1u;
                return Base::handled();
            },
            [](auto) { return Base::handled(); });
    }
};

TEST_CASE("the sampler over this converter, at both paces: every sample under its input's name") {
    using InA = AdcV2In<SimAdc, SimPin<FullDesk::pad_a>, pad_a>;
    using InB = AdcV2In<SimAdc, SimPin<FullDesk::pad_b>, pad_b>;
    using Sampler = AnalogSampler<One, HostPlatform, Subscribers<Reader>, InA{}, InB{}>;
    // Cycles of the core: shorter than some of the cores' handlers, and longer
    // than the 100 us a converter may rest unless its triggers rearm it.
    for (const bool hardware : {false, true}) {
        for (const Core& core : cores) {
            for (const uint32_t period : {900u, 1301u, 4000u, 9000u}) {
                CAPTURE(hardware);
                CAPTURE(core.name);
                CAPTURE(period);
                Config c{.sample1 = AdcSampleTime::cycles39_5, .low_frequency_trigger = true};
                if (hardware) {
                    c.trigger = SimAdcTrigger::pacer;
                    c.trigger_edge = AdcEdge::rising;
                }
                REQUIRE(up(core.pace, c));
                // The handler a program writes (the page's).
                SimBus::handler(SimAdc::irq(), [] {
                    if ((One::isr() & AdcFlag::converted) != 0u) {
                        const uint8_t input = One::selected();
                        post<Sampler>(Sampled{One::result(), input});
                    }
                });
                while (Sampler::queue.pop()) {
                }
                while (Reader::queue.pop()) {
                }
                const uint32_t unknown = Sampler::unknown_inputs();
                Reader::init();
                Sampler::init();
                SimAdc::Interrupts::enable(SimAdc::irq());
                One::interrupts(AdcFlag::converted, true);
                if (hardware) {
                    One::start();
                    FullDesk::pace(period, period / 2u);
                }
                const uint64_t from = SimBus::now();
                uint64_t due = from;
                while (SimBus::now() - from < 100u * 9000u) {
                    if (!hardware && SimBus::now() >= due) {
                        due += period;
                        Sampler::dispatch(Sampler::Event{SamplerTick{}});
                    }
                    if (const auto e = Reader::queue.pop()) {
                        Reader::dispatch(*e);
                    } else if (const auto sampled = Sampler::queue.pop()) {
                        Sampler::dispatch(*sampled);
                    }
                    SimBus::advance(7);
                }
                FullDesk::pace_off();
                CHECK(Reader::wrong == 0u);
                CHECK(Sampler::unknown_inputs() == unknown);
                // Both are walked: a hundred paces of the slowest, half each, and
                // fewer where the core dispatches less often than the pace.
                CHECK(Reader::taken[0] >= 20u);
                CHECK(Reader::taken[1] >= 20u);
                (void)One::stop();
                One::interrupts(AdcFlag::all, false);
                clean();
            }
        }
    }
}

TEST_CASE("a list sampled with two times: each channel its own") {
    REQUIRE(up({.access = 1}, {.sample1 = AdcSampleTime::cycles7_5, .sample2 = longest, .sample2_channels = 1u << pad_b, .ordered_sequence = true, .overrun_overwrite = true}));
    const uint8_t order[3] = {pad_a, pad_b, pad_a};
    REQUIRE(One::sequence_ordered(order, 3));
    const uint64_t t0 = SimBus::now();
    One::start();
    while (!One::sequence_done()) {
    }
    // PCLK / 2: 2 x 20 + 173 ADC cycles, 426 of the core, and the latency.
    const uint64_t took = SimBus::now() - t0;
    CHECK(took >= 426u);
    CHECK(took <= 426u + 20u);
    clean();
}

TEST_CASE("what the hot verbs cost, in accesses") {
    REQUIRE(up({.access = 1}, {.sample1 = longest}));
    REQUIRE(One::select_channel(pad_a));
    const auto cost = [](auto&& verb) {
        const uint64_t before = SimBus::accesses();
        verb();
        return SimBus::accesses() - before;
    };
    CHECK(cost([] { One::start(); }) == 3u);   // the datum and OVR thrown away, ADSTART
    while (!One::ready()) {
    }
    One::interrupts(AdcFlag::converted | AdcFlag::sequence_done, true);
    CHECK(cost([] { CHECK(One::isr() == (AdcFlag::converted | AdcFlag::sequence_done)); }) == 3u);
    CHECK(One::ready());   // left to result()
    CHECK_FALSE(One::sequence_done());
    CHECK(cost([] { CHECK(near(One::result(), 2300)); }) == 1u);
    CHECK(cost([] { CHECK(One::isr() == 0u); }) == 2u);
    REQUIRE(One::disable());
    REQUIRE(One::configure({.sample1 = longest, .dma = true}));
    REQUIRE(One::enable());
    CHECK(cost([] { One::start(); }) == 1u);
    clean();
}

TEST_CASE("the model keeps its own rules: what the driver avoids is a breach") {
    using Cr = AdcV2Regs::Cr;
    const auto broken = [] { return SimBus::take_breaches().size(); };
    REQUIRE(up({.access = 1}, {.sample1 = longest}));
    REQUIRE(One::select_channel(pad_a));
    CHECK(broken() == 0u);
    One::clear_flags(AdcFlag::channels_ready);
    One::regs().CHSELR = 1u << pad_b;
    One::regs().CR = Cr::advregen | Cr::adstart;   // before CCRDY: ignored
    CHECK(broken() == 1u);
    CHECK_FALSE(One::converting());
    SimBus::advance(100);
    One::regs().CHSELR = 1u << pad_a;              // CCRDY not cleared
    CHECK(broken() == 1u);
    SimBus::advance(100);
    One::regs().CFGR1 = AdcV2Regs::Cfgr1::align;   // enabled
    CHECK(broken() >= 1u);
    One::regs().CFGR1 = 0u;
    (void)broken();
    One::start();
    One::regs().SMPR = One::regs().SMPR ^ 1u;      // converting
    CHECK(broken() == 1u);
    One::regs().CR = Cr::advregen | Cr::addis;
    CHECK(broken() == 1u);
    One::interrupts(AdcFlag::overrun, true);       // the same (15.12.2)
    CHECK(broken() == 1u);
    CHECK(One::stop());
    CHECK(broken() == 0u);
    // A rest of 101 us and one of 99, then what rearms the converter (15.4.6).
    const auto rests = [&](const Config& c, uint32_t us) {
        REQUIRE(up({.access = 1}, c));
        REQUIRE(One::select_channel(pad_a));
        (void)One::read();
        SimBus::advance(us * 64u);
        (void)One::read();
        return broken();
    };
    CHECK(rests({.sample1 = longest}, 101) == 1u);
    CHECK(rests({.sample1 = longest}, 99) == 0u);
    CHECK(rests({.sample1 = longest, .low_frequency_trigger = true}, 101) == 0u);
    CHECK(rests({.sample1 = longest, .auto_off = true}, 101) == 0u);
    REQUIRE(up({.access = 1}, {.sample1 = longest}));
    REQUIRE(One::select_channel(pad_a));
    SimBus::advance(101u * 64u);                   // since ADRDY
    (void)One::read();
    CHECK(broken() == 1u);
    // In wait mode the first trigger alone rearms it.
    REQUIRE(up({.access = 1}, {.sample1 = longest, .continuous = true, .wait = true, .low_frequency_trigger = true}));
    REQUIRE(One::select_channel(pad_a));
    One::start();
    SimBus::advance(101u * 64u + 1000u);
    (void)One::result();
    SimBus::advance(100);
    CHECK(broken() == 1u);
}
