// The suite of ST's ADC, version 1 (test/st/adc_v1_suite.hpp), on the
// block's model (brio/host/sim_adc_v1.hpp): the letters a board runs, on two
// machines - three converters behind a bus at half the core's clock, and one
// at the core's own - under cores from one that reads a register in a cycle
// to one that takes two hundred. A letter must pass on all of them, and the
// driver must break no rule of the manual on the way: the model lists each
// one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or see: a verb at every instant of
// a conversion, a wait the kernel refuses, a DMA that comes late, an engine
// that refuses, a chip whose factory wrote nothing, the arithmetic worked by
// hand, and util/analog_sampler.hpp over this driver.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <optional>
#include <span>
#include <string>
#include <variant>
#include <vector>

#include "host/sim_adc_v1.hpp"
#include "util/analog_sampler.hpp"
#include "../st/adc_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

constexpr uint8_t ring_line = 60;
constexpr uint8_t block_line = 61;

/// A circular channel that a test starves until it is armed again.
struct SimRing : SimDmaRx<1, uint16_t> {
    template <size_t size>
    static void arm(volatile void* data, uint8_t request, uint16_t (&storage)[size], SimDmaPriority priority) {
        SimDma::hold(1, false);
        SimDmaRx<1, uint16_t>::arm(data, request, storage, priority);
    }
};

template <typename Table>
struct SimDesk {
    using Chip = Table;
    using Clock = typename Table::Clock;
    static constexpr Clock clock{};
    static constexpr uint32_t ceiling = SimAdcV1::max_hz;
    /// The model's voltages: 3.3 V, 27 degrees, 3 V. A count is 0.8 mV of the
    /// supply's 3.3 V over the reference's 1.21 V, a third of a degree.
    static constexpr AdcV1Limits supply{3290, 3310};
    static constexpr AdcV1Limits celsius{2500, 2900};
    static constexpr AdcV1Limits battery{2985, 3015};

    static constexpr bool source = true;
    static constexpr SimPinSel pad_a{'A', 4};
    static constexpr SimPinSel pad_b{'A', 5};
    static constexpr SimPinSel pad_third{'A', 2};
    static bool source_on() { return true; }
    static void source_off() {}
    static void source_set(uint8_t which, uint16_t code) {
        SimAnalog::drive_code(which == 0u ? pad_a.name() : pad_b.name(), code, 64);
        if (which == 0u) {
            SimAnalog::drive_code(pad_third.name(), code, 64);
        }
        SimBus::advance(80);
    }
    /// The model's counts are exact but for its noise, a count either way, and
    /// the rounding of a voltage in whole microvolts, one more.
    static constexpr uint32_t source_error = 2;
    static constexpr uint32_t repeat = 2;

    static constexpr bool paced = true;
    static constexpr SimAdcTrigger trigger = SimAdcTrigger::pacer;
    static constexpr SimAdcInjectedTrigger injected_trigger = SimAdcInjectedTrigger::pacer;
    static inline SimAdcPacer<Table> pacer{};
    static void pace(uint32_t period, uint32_t high) {
        SimBus::idle();
        pacer.start(period, high);
    }
    static void pace_off() {
        SimBus::idle();
        pacer.stop();
    }

    using Ring = SimRing;
    static void starve_ring() { SimDma::hold(1, true); }
    using Block = SimDmaRx<3, uint16_t>;
    using Wide = SimDmaRx<3, uint32_t>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
};

struct ThreeDesk : SimDesk<SimAdc> {
    static inline SimBench bench{};
};
struct AloneDesk : SimDesk<SimAdcAlone> {
    static inline SimBench bench{};
};
/// The figures of a board whose pads carry a load, and nothing joined to the
/// third converter: what the model gives is better, so a letter that fails
/// here wants more than the desk promises.
struct LoadedDesk : SimDesk<SimAdc> {
    static constexpr SimPinSel pad_third{};
    static void source_set(uint8_t which, uint16_t code) {
        SimAnalog::drive_code(which == 0u ? pad_a.name() : pad_b.name(), static_cast<uint16_t>(which == 0u ? code - 80u : code + 140u), 64);
        SimBus::advance(80);
    }
    static constexpr uint32_t source_error = 200;
    static constexpr uint32_t repeat = 5;
    static inline SimBench bench{};
};
/// Nothing on the pads, no timer, no DMA.
template <typename Table>
struct BareDesk : SimDesk<Table> {
    static constexpr bool source = false;
    static constexpr bool paced = false;
    using Ring = SimNoEngine;
    using Block = SimNoEngine;
    using Wide = SimNoEngine;
    static inline SimBench bench{};
};

template <typename Desk>
void machine(const SimPace& pace) {
    using Suite = AdcV1Suite<Desk>;
    using Table = typename Desk::Chip;
    Table::reset(pace, SimDmaPace{.beat = 2});
    Desk::pacer.attach();
    SimDma::wire(1, ring_line);
    SimDma::wire(3, block_line);
    SimBus::handler(ring_line, &Suite::ring_isr);
    SimBus::handler(block_line, &Suite::block_isr);
    SimBus::handler(Table::adc_line, &Suite::isr);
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
    {"slower than a short conversion", {.access = 60, .seed = 9}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}
void clean() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename Desk>
void whole(std::span<const Core> on = cores) {
    if (Desk::bench.letters().empty()) {
        AdcV1Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : on) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                machine<Desk>(core.pace);
                const SimScore s = Desk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                clean();
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the ADC, version 1, on three converters") { whole<ThreeDesk>(); }
TEST_CASE("the suite of the ADC, version 1, on a converter alone") { whole<AloneDesk>(); }
TEST_CASE("the suite of the ADC, version 1, on a desk with no source, no timer and no DMA") { whole<BareDesk<SimAdc>>(); }
TEST_CASE("the same on a converter alone") { whole<BareDesk<SimAdcAlone>>(); }

namespace {
/// The chapter read the other way where it leaves a choice (the model's opening
/// comment): the rank stays when ADON falls, and the first conversion after
/// new thresholds is judged by the old ones.
struct OtherReading {
    OtherReading() { SimAdcV1::rank_kept = SimAdcV1::window_late = true; }
    ~OtherReading() { SimAdcV1::rank_kept = SimAdcV1::window_late = false; }
};
} // namespace

TEST_CASE("the suite on a converter that keeps its rank through ADON and takes its thresholds late") {
    const OtherReading other;
    whole<ThreeDesk>({&cores[0], 3});
}
TEST_CASE("the same on a converter alone, slow cores") {
    const OtherReading other;
    whole<AloneDesk>({&cores[3], 3});
}

TEST_CASE("the suite on a desk with loaded pads and nothing joined to the third converter") {
    AdcV1Suite<LoadedDesk>::letters();
    for (const SimLetter& l : LoadedDesk::bench.letters()) {
        machine<LoadedDesk>({.access = 8, .jitter = 3, .latency = 6, .seed = 21});
        const SimScore s = LoadedDesk::bench.run(l);
        INFO(s.text);
        CHECK(s.fail == 0u);
        clean();
    }
}

TEST_CASE("the letters in every order, the machine powered on once") {
    if (ThreeDesk::bench.letters().empty()) {
        AdcV1Suite<ThreeDesk>::letters();
    }
    CHECK(letter_orders(ThreeDesk::bench, [] { machine<ThreeDesk>({.access = 24, .jitter = 7, .seed = 77}); }) == "");
}

// =============================================================================
// The driver's arithmetic
// =============================================================================

// The smallest divider within the ceiling, at its border and a hertz past it.
static_assert(adc_prescaler_for(72'000'000, 36'000'000) == AdcPrescaler::div2);
static_assert(adc_prescaler_for(72'000'001, 36'000'000) == AdcPrescaler::div4);
static_assert(adc_prescaler_for(90'000'000, 36'000'000) == AdcPrescaler::div4);
static_assert(adc_prescaler_for(90'000'000, 18'000'000) == AdcPrescaler::div6);
static_assert(adc_prescaler_for(90'000'000, 11'250'000) == AdcPrescaler::div8);
static_assert(adc_prescaler_for(4'000'000'000u, 36'000'000) == AdcPrescaler::div8);
static_assert(adc_clock_hz(90'000'000, AdcPrescaler::div6) == 15'000'000u);
static_assert(adc_conversion_cycles(AdcRes::bits12, AdcSampleTime::cycles3) == 15u &&
              adc_conversion_cycles(AdcRes::bits6, AdcSampleTime::cycles480) == 486u);
static_assert(adc_sample_steps(static_cast<AdcRes>(4)) == 0u && adc_sar_cycles(static_cast<AdcRes>(4)) == 0u &&
              adc_sample_cycles(static_cast<AdcSampleTime>(8)) == 0u);

// 13.13.16's list of modes, whole, and the converters each wants.
static constexpr bool modes_right() {
    for (uint32_t code = 0; code < 256u; ++code) {
        const bool dual = code == 1u || code == 2u || code == 5u || code == 6u || code == 7u || code == 9u;
        const bool triple = code == 0x11u || code == 0x12u || code == 0x15u || code == 0x16u || code == 0x17u || code == 0x19u;
        const AdcMulti m = static_cast<AdcMulti>(code);
        if (adc_multi_valid(m, 3) != (code == 0u || dual || triple) || adc_multi_valid(m, 2) != (code == 0u || dual) ||
            adc_multi_valid(m, 1) != (code == 0u)) {
            return false;
        }
    }
    return true;
}
static_assert(modes_right());
// 13.9: mode 1 for triple regular simultaneous, mode 2 for interleaved and dual
// regular simultaneous, mode 3 for interleaved, none for a mode without a
// joined regular group.
static_assert(adc_multi_dma_valid(AdcMulti::triple_regular, AdcMultiDma::mode1) &&
              adc_multi_dma_valid(AdcMulti::triple_regular_injected, AdcMultiDma::mode1) &&
              adc_multi_dma_valid(AdcMulti::triple_regular_alternate, AdcMultiDma::mode1) &&
              !adc_multi_dma_valid(AdcMulti::triple_regular, AdcMultiDma::mode2) &&
              !adc_multi_dma_valid(AdcMulti::triple_interleaved, AdcMultiDma::mode1));
static_assert(adc_multi_dma_valid(AdcMulti::dual_regular, AdcMultiDma::mode2) &&
              adc_multi_dma_valid(AdcMulti::dual_interleaved, AdcMultiDma::mode2) &&
              adc_multi_dma_valid(AdcMulti::triple_interleaved, AdcMultiDma::mode2) &&
              adc_multi_dma_valid(AdcMulti::dual_regular_injected, AdcMultiDma::mode2) &&
              !adc_multi_dma_valid(AdcMulti::dual_regular, AdcMultiDma::mode1) &&
              !adc_multi_dma_valid(AdcMulti::dual_injected, AdcMultiDma::mode2) &&
              !adc_multi_dma_valid(AdcMulti::dual_alternate, AdcMultiDma::mode2));
static_assert(adc_multi_dma_valid(AdcMulti::dual_interleaved, AdcMultiDma::mode3) &&
              adc_multi_dma_valid(AdcMulti::triple_interleaved, AdcMultiDma::mode3) &&
              !adc_multi_dma_valid(AdcMulti::dual_regular, AdcMultiDma::mode3) &&
              !adc_multi_dma_valid(AdcMulti::independent, AdcMultiDma::mode2) &&
              adc_multi_dma_valid(AdcMulti::independent, AdcMultiDma::off));
// A trigger the chip does not have, and one that is not used.
static_assert(!adc_config_valid(AdcV1Config<SimAdc>{.trigger = SimAdcTrigger::absent, .trigger_edge = AdcEdge::rising}) &&
              adc_config_valid(AdcV1Config<SimAdc>{.trigger = SimAdcTrigger::absent}) &&
              !adc_config_valid(AdcV1Config<SimAdc>{.injected_trigger = SimAdcInjectedTrigger::absent,
                                                    .injected_trigger_edge = AdcEdge::both}));

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using One = AdcV1<SimAdc, 1>;
using Two = AdcV1<SimAdc, 2>;
using Three = AdcV1<SimAdc, 3>;
using Shared = AdcCommonV1<SimAdc>;
using Config = AdcV1Config<SimAdc>;
constexpr auto short_one = AdcSampleTime::cycles15;
constexpr uint8_t pad_a = 4;
constexpr uint8_t pad_b = 5;
constexpr uint8_t pad_c = 2;
/// A conversion of 27 cycles of ADCCLK, which is a quarter of the core's
/// clock here, and the latency of either trigger beside it.
constexpr uint32_t one_conversion = 27u * 4u;

void levels() {
    ThreeDesk::source_set(0, 2300);
    ThreeDesk::source_set(1, 3300);
    SimPin<ThreeDesk::pad_a>::analog();
    SimPin<ThreeDesk::pad_b>::analog();
    SimPin<ThreeDesk::pad_third>::analog();
}
bool up(const SimPace& pace, const Config& c) {
    machine<ThreeDesk>(pace);
    levels();
    const bool ok = One::init(ThreeDesk::clock, c);
    One::sample_time_all(short_one);
    return ok;
}
bool near(uint32_t v, uint32_t code) { return v + 2u >= code && v <= code + 2u; }
/// Bounded, so that a datum that never comes is a failure and not a hang.
bool ready() {
    for (uint32_t i = 0; i < 20'000u; ++i) {
        if (One::ready()) {
            return true;
        }
    }
    return false;
}
bool injected_ready() {
    for (uint32_t i = 0; i < 20'000u; ++i) {
        if (One::injected_ready()) {
            return true;
        }
    }
    return false;
}

} // namespace

TEST_CASE("a group stopped at every instant of a conversion, then one read: a new result") {
    REQUIRE(up({.access = 1}, {.scan = true}));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    for (uint32_t at = 0; at < 2u * one_conversion + 40u; ++at) {
        CAPTURE(at);
        const uint8_t order[2] = {pad_a, pad_c};
        REQUIRE(One::regular_sequence(order, 2));
        One::start();
        if (at % 2u != 0u) {
            One::start_injected();
        }
        SimBus::advance(at);
        One::stop();
        CHECK(One::flags() == 0u);
        CHECK_FALSE(One::converting());
        CHECK_FALSE(One::converting_injected());
        REQUIRE(One::select_channel(pad_b));
        uint16_t v = 0;
        CHECK(One::read(v, 2000));
        CHECK(near(v, 3300));
    }
    clean();
}

TEST_CASE("an injected start at every instant of a regular conversion, and the other way round: a group of each") {
    REQUIRE(up({.access = 1}, {}));
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    for (uint32_t at = 0; at < one_conversion + 40u; ++at) {
        for (const bool regular_first : {true, false}) {
            CAPTURE(at);
            CAPTURE(regular_first);
            const uint32_t before = SimAdc::model(1).conversions();
            regular_first ? One::start() : One::start_injected();
            SimBus::advance(at);
            regular_first ? One::start_injected() : One::start();
            REQUIRE(injected_ready());
            REQUIRE(ready());
            CHECK(near(One::result(), 2300));
            CHECK(near(static_cast<uint32_t>(One::injected_result(1)), 3300));
            SimBus::advance(2u * one_conversion);
            CHECK(SimAdc::model(1).conversions() - before == 2u);
            CHECK_FALSE(One::converting());
        }
    }
    clean();
}

TEST_CASE("converting() at every look of a group, until its datum waits") {
    REQUIRE(up({.access = 3}, {.scan = true}));
    const uint8_t order[3] = {pad_a, pad_b, pad_c};
    REQUIRE(One::regular_sequence(order, 3));
    for (uint32_t lap = 0; lap < 3u; ++lap) {
        One::start();
        for (uint8_t i = 0; i < 3u; ++i) {
            while (!One::ready()) {
                REQUIRE((One::converting() || One::ready()));
            }
            CHECK(One::converting() == (i < 2u));   // the last one there: a new sequence may be written
            CHECK(near(One::result(), i == 1u ? 3300u : 2300u));
        }
        CHECK_FALSE(One::converting());
    }
    clean();
}

TEST_CASE("a continuous group of three hundred results: converting() to the end") {
    REQUIRE(up({.access = 1}, {.continuous = true}));
    REQUIRE(One::select_channel(pad_a));
    One::start();
    for (uint32_t i = 0; i < 300u; ++i) {
        CAPTURE(i);
        REQUIRE(ready());
        CHECK(near(One::result(), 2300));
        CHECK(One::converting());
    }
    One::stop();
    // The same past the count's own values: a hundred and fifty pairs, by a timer.
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::configure({.scan = true}));
    REQUIRE(One::regular_sequence(order, 2));
    REQUIRE(One::configure({.scan = true, .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
    ThreeDesk::pace(1000, 500);
    for (uint32_t i = 0; i < 300u; ++i) {
        CAPTURE(i);
        REQUIRE(ready());
        CHECK(near(One::result(), i % 2u == 0u ? 2300 : 3300));
        CHECK(One::converting());
    }
    ThreeDesk::pace_off();
    One::stop();
    clean();
}

TEST_CASE("a software start of a converter that a timer triggers: both groups counted, one after the other") {
    REQUIRE(up({.access = 1}, {.scan = true}));
    REQUIRE(One::select_channel(pad_a));
    const Config armed{.scan = true, .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising};
    REQUIRE(One::configure(armed));
    One::start();
    REQUIRE(ready());
    const uint8_t order[2] = {pad_b, pad_a};
    REQUIRE(One::regular_sequence(order, 2));   // the group's one datum waits: over, and still to be read
    CHECK(near(One::result(), 2300));
    CHECK_FALSE(One::converting());
    One::start();
    for (uint8_t i = 0; i < 2u; ++i) {
        REQUIRE(ready());
        CHECK(near(One::result(), i == 0u ? 3300 : 2300));
    }
    CHECK_FALSE(One::converting());
    ThreeDesk::pace(1000, 500);
    for (uint8_t i = 0; i < 4u; ++i) {
        CAPTURE(i);
        REQUIRE(ready());
        CHECK(near(One::result(), i % 2u == 0u ? 3300 : 2300));
        CHECK(One::converting());
    }
    ThreeDesk::pace_off();
    One::stop();
    clean();
}

TEST_CASE("read_settled(): as many conversions as asked, the last one's datum") {
    REQUIRE(up({.access = 8}, {}));
    REQUIRE(One::select_channel(pad_a));
    for (const uint8_t count : {uint8_t{1}, uint8_t{4}}) {
        const uint32_t before = SimAdc::model(1).conversions();
        CHECK(near(One::read_settled(count), 2300));
        CHECK(SimAdc::model(1).conversions() - before == count);
    }
    clean();
}

TEST_CASE("start_injected() over flags nobody cleared: they are the new group's at once") {
    REQUIRE(up({.access = 1}, {}));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    One::start_injected();
    REQUIRE(injected_ready());
    CHECK(One::flag(AdcFlag::injected_started));
    One::sample_time_all(AdcSampleTime::cycles480);
    One::start_injected();
    CHECK_FALSE(One::flag(AdcFlag::injected_started | AdcFlag::injected_converted));   // three cycles of ADCCLK to its conversion
    CHECK(One::converting_injected());
    REQUIRE(injected_ready());
    CHECK(near(static_cast<uint32_t>(One::injected_result(1)), 3300));
    clean();
}

TEST_CASE("stop() with a timer on the injected group: its edges convert nothing more") {
    REQUIRE(up({.access = 1}, {}));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    REQUIRE(One::configure({.injected_trigger = SimAdcInjectedTrigger::pacer, .injected_trigger_edge = AdcEdge::rising}));
    ThreeDesk::pace(1000, 500);
    REQUIRE(injected_ready());
    One::stop();
    SimBus::advance(5000);
    CHECK(One::flags() == 0u);
    REQUIRE(One::configure(One::config()));
    CHECK(injected_ready());
    ThreeDesk::pace_off();
    One::stop();
    clean();
}

TEST_CASE("an overrun cleared by isr() or by clear_flags(): its group is over, whatever it still owed") {
    for (const bool by_isr : {true, false}) {
        for (const bool with_dma : {true, false}) {
            CAPTURE(by_isr);
            CAPTURE(with_dma);
            REQUIRE(up({.access = 1}, {.scan = true}));
            const uint8_t order[3] = {pad_a, pad_b, pad_c};
            REQUIRE(One::regular_sequence(order, 3));
            static uint16_t ring[16];
            if (with_dma) {   // a DMA so late that it reads the datum after the overrun: EOC falls, STRT stays
                SimDma::pace({.beat = 3u * one_conversion});
                REQUIRE(One::claim_stream<SimRing>(ring));
            }
            One::interrupts(AdcFlag::overrun, by_isr);
            One::start();
            for (uint32_t i = 0; i < 20'000u && !One::overrun(); ++i) {
            }
            REQUIRE(One::overrun());
            SimBus::advance(4u * one_conversion);
            if (by_isr) {
                CHECK(One::isr() == AdcFlag::overrun);
            } else {
                One::clear_flags(AdcFlag::overrun);
            }
            CHECK_FALSE(One::started());
            CHECK_FALSE(One::converting());
            SimBus::advance(10u * one_conversion);
            CHECK_FALSE(One::converting());
            CHECK_FALSE(SimAdc::model(1).busy());
            CHECK(One::select_channel(pad_b));
            One::stop();
            SimRing::stop();
            clean();
        }
    }
}

TEST_CASE("start() over flags nobody cleared: with the DMA off they fall, with it on they are the program's to see") {
    static uint16_t ring[16];
    REQUIRE(up({.access = 1}, {.scan = true}));
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 2));
    One::start();
    SimBus::advance(3u * one_conversion);
    CHECK(One::flags() == (AdcFlag::converted | AdcFlag::started | AdcFlag::overrun));
    One::start();
    CHECK(One::flags() == 0u);   // two cycles of ADCCLK and more to its conversion
    One::stop();
    REQUIRE(One::claim_stream<SimRing>(ring));
    SimDma::hold(1, true);
    One::start();
    SimBus::advance(3u * one_conversion);
    CHECK(One::overrun());
    One::start();
    CHECK(One::flag(AdcFlag::overrun));
    CHECK(One::started());
    SimDma::hold(1, false);
    One::stop();
    SimRing::stop();
    clean();
}

TEST_CASE("an overrun of a triggered sequence taken by isr(): the timer's next groups are counted as before") {
    REQUIRE(up({.access = 1}, {.scan = true}));
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 2));
    REQUIRE(One::configure({.scan = true, .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
    One::interrupts(AdcFlag::overrun, true);
    ThreeDesk::pace(1000, 500);
    for (uint32_t i = 0; i < 20'000u && !One::overrun(); ++i) {
    }
    CHECK(One::isr() == AdcFlag::overrun);
    CHECK_FALSE(One::converting());
    (void)One::result();
    for (uint8_t i = 0; i < 4u; ++i) {
        REQUIRE(ready());
        (void)One::result();
        CHECK(One::converting());
    }
    CHECK_FALSE(One::overrun());
    ThreeDesk::pace_off();
    One::stop();
    clean();
}

TEST_CASE("a sequence verb at every instant of an injected group: refused until its end, and the group whole") {
    REQUIRE(up({.access = 1}, {}));
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    for (uint32_t at = 0; at < one_conversion + 40u; ++at) {
        CAPTURE(at);
        One::start_injected();
        SimBus::advance(at);
        const bool taken = One::select_channel(at % 2u == 0u ? pad_a : pad_c);
        CHECK((!taken || One::injected_ready()));
        REQUIRE(injected_ready());
        CHECK(near(static_cast<uint32_t>(One::injected_result(1)), 3300));
    }
    clean();
}

TEST_CASE("init() under a running timer, at many phases: nothing starts before the converter is stable") {
    static uint16_t ring[16];
    for (uint32_t i = 0; i < 250u; ++i) {
        CAPTURE(i);
        machine<ThreeDesk>({.access = 1});
        levels();
        ThreeDesk::pace(1000, 500);
        SimBus::advance(1000u + 4u * i);
        const Config armed{.trigger = SimAdcTrigger::pacer,
                           .trigger_edge = AdcEdge::rising,
                           .injected_trigger = SimAdcInjectedTrigger::pacer,
                           .injected_trigger_edge = AdcEdge::falling};
        if (i % 2u == 0u) {   // the triggers given to init(): armed when it returns
            CHECK(One::init(ThreeDesk::clock, armed));
            CHECK(One::config().trigger_edge == AdcEdge::rising);
            CHECK(ready());
            CHECK(injected_ready());
        } else {              // the order a stream is brought up in
            CHECK(One::init(ThreeDesk::clock, {}));
            CHECK(One::select_channel(pad_a));
            CHECK(One::configure({.trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
            CHECK(One::claim_stream<SimRing>(ring));
            SimBus::advance(3000);
            CHECK(near(ring[0], 2300));
            CHECK(near(ring[1], 2300));
        }
        ThreeDesk::pace_off();
        One::stop();
        SimRing::stop();
        clean();
    }
}

TEST_CASE("a block given up at every instant, its engine stopped before the converter or after: the next one whole") {
    static uint16_t block[4];
    using Block = SimDmaRx<3, uint16_t>;
    REQUIRE(up({.access = 1}, {.scan = true, .dma = true}));
    const uint8_t order[4] = {pad_a, pad_b, pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 4));
    Block::arm(One::data_address(), SimAdc::dma_request(1));
    for (uint32_t at = 0; at < 3u * one_conversion; ++at) {
        CAPTURE(at);
        REQUIRE(Block::start(std::span<uint16_t>(block, 4)));
        REQUIRE(One::request_block());
        One::start();
        SimBus::advance(at);
        if (at % 2u == 0u) {
            Block::stop();
            SimBus::advance(at % 3u * one_conversion);
            One::stop();
        } else {
            One::stop();
            Block::stop();
        }
        for (uint16_t& v : block) {
            v = 0;
        }
        REQUIRE(Block::start(std::span<uint16_t>(block, 4)));
        SimBus::advance(20);
        CHECK(block[0] == 0u);   // no request stood
        REQUIRE(One::request_block());
        One::start();
        SimBus::advance(5u * one_conversion);
        for (uint8_t i = 0; i < 4u; ++i) {
            CAPTURE(i);
            CHECK(near(block[i], i % 2u == 0u ? 2300 : 3300));
        }
        CHECK_FALSE(One::overrun());
    }
    One::stop();
    Block::stop();
    clean();
}

TEST_CASE("both sequences cut in their middle by stop() and by init(): from the first rank, whichever way ADON is read") {
    for (const bool kept : {false, true}) {
        for (const bool by_init : {false, true}) {
            CAPTURE(kept);
            CAPTURE(by_init);
            const OtherReading other;
            SimAdcV1::rank_kept = kept;
            const Config c{.scan = true, .injected_discontinuous = true};
            REQUIRE(up({.access = 1}, c));
            const uint8_t order[3] = {pad_a, pad_b, pad_b};
            REQUIRE(One::regular_sequence(order, 3));
            REQUIRE(One::injected_sequence(order, 3));
            One::start_injected();   // the first of the three, a rank a start
            SimBus::advance(2u * one_conversion);
            One::start();
            REQUIRE(ready());
            CHECK(near(One::result(), 2300));
            if (by_init) {
                REQUIRE(One::init(ThreeDesk::clock, c));
            } else {
                One::stop();
            }
            CHECK(One::sequence_length() == 3u);
            CHECK(One::injected_length() == 3u);
            One::start();
            for (uint8_t i = 0; i < 3u; ++i) {
                REQUIRE(ready());
                CHECK(near(One::result(), i == 0u ? 2300 : 3300));
            }
            for (uint8_t i = 0; i < 3u; ++i) {
                CHECK_FALSE(One::injected_ready());
                One::start_injected();
                SimBus::advance(2u * one_conversion);
            }
            CHECK(One::injected_ready());
            CHECK(near(static_cast<uint32_t>(One::injected_result(1)), 2300));
            CHECK(near(static_cast<uint32_t>(One::injected_result(2)), 3300));
            clean();
        }
    }
}

TEST_CASE("automatic injection with the regular data to the DMA: each round's end its own") {
    static uint16_t block[2];
    using Block = SimDmaRx<3, uint16_t>;
    REQUIRE(up({.access = 1}, {.scan = true, .auto_injected = true, .dma = true, .dma_continuous_requests = true}));
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 2));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    Block::arm(One::data_address(), SimAdc::dma_request(1));
    REQUIRE(Block::start(std::span<uint16_t>(block, 2)));
    REQUIRE(One::request_block());
    for (uint8_t lap = 0; lap < 3u; ++lap) {
        One::start();
        CHECK_FALSE(One::flag(AdcFlag::injected_converted | AdcFlag::injected_started));
        SimBus::advance(2u * one_conversion + 40u);
        CHECK_FALSE(One::injected_ready());
        REQUIRE(injected_ready());
        CHECK(near(static_cast<uint32_t>(One::injected_result(1)), 3300));
        CHECK(near(block[0], 2300));
        CHECK(near(block[1], 3300));
        Block::stop();
        REQUIRE(Block::start(std::span<uint16_t>(block, 2)));
    }
    CHECK_FALSE(One::overrun());
    // power_off() leaves the configuration standing, the DMA's bit with it.
    One::power_off();
    REQUIRE(One::power_on(ThreeDesk::clock));
    CHECK((uint32_t{One::regs().CR2} & (AdcV1Regs::Cr2::dma | AdcV1Regs::Cr2::dds)) == (AdcV1Regs::Cr2::dma | AdcV1Regs::Cr2::dds));
    One::stop();
    Block::stop();
    clean();
}

TEST_CASE("data taken by the interrupt while the main program starts them") {
    for (const uint32_t access : {1u, 6u, 25u}) {
        CAPTURE(access);
        REQUIRE(up({.access = access, .jitter = 5, .latency = 9, .seed = 21}, {.scan = true}));
        static std::vector<uint16_t> got;
        got.clear();
        SimBus::handler(SimAdc::adc_line, [] {
            CHECK(Two::isr() == 0u);   // the line is every converter's
            if ((One::isr() & AdcFlag::converted) != 0u) {
                got.push_back(One::result());
                CHECK(One::converting() == (got.size() % 2u == 1u));   // the first of two: one is still owed
            }
        });
        Two::bus_clock(true);
        One::sample_time_all(AdcSampleTime::cycles480);
        const uint8_t order[2] = {pad_a, pad_b};
        REQUIRE(One::regular_sequence(order, 2));
        One::interrupts(AdcFlag::converted, true);
        SimBus::enable(SimAdc::adc_line);
        for (uint32_t i = 0; i < 10u; ++i) {
            One::start();
            CHECK(One::converting());
            while (got.size() < 2u * (i + 1u)) {
                SimBus::idle();
            }
            CHECK_FALSE(One::converting());
        }
        SimBus::disable(SimAdc::adc_line);
        REQUIRE(got.size() == 20u);
        for (uint32_t i = 0; i < 20u; ++i) {
            CHECK(near(got[i], i % 2u == 0u ? 2300 : 3300));
        }
        clean();
    }
}

TEST_CASE("a wait the kernel refuses: init() and power_on() say so") {
    machine<ThreeDesk>({.access = 8});
    SimChip::refuse_waits = true;
    CHECK_FALSE(One::init(ThreeDesk::clock, {}));
    CHECK(One::powered());
    One::power_off();
    CHECK_FALSE(One::power_on(ThreeDesk::clock));
    CHECK(One::power_on(ThreeDesk::clock));   // on already: nothing to wait for
    One::stop();                              // whose wait is no clock's
    CHECK(One::powered());
    clean();
}

namespace {
struct SlowClock {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = 2'000'000;   // PCLK2 at half of it, over 2: 500 kHz
};
struct LeastClock {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = 2'400'000;   // 600 kHz, the data sheet's least
};
} // namespace

TEST_CASE("a bus too slow for the converter: init() refuses, and opens nothing") {
    machine<ThreeDesk>({.access = 8});
    CHECK_FALSE(One::init(SlowClock{}, {}));
    CHECK_FALSE(One::bus_clock());
    CHECK(One::init(LeastClock{}, {}));
}

TEST_CASE("the supply and the temperature from the factory's words, worked by hand") {
    // The model's words, taken at 3300 mV: VREFINT 1502 (1.21 V), the sensor
    // 959 at 30 degrees (0.7725 V) and 1207 at 110 (0.9725 V).
    machine<ThreeDesk>({.access = 8});
    REQUIRE(SimAdc::Factory::vrefint_cal() == 1502);
    REQUIRE(SimAdc::Factory::ts_cal1() == 959);
    REQUIRE(SimAdc::Factory::ts_cal2() == 1207);
    CHECK(One::vdda_mv(1502) == 3300);
    CHECK(One::vdda_mv(1652) == 3000);   // 3300 x 1502 / 1652 = 3000.4
    CHECK(One::vdda_mv(1377) == 3600);   // 3599.6
    CHECK(One::vdda_mv(0) == 0);
    CHECK(One::temperature_centi_c(959, 3300) == 3000);
    CHECK(One::temperature_centi_c(1207, 3300) == 11000);
    CHECK(One::temperature_centi_c(897, 3300) == 1000);     // 62 counts below, 80 degrees in 248
    CHECK(One::temperature_centi_c(1055, 3000) == 3000);    // 1055 x 3000 / 3300 = 959.1
    CHECK(One::temperature_centi_c(959, 0) == 0);
    CHECK(One::temperature_centi_c_typical(760) == 2500);
    CHECK(One::temperature_centi_c_typical(885) == 7500);   // 125 mV above at 2.5 a degree
    CHECK(One::temperature_centi_c_typical(660) == -1500);
    SimAdc::Factory::missing = true;
    CHECK(One::vdda_mv(1502) == 0);
    CHECK(One::temperature_centi_c(959, 3300) == 0);
    clean();
}

TEST_CASE("release() and power_off() of one converter: its siblings and the common block are not touched") {
    REQUIRE(up({.access = 8}, {}));
    REQUIRE(Two::init(ThreeDesk::clock, {}));
    Shared::internal_sources(true);
    REQUIRE(Two::select_channel(pad_b));
    const uint32_t ccr = Shared::regs().CCR;
    One::release();
    CHECK(uint32_t{Shared::regs().CCR} == ccr);
    uint16_t v = 0;
    CHECK(Two::read(v));
    CHECK(near(v, 3300));
    REQUIRE(One::init(ThreeDesk::clock, {}));
    One::start();
    One::power_off();
    CHECK_FALSE(One::converting());
    CHECK(Two::read(v));
    CHECK(near(v, 3300));
    Shared::release();
    CHECK(uint32_t{Shared::regs().CCR} == 0u);
    clean();
}

TEST_CASE("power_off(), then power_on(): the converter starts nothing by itself") {
    REQUIRE(up({.access = 8}, {}));
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    One::start();
    One::start_injected();
    One::power_off();
    SimBus::advance(100);
    CHECK(One::power_on(ThreeDesk::clock));
    One::clear_flags(AdcFlag::all);
    SimBus::advance(4u * one_conversion);
    CHECK(One::flags() == 0u);
    clean();
}

TEST_CASE("a pad of the third converter alone, by a stated channel") {
    REQUIRE(up({.access = 8}, {}));
    constexpr SimPinSel pf6{'F', 6};
    using Foreign = AdcV1In<SimAdc, SimPin<pf6>, 4>;
    SimAnalog::drive_code(pf6.name(), 1100);
    REQUIRE(Three::init(ThreeDesk::clock, {}));
    Foreign::claim();
    CHECK(SimPads::mode(pf6.name()) == SimPadMode::analog);
    CHECK(Three::select_sync(Foreign{}));
    CHECK(near(Three::read(), 1100));
    // PA4 is channel 4 of the other two.
    REQUIRE(Two::init(ThreeDesk::clock, {}));
    CHECK(Two::select_sync(AdcV1In<SimAdc, SimPin<ThreeDesk::pad_a>>{}));
    CHECK(near(Two::read(), 2300));
    clean();
}

TEST_CASE("an engine that refuses the ring: no request, and the program is told") {
    static uint16_t ring[16];
    REQUIRE(up({.access = 8}, {.trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
    REQUIRE(One::select_channel(pad_a));
    SimAdc::refuse_rings = true;
    ThreeDesk::pace(4000, 2000);
    CHECK_FALSE(One::claim_stream<SimRing>(ring));
    CHECK_FALSE(One::restart_stream<SimRing>(ring));
    CHECK_FALSE(One::config().dma);
    SimBus::advance(20'000);
    CHECK(One::flags() == 0u);
    CHECK(SimDma::beats(1) == 0u);
    SimAdc::refuse_rings = false;
    CHECK(One::claim_stream<SimRing>(ring));
    SimBus::advance(20'000);
    CHECK(SimDma::beats(1) >= 4u);
    SimAdc::refuse_rings = true;   // a restart refused: the requests of the stream before are off
    CHECK_FALSE(One::restart_stream<SimRing>(ring));
    CHECK((uint32_t{One::regs().CR2} & (AdcV1Regs::Cr2::dma | AdcV1Regs::Cr2::dds)) == 0u);
    SimAdc::refuse_rings = false;
    ThreeDesk::pace_off();
    One::stop();
    SimRing::stop();
    clean();
}

TEST_CASE("a stream restarted at every instant under a running timer: from the first rank, at the ring's start") {
    static uint16_t ring[16];
    REQUIRE(up({.access = 1}, {.scan = true}));
    const uint8_t order[3] = {pad_a, pad_b, pad_b};
    REQUIRE(One::regular_sequence(order, 3));
    REQUIRE(One::configure({.scan = true, .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
    REQUIRE(One::claim_stream<SimRing>(ring));
    ThreeDesk::pace(1000, 500);
    for (uint32_t i = 0; i < 260u; ++i) {
        CAPTURE(i);
        SimBus::advance(1000u + i * 7u);
        for (uint16_t& v : ring) {
            v = 0;
        }
        REQUIRE(One::restart_stream<SimRing>(ring));
        SimBus::advance(2500);
        CHECK(near(ring[0], 2300));
        CHECK(near(ring[1], 3300));
        CHECK(near(ring[2], 3300));
        CHECK(near(ring[3], 2300));
        CHECK_FALSE(One::overrun());
    }
    // No edge, no start: a restart of a triggered stream waits for the timer.
    ThreeDesk::pace_off();
    ring[0] = 0;
    REQUIRE(One::restart_stream<SimRing>(ring));
    SimBus::advance(3000);
    CHECK(One::flags() == 0u);
    CHECK(ring[0] == 0u);
    One::stop();
    SimRing::stop();
    clean();
}

TEST_CASE("a triggered stream of several ranks: converting() at every look from its first edge") {
    static uint16_t ring[16];
    REQUIRE(up({.access = 1}, {.scan = true}));
    SimDma::pace({.beat = 60});   // a datum waits that long for the DMA, EOC up
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 2));
    REQUIRE(One::configure({.scan = true, .trigger = SimAdcTrigger::pacer, .trigger_edge = AdcEdge::rising}));
    REQUIRE(One::claim_stream<SimRing>(ring));
    CHECK_FALSE(One::converting());
    ThreeDesk::pace(1000, 500);
    while (!One::started()) {
        REQUIRE(SimDma::beats(1) == 0u);
    }
    uint32_t waiting = 0;
    for (uint32_t i = 0; i < 2000u; ++i) {
        waiting += One::ready() ? 1u : 0u;
        REQUIRE(One::converting());
    }
    CHECK(waiting > 50u);
    CHECK_FALSE(One::overrun());
    ThreeDesk::pace_off();
    One::stop();
    SimRing::stop();
    clean();
}

TEST_CASE("a DMA late for the last datum: the next software start does not take it from it") {
    static uint16_t ring[16];
    REQUIRE(up({.access = 1}, {.scan = true}));
    SimDma::pace({.beat = 60});
    const uint8_t order[2] = {pad_a, pad_b};
    REQUIRE(One::regular_sequence(order, 2));
    REQUIRE(One::claim_stream<SimRing>(ring));
    for (uint8_t i = 0; i < 7u; ++i) {
        One::start();
        SimBus::advance(2u * one_conversion + 30u);   // the second datum there, its beat not yet made
        CHECK(One::ready());
    }
    SimBus::advance(2u * one_conversion);
    for (uint8_t i = 0; i < 14u; ++i) {
        CAPTURE(i);
        CHECK(near(ring[i], i % 2u == 0u ? 2300 : 3300));
    }
    One::stop();
    SimRing::stop();
    clean();
}

TEST_CASE("three converters interleaved, two data a word: the storage order of 13.9") {
    static uint32_t words[3];
    REQUIRE(up({.access = 8}, {}));
    REQUIRE(Two::init(ThreeDesk::clock, {}));
    REQUIRE(Three::init(ThreeDesk::clock, {}));
    Two::sample_time_all(short_one);
    Three::sample_time_all(short_one);
    SimAnalog::drive_code({'A', 1}, 700);
    SimPin<SimPinSel{'A', 1}>::analog();
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(Two::select_channel(pad_b));
    REQUIRE(Three::select_channel(1));
    REQUIRE(Shared::interleave_delay(6));
    REQUIRE(Shared::multi(AdcMulti::triple_interleaved));
    using Words = SimDmaRx<3, uint32_t>;
    Words::arm(Shared::data_address(), SimAdc::dma_request(1));
    REQUIRE(Words::start(std::span<uint32_t>(words, 3)));
    REQUIRE(Shared::multi_dma(AdcMultiDma::mode2, false));
    One::start();
    SimBus::advance(2000);
    One::start();
    SimBus::advance(2000);
    CHECK(SimDma::beats(3) == 3u);
    CHECK((near(words[0] & 0xFFFFu, 2300) && near(words[0] >> 16, 3300)));   // 2 & 1
    CHECK((near(words[1] & 0xFFFFu, 700) && near(words[1] >> 16, 2300)));    // 1 & 3
    CHECK((near(words[2] & 0xFFFFu, 3300) && near(words[2] >> 16, 700)));    // 3 & 2
    clean();
}

namespace {
/// The one subscriber of the sampler, whose events are looked at in its queue.
struct Reader : Fsm<Reader, AnalogSample> {
    using Base = Fsm<Reader, AnalogSample>;
    using Event = typename Base::Event;
    static inline EventQueue<Event, 16, HostPlatform> queue;
};
using InA = AdcV1In<SimAdc, SimPin<ThreeDesk::pad_a>>;
using InB = AdcV1In<SimAdc, SimPin<ThreeDesk::pad_b>>;
using Sampler = AnalogSampler<One, HostPlatform, Subscribers<Reader>, InA{}, SimAdcInput::vrefint, InB{}>;
} // namespace

TEST_CASE("util/analog_sampler.hpp over the driver: every sample its own input's") {
    REQUIRE(up({.access = 8}, {}));
    Shared::internal_sources(true);
    One::sample_time_all(AdcSampleTime::cycles480);
    SimBus::advance(2000);
    TimeEvents<HostPlatform>::clear_all();
    SimBus::handler(SimAdc::adc_line, [] {
        if ((One::isr() & AdcFlag::converted) != 0u) {
            const uint16_t v = One::result();
            post<Sampler>(Sampled{v, One::selected()});
        }
    });
    One::interrupts(AdcFlag::converted, true);
    SimBus::enable(SimAdc::adc_line);
    Sampler::init();
    for (uint8_t i = 0; i < 12u; ++i) {
        CAPTURE(i);
        Sampler::dispatch(SamplerTick{});
        std::optional<Sampler::Event> e;
        for (uint32_t k = 0; k < 5000u && !e; ++k) {
            SimBus::idle();
            e = Sampler::queue.pop();
        }
        REQUIRE(e.has_value());
        Sampler::dispatch(*e);
        const auto got = Reader::queue.pop();
        REQUIRE(got.has_value());
        const AnalogSample s = std::get<AnalogSample>(*got);
        CHECK(s.index == i % 3u);
        CHECK(near(s.value, i % 3u == 0u ? 2300 : i % 3u == 1u ? 1502 : 3300));
    }
    CHECK(Sampler::unknown_inputs() == 0u);
    clean();
}

TEST_CASE("the model keeps its own rules: what the driver avoids is a breach") {
    const auto breaks = [](auto act) {
        REQUIRE(up({.access = 1}, {}));
        REQUIRE(One::select_channel(pad_a));
        act();
        return SimBus::take_breaches().size();
    };
    using Cr2 = AdcV1Regs::Cr2;
    using Cr1 = AdcV1Regs::Cr1;
    auto& r = One::regs();
    CHECK(breaks([] {}) == 0u);
    CHECK(breaks([&] { One::start(); SimBus::advance(60); One::start(); }) == 1u);
    CHECK(breaks([&] { r.CR2 = Cr2::swstart; }) == 1u);
    CHECK(breaks([&] { r.CR2 = 0u; SimBus::advance(100); r.CR2 = Cr2::adon; r.CR2 = Cr2::adon | Cr2::swstart; }) == 1u);
    CHECK(breaks([&] { r.CR2 = 0u; r.CR2 = Cr2::adon; }) == 1u);
    CHECK(breaks([&] { One::start(); r.CR1 = Cr1::res.of(1); }) == 1u);
    CHECK(breaks([&] { One::start(); SimBus::advance(20); One::sample_time(pad_a, AdcSampleTime::cycles3); }) == 1u);
    CHECK(breaks([&] { One::start(); Shared::prescaler(AdcPrescaler::div8); }) == 1u);
    CHECK(breaks([&] { r.CR1 = Cr1::discen | Cr1::jdiscen; }) == 1u);
    CHECK(breaks([&] { r.SR = ~0u; }) == 1u);
    CHECK(breaks([&] { Shared::prescaler(AdcPrescaler::div2); One::start(); }) == 0u);   // 24 MHz
    CHECK(breaks([&] { SimPin<ThreeDesk::pad_a>::output(); One::start(); SimBus::advance(60); }) == 1u);
    CHECK(breaks([&] { One::bus_clock(false); (void)One::ready(); }) == 1u);
}
