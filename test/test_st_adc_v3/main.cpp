// The suite of ST's ADC, version 3 (test/st/adc_v3_suite.hpp), on the
// block's model (brio/host/sim_adc_v3.hpp): the letters a board runs, on two
// machines - a pair of converters that behaves as an STM32H5's, and one alone
// that behaves as an STM32G4's - under cores from one that reads a register
// in a cycle to one that takes two hundred. A letter must pass on all of
// them, and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or see: a group that does not
// stop, a clock that stands, an accumulation interrupted, both data of a pair
// in one DMA beat, a DMA that comes late, how many conversions a result took.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_adc_v3.hpp"
#include "../st/adc_v3_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

/// What the two machines share.
template <typename Table>
struct SimParts {
    using Chip = Table;
    using Clock = SimClock<SimAdcV3::core_hz>;
    static constexpr Clock clock{};
    using Clocks = AdcV3ClockConfig<Chip>;

    static constexpr Clocks usual{.mode = AdcClockMode::hclk_div4};
    static constexpr Clocks others[]{{.mode = AdcClockMode::hclk_div2},
                                     {.mode = AdcClockMode::kernel, .source = SimAdcClock::core, .prescaler = AdcPresc::div6},
                                     {.mode = AdcClockMode::kernel, .source = SimAdcClock::half, .prescaler = AdcPresc::div1},
                                     {.mode = AdcClockMode::kernel, .source = SimAdcClock::core, .prescaler = AdcPresc::div64}};
    /// Every road of the model is a division of the counter's own clock.
    static constexpr std::array<uint16_t, 4> others_error{};
    static constexpr std::array<Clocks, 1> refused{{{.mode = AdcClockMode::kernel, .source = SimAdcClock::stopped}}};

    static constexpr bool source = true;
    /// While it runs the `half` clock is refused, as an STM32H5's DAC has it
    /// for the HSI.
    static bool source_on() {
        SimAdc::source_runs = true;
        return true;
    }
    static void source_off() { SimAdc::source_runs = false; }
    static void put(SimPadName pad, uint16_t code) {
        SimAnalog::drive_code(pad, code, 64);
        SimBus::advance(80);
    }
    /// The model's counts are exact but for its noise, a count either way, and
    /// the rounding of a voltage in whole microvolts, one more.
    static constexpr uint32_t source_error = 2;
    static constexpr uint32_t differential_error = 2;
    static constexpr uint32_t repeat = 2;

    static constexpr bool paced = true;
    static constexpr SimAdcTrigger trigger = SimAdcTrigger::pacer;
    static constexpr SimAdcInjectedTrigger injected_trigger = SimAdcInjectedTrigger::pacer;
    static inline SimAdcPacer pacer{};
    static void pace(uint32_t period, uint32_t high) {
        SimBus::idle();
        pacer.start(period, high);
    }
    static void pace_off() {
        SimBus::idle();
        pacer.stop();
    }

    using Block = SimDmaRx<3, uint16_t>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
};

constexpr uint8_t ring_line = 60;
constexpr uint8_t block_line = 61;

/// A pair, as an STM32H5's.
struct PairDesk : SimParts<SimAdc> {
    static constexpr uint8_t first = 1;
    static constexpr uint8_t second = 2;
    static constexpr SimPinSel pad_a{'A', 4};
    static constexpr SimPinSel pad_b{'A', 5};
    static void source_set(uint8_t which, uint16_t code) { put(which == 0u ? pad_a.name() : pad_b.name(), code); }
    static constexpr AdcInternal<SimAdc> internals[]{{"the supply", SimAdcInput::vrefint, 1, 3280, 3320},
                                                     {"the sensor", SimAdcInput::temperature, 1, 255, 285},
                                                     {"the battery", SimAdcInput::vbat, 4, 2985, 3015},
                                                     {"the core's supply", SimAdcInput::vddcore, 1, 1345, 1355}};
    using Ring = SimAdcRing<1>;
    static void hold_ring(bool on) { Ring::hold(on); }
    static inline SimBench bench{};
    static void power(const SimPace& pace);
};
/// One alone, as an STM32G4's ADC5.
struct LoneDesk : SimParts<SimAdcSingle> {
    static constexpr uint8_t first = 3;
    static constexpr uint8_t second = 0;
    static constexpr SimPinSel pad_a{'A', 4};
    static constexpr SimPinSel pad_b{'B', 0};
    static void source_set(uint8_t which, uint16_t code) { put(which == 0u ? pad_a.name() : pad_b.name(), code); }
    static constexpr AdcInternal<SimAdcSingle> internals[]{{"the supply", SimAdcInput::vrefint, 1, 3280, 3320},
                                                           {"the sensor", SimAdcInput::temperature, 1, 255, 285}};
    using Ring = SimAdcRing<2>;
    static void hold_ring(bool on) { Ring::hold(on); }
    static inline SimBench bench{};
    static void power(const SimPace& pace);
};
/// The same with nothing on its pads, no timer and no DMA.
struct BareDesk : LoneDesk {
    static constexpr bool source = false;
    static constexpr bool paced = false;
    using Ring = SimNoEngine;
    using Block = SimNoEngine;
    static inline SimBench bench{};
};

template <typename Desk>
void machine(const SimPace& pace) {
    using Suite = AdcV3Suite<Desk>;
    using Table = typename Desk::Chip;
    Table::reset(pace, SimDmaPace{.beat = 2});
    SimAdc::half_runs = true;
    Desk::pacer.attach();
    if constexpr (Desk::Ring::present) {
        Desk::Ring::attach(ring_line);
        SimDma::wire(3, block_line);
    }
    SimBus::handler(ring_line, &Suite::ring_isr);
    SimBus::handler(block_line, &Suite::block_isr);
    SimBus::handler(Table::irq(Desk::first), &Suite::isr);
    SimPin<Desk::pad_a>::analog();
    SimPin<Desk::pad_b>::analog();
}
void PairDesk::power(const SimPace& pace) { machine<PairDesk>(pace); }
void LoneDesk::power(const SimPace& pace) { machine<LoneDesk>(pace); }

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
void whole(void (*power)(const SimPace&)) {
    if (Desk::bench.letters().empty()) {
        AdcV3Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power(core.pace);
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

TEST_CASE("the suite of the ADC, version 3, on a pair of converters") { whole<PairDesk>(&PairDesk::power); }
TEST_CASE("the suite of the ADC, version 3, on a converter alone, one datum deep") { whole<LoneDesk>(&LoneDesk::power); }
TEST_CASE("the suite of the ADC, version 3, on a desk with no source, no timer and no DMA") { whole<BareDesk>(&machine<BareDesk>); }

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using One = AdcV3<SimAdc, 1>;
using Two = AdcV3<SimAdc, 2>;
using Both = AdcCommonV3<SimAdc, 1>;
constexpr auto longest = AdcSampleTime::c640_5;
constexpr uint8_t pad_a = 18;
constexpr uint8_t pad_b = 19;

bool up(const SimPace& pace, const AdcV3Config<SimAdc>& c, const AdcV3ClockConfig<SimAdc>& ck = PairDesk::usual) {
    machine<PairDesk>(pace);
    PairDesk::source_set(0, 2300);
    PairDesk::source_set(1, 3300);
    return One::init(PairDesk::clock, c, ck);
}
bool near(uint32_t v, uint32_t code) { return v + 2u >= code && v <= code + 2u; }
void clean() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("a clock that stands: every wait ends, and says so") {
    const AdcV3ClockConfig<SimAdc> half{.mode = AdcClockMode::kernel, .source = SimAdcClock::half};
    REQUIRE(up({.access = 8}, {.sample = longest}, half));
    REQUIRE(One::select_channel(pad_a));
    One::interrupts(AdcFlag::overrun, true);
    const uint32_t cfgr = One::regs().CFGR;
    const uint32_t sqr = One::regs().SQR1;
    One::start();
    SimAdc::common(1).kernel(0);
    uint16_t v = 0;
    CHECK_FALSE(One::stop(100));
    CHECK_FALSE(One::disable(100));
    CHECK_FALSE(One::select_channel(pad_b, 100));
    CHECK_FALSE(One::read(v, 100));
    // release() has no bound of its own: disable()'s, a million reads.
    CHECK_FALSE(One::release());
    CHECK(One::interrupts() == AdcFlag::overrun);
    CHECK(uint32_t{One::regs().CFGR} == cfgr);
    CHECK(uint32_t{One::regs().SQR1} == sqr);
    (void)SimBus::take_breaches();   // commands to a converter with no clock

    SimAdc::common(1).kernel(2);
    CHECK(One::release());
    CHECK(One::regulator_on(PairDesk::clock));
    SimAdc::common(1).kernel(0);
    CHECK_FALSE(One::calibrate(false, 100));
    (void)SimBus::take_breaches();
}

TEST_CASE("stop(spins) of a group whose edge does not come: no more looks than the program allows") {
    REQUIRE(up({.access = 8}, {.sample = longest}, PairDesk::others[3]));
    REQUIRE(One::injected_sequence(&pad_a, 1, SimAdcInjectedTrigger::pacer, AdcEdge::rising));
    One::start_injected();
    const uint64_t t0 = SimBus::now();
    CHECK(One::stop(100));
    // A hundred turns of two reads and a hundred of one; the sequence is 41 792.
    CHECK(SimBus::now() - t0 < 4000u);
    clean();
}

TEST_CASE("stop() of an injected sequence far below HCLK: its end waited for, however long its ranks and its sums are") {
    const uint8_t order[4] = {pad_a, pad_a, pad_a, pad_a};
    REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c2_5}, PairDesk::others[3]));
    REQUIRE(One::sample_time(pad_a, longest));   // and no other channel
    REQUIRE(One::injected_sequence(order, 4));
    One::start_injected();
    CHECK(One::stop());
    CHECK(One::injected_done());
    CHECK(near(static_cast<uint16_t>(One::injected_result(3)), 2300));

    REQUIRE(One::configure({.sample = longest, .oversample_injected = true, .ratio = AdcOversampling::x8}));
    REQUIRE(One::injected_sequence(order, 2));
    One::clear_flags(AdcFlag::injected_done);
    One::start_injected();
    CHECK(One::stop());
    CHECK(One::injected_done());
    CHECK(near(static_cast<uint16_t>(One::injected_result(1)) / 8u, 2300));
    clean();
}

TEST_CASE("the supply and the temperature from the factory's words, worked by hand") {
    // The model's words, taken at 3300 mV: VREFINT 1504, the sensor 943 at
    // 30 degrees and 1254 at 130.
    REQUIRE(up({.access = 8}, {.sample = longest}));
    CHECK(One::vdda_mv(1504) == 3300);
    CHECK(One::vdda_mv(1655) == 2999);   // 3300 x 1504 / 1655 = 2998.9
    CHECK(One::vdda_mv(1379) == 3599);   // 3599.1
    CHECK(One::vdda_mv(0) == 0);
    CHECK(One::temperature_centi_c(943, 3300) == 3000);
    CHECK(One::temperature_centi_c(1254, 3300) == 13000);
    // The same point at two other supplies: 1037 x 3000 / 3300 = 942.7 and
    // 864 x 3600 / 3300 = 942.5, both 943.
    CHECK(One::temperature_centi_c(1037, 3000) == 3000);
    CHECK(One::temperature_centi_c(864, 3600) == 3000);
    CHECK(One::temperature_centi_c(943, 0) == INT32_MIN);
    clean();
}

TEST_CASE("an internal source no converter of the block sees: refused, no switch touched") {
    machine<LoneDesk>({.access = 8});
    using Alone = AdcCommonV3<SimAdcSingle, 3>;
    AdcV3<SimAdcSingle, 3>::bus_clock(true);
    CHECK_FALSE(Alone::internal(SimAdcInput::vbat, true));
    CHECK_FALSE(Alone::internal(SimAdcInput::vddcore, true));
    CHECK(uint32_t{Alone::regs().CCR} == 0u);
    CHECK(Alone::internal(SimAdcInput::vrefint, true));
    CHECK(Alone::internal(SimAdcInput::vrefint));
    clean();
}

TEST_CASE("channel 0's pad, behind a switch of its own: closed by every verb that needs it") {
    constexpr SimPinSel pa0{'A', 0};
    constexpr SimPinSel pa1{'A', 1};
    const uint8_t zero = 0;
    const auto fresh = [&](const AdcV3Config<SimAdc>& c) {
        REQUIRE(up({.access = 8}, c));
        SimPin<pa0>::analog();
        SimPin<pa1>::analog();
        PairDesk::put(pa0.name(), 1000);
        PairDesk::put(pa1.name(), 3000);
    };
    fresh({.sample = longest});
    CHECK(One::select_channel(0));
    CHECK(near(One::read(), 1000));
    CHECK(One::release());
    fresh({.sample = longest});
    CHECK(One::injected_sequence(&zero, 1));
    One::start_injected();
    while (!One::injected_done()) {
    }
    CHECK(near(static_cast<uint16_t>(One::injected_result(0)), 1000));
    CHECK(One::release());
    // Channel 1 differential is PA1 against PA0: a thousand each side of half
    // the reference reads three quarters of the scale.
    fresh({.sample = longest, .differential = 2});
    CHECK(One::select_channel(1));
    CHECK(near(One::read(), 3048));
    CHECK(One::release());
    clean();
}

TEST_CASE("a wait the kernel refuses: the regulator is not taken for up") {
    machine<PairDesk>({.access = 8});
    SimChip::refuse_waits = true;
    CHECK_FALSE(One::init(PairDesk::clock, {}, PairDesk::usual));
    CHECK_FALSE(One::enabled());
    clean();
}

TEST_CASE("a group stopped at every instant of a conversion, then one read: a new result") {
    REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c12_5}));
    for (uint32_t at = 0; at < 130; ++at) {   // a conversion is 100 cycles of the core
        REQUIRE(One::select_channel(pad_a));
        One::start();
        SimBus::advance(at);
        CHECK(One::stop());
        REQUIRE(One::select_channel(pad_b));
        CHECK(near(One::read(), 3300));
    }
    clean();
}

TEST_CASE("another channel asked of a running group at every instant: no result under the wrong name") {
    REQUIRE(up({.access = 1}, {.continuous = true, .auto_delay = true, .sample = AdcSampleTime::c12_5}));
    REQUIRE(One::select_channel(pad_a));
    One::start();
    bool a = true;
    for (uint32_t at = 0; at < 230; ++at) {
        SimBus::advance(at % 7u * 50u + at);
        a = !a;
        REQUIRE(One::select_channel(a ? pad_a : pad_b));
        while (!One::ready()) {
        }
        CHECK(near(One::result(), a ? 2300 : 3300));
    }
    clean();
}

TEST_CASE("an injected sequence at every instant of a regular conversion: both right") {
    REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c12_5}));
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(One::injected_sequence(&pad_b, 1));
    for (uint32_t at = 0; at < 130; ++at) {
        One::clear_flags(AdcFlag::injected_done);
        One::start();
        SimBus::advance(at);
        One::start_injected();
        while (!One::injected_done() || !One::ready()) {
        }
        CHECK(near(One::result(), 2300));
        CHECK(near(static_cast<uint16_t>(One::injected_result(0)), 3300));
    }
    clean();
}

TEST_CASE("a sum interrupted by an injected conversion: begun again or gone on with, as configured") {
    for (const bool resumed : {false, true}) {
        CAPTURE(resumed);
        REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c12_5,
                                   .oversample = true,
                                   .ratio = AdcOversampling::x16,
                                   .shift = 4,
                                   .resumed_oversampling = resumed}));
        REQUIRE(One::select_channel(pad_a));
        REQUIRE(One::injected_sequence(&pad_b, 1));
        const uint32_t before = SimAdc::model(1).conversions();
        One::start();
        SimBus::advance(1050);   // ten conversions of a hundred cycles, and half
        One::start_injected();
        while (!One::ready()) {
        }
        CHECK(near(One::result(), 2300));
        // Sixteen and the injected one; begun again, the ten more.
        CHECK(SimAdc::model(1).conversions() - before == (resumed ? 27u : 17u));
        clean();
    }
}

TEST_CASE("both data of a pair in one beat of the DMA") {
    static uint32_t data[32];
    using Words = SimAdcRing<4, uint32_t>;
    const AdcV3Config<SimAdc> c{
        .overrun_overwrite = true, .trigger = SimAdcTrigger::pacer, .edge = AdcEdge::rising, .sample = longest};
    REQUIRE(up({.access = 8}, c));
    Words::attach(62);
    SimBus::handler(62, [] { Words::count_marks(Words::service()); });
    REQUIRE(One::disable());
    REQUIRE(One::configure(c));
    REQUIRE(Two::init(PairDesk::clock, c, PairDesk::usual));
    REQUIRE(Two::disable());
    REQUIRE(Both::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words, true));
    REQUIRE(One::enable());
    REQUIRE(Two::enable());
    REQUIRE(One::select_channel(pad_a));
    REQUIRE(Two::select_channel(pad_b));
    Words::arm(Both::data_address(), One::dma_request, data, SimDmaPriority{});
    REQUIRE(Words::start());
    One::start();
    PairDesk::pace(4000, 2000);
    while (Words::remaining() > 2u) {
        SimBus::idle();
    }
    PairDesk::pace_off();
    for (uint32_t i = 0; i < 30u; ++i) {
        CAPTURE(i);
        CHECK(near(data[i] & 0xFFFFu, 2300));
        CHECK(near(data[i] >> 16, 3300));
    }
    CHECK(One::stop());
    clean();
}

TEST_CASE("a DMA late for the last datum of a sequence: the next start does not take it from it") {
    static uint16_t data[32];
    using Late = PairDesk::Ring;
    for (const bool waits : {false, true}) {
        CAPTURE(waits);
        REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c12_5}));
        Late::late(60);
        const uint8_t order[2] = {pad_a, pad_b};
        REQUIRE(One::sequence(order, 2));
        REQUIRE(One::claim_stream<Late>(data));
        REQUIRE(Late::start());
        for (uint8_t i = 0; i < 15u; ++i) {
            One::start();
            while (!One::sequence_done()) {
            }
            One::clear_flags(AdcFlag::sequence_done);
            while (waits && One::ready()) {
            }
        }
        SimBus::advance(200);
        CHECK(Late::remaining() == 2u);
        for (uint8_t i = 0; i < 30u; ++i) {
            CAPTURE(i);
            CHECK(near(data[i], i % 2u == 0u ? 2300 : 3300));
        }
        CHECK(One::stop());
        Late::stop();
        // A start with EOC high is what 28.4.15's note forbids: with a stream
        // on the software trigger the program waits for the DMA first.
        if (waits) {
            clean();
        } else {
            CHECK(SimBus::take_breaches().size() == 14u);
        }
    }
}

TEST_CASE("an overrun left standing, one datum deep: the next start clears it") {
    using Three = AdcV3<SimAdcSingle, 3>;
    constexpr uint8_t ch = SimAdcSingle::pad_channel(3, LoneDesk::pad_a.port, LoneDesk::pad_a.pin);
    const uint8_t order[3] = {ch, ch, ch};
    machine<LoneDesk>({.access = 8});
    LoneDesk::source_set(0, 2300);
    REQUIRE(Three::init(LoneDesk::clock, {.sample = longest}, LoneDesk::usual));
    REQUIRE(Three::sequence(order, 3));
    Three::start();
    while (!Three::sequence_done()) {
    }
    CHECK(Three::overrun());
    uint16_t v = 0;
    CHECK(Three::read(v));
    CHECK(near(v, 2300));
    clean();
}

TEST_CASE("the model keeps its own rules: what the driver avoids is a breach") {
    REQUIRE(up({.access = 1}, {.sample = AdcSampleTime::c12_5}));
    REQUIRE(One::select_channel(pad_a));
    One::start();
    while (!One::ready()) {
    }
    One::regs().CR = AdcV3Regs::Cr::advregen | AdcV3Regs::Cr::adstart;
    CHECK(SimBus::take_breaches().size() == 1u);
}
