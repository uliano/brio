// The suite of ST's Chrom-Art accelerator, version 1
// (test/st/dma2d_v1_suite.hpp), on the block's model
// (brio/host/sim_dma2d_v1.hpp): every letter, on cores of several speeds and
// under engines that take what the manual leaves open one way and the other.
// A letter must pass on all of them, and the driver must break no rule of
// the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can do: the verbs of CR called at every
// instant of a transfer's end; the driver's pixel arithmetic held against
// the model's, value by value; the register accesses of each verb; and the
// model's own rules, broken one by one.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_dma2d_v1.hpp"
#include "../st/dma2d_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

using Chip = SimDma2d;
using Dma2d = Dma2dV1<Chip>;
using Regs = Dma2dV1Regs;

struct Desk {
    using Chip = SimDma2d;
    using Clock = SimClock<64'000'000>;
    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static uint32_t address(const volatile void* at) { return SimMemory::address(at); }
    static void memory_read() { SimMemory::core_read(); }
    static constexpr uint32_t unreachable = 0x1000'0000;
    using Console = SimConsole;
    static inline SimBench bench{};
};
using Suite = Dma2dV1Suite<Desk>;

struct Machine {
    const char* name;
    SimPace pace;
    SimDma2dPace engine;
};
constexpr Machine machines[] = {
    {"a register every cycle", {.access = 1}, {}},
    {"a Cortex-M's pace, the flag before START's fall, lines from 0",
     {.access = 8, .jitter = 3, .latency = 6, .seed = 7},
     {.latency = 9, .jitter = 7, .apart = 40, .flag_first = true, .first_line = 0}},
    {"slower, bursts of four pixels", {.access = 24, .jitter = 12, .latency = 40, .seed = 3},
     {.latency = 1, .burst = 4, .apart = 3, .abort_waits = true}},
    {"very slow, bursts of 64 pixels", {.access = 200, .jitter = 50, .seed = 9},
     {.latency = 30, .burst = 64, .apart = 90, .flag_first = true}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

void power(const Machine& m) {
    Chip::power(m.pace, m.engine);
    Suite::each_buffer([](volatile void* at, size_t bytes) { (void)SimMemory::place(at, bytes); });
    SimBus::handler(Chip::irq(), &Suite::isr);
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
}
void judge(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(std::string(1, l.key));
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass > 0u);
    CHECK(s.skipped == 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

// The cycles of a read of memory: none, a Cortex-M's loop over an SRAM, and
// ten times as many as a word of the slow fill takes to be written.
constexpr uint32_t memories[] = {0, 9, 200};

TEST_CASE("the suite, each letter from power-on, twice") {
    for (const Machine& m : machines) {
        SUBCASE(m.name) {
            for (const uint32_t cycles : memories) {
                INFO("a read of memory in " << cycles << " cycles");
                SimMemory::read_cycles = cycles;
                power(m);
                const auto letters = Desk::bench.letters();
                for (const SimLetter& l : letters) {
                    power(m);
                    judge(l);
                    judge(l);
                }
            }
            SimMemory::read_cycles = 0;
        }
    }
}

TEST_CASE("the suite in one run, then backwards, with no power cycle") {
    for (const Machine& m : machines) {
        SUBCASE(m.name) {
            power(m);
            auto letters = Desk::bench.letters();
            for (int pass = 0; pass < 2; ++pass) {
                for (const SimLetter& l : letters) {
                    judge(l);
                }
                std::reverse(letters.begin(), letters.end());
            }
        }
    }
}

// =============================================================================
// What no board shows
// =============================================================================

namespace {

alignas(16) uint32_t source[1024];
alignas(16) uint32_t target[1024];
uint32_t from = 0;
uint32_t to = 0;

void bare(const SimPace& pace = {.access = 8}, const SimDma2dPace& engine = {}) {
    Chip::power(pace, engine);
    from = SimMemory::place(source, sizeof source);
    to = SimMemory::place(target, sizeof target);
    std::fill(std::begin(target), std::end(target), 0u);
    Dma2d::init();
}
uint64_t accesses(void (*fn)()) {
    const uint64_t before = SimBus::accesses();
    fn();
    return SimBus::accesses() - before;
}
void run_out() { SimBus::advance(1'000'000); }

} // namespace

TEST_CASE("a verb of CR at every instant of a transfer: it runs once") {
    // Each verb reads CR and writes it back; START falls in between at some
    // of these instants, and written back it would run the transfer again.
    struct Verb {
        const char* name;
        void (*call)();
    };
    static constexpr Verb verbs[]{
        {"an enable set", [] { Dma2d::interrupt(Dma2dEvent::transfer_error, true); }},
        {"an enable cleared", [] { Dma2d::interrupt(Dma2dEvent::transfer_error, false); }},
        {"suspend, resume", [] {
             Dma2d::suspend(true);
             Dma2d::suspend(false);
         }},
        {"abort", [] { Dma2d::abort(); }},
    };
    for (const bool first : {false, true}) {
        for (const Verb& v : verbs) {
            INFO(v.name << (first ? ", the flag first" : ", START first"));
            for (uint64_t instant = 0; instant < 140; ++instant) {
                bare({.access = 8}, {.flag_first = first});
                REQUIRE(Dma2d::fill({.address = to}, 0xFFFF'FFFFu, {16, 4}));
                SimBus::advance(instant);
                v.call();
                run_out();
                const bool aborted = v.call == verbs[3].call;
                CHECK(Chip::block.transfers() == 1u);
                CHECK_FALSE(Dma2d::busy());
                CHECK((aborted || Dma2d::flag(Dma2dEvent::transfer_complete)));
                CHECK((aborted || target[63] == 0xFFFF'FFFFu));
                Dma2d::clear(Regs::Isr::all);
                // Whatever is left of the verb, the next transfer is whole.
                REQUIRE(Dma2d::fill({.address = to}, 0x1234'5678u, {16, 4}));
                run_out();
                CHECK(Chip::block.transfers() == 2u);
                CHECK(target[63] == 0x1234'5678u);
                CHECK(Dma2d::flag(Dma2dEvent::transfer_complete));
            }
        }
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the handler's body at every instant: every flag is given once") {
    for (uint64_t instant = 0; instant < 400; ++instant) {
        bare();
        Dma2d::watermark(3);
        REQUIRE(Dma2d::fill({.address = to}, 1, {16, 4}));
        SimBus::advance(instant);
        const uint32_t first = Dma2d::isr();
        run_out();
        const uint32_t rest = Dma2d::isr();
        CHECK((first & rest) == 0u);
        CHECK((first | rest) == (dma2d_event_mask(Dma2dEvent::watermark) | dma2d_event_mask(Dma2dEvent::transfer_complete)));
        CHECK(Dma2d::flags() == 0u);
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a verb that starts, at every instant of the transfer before it: refused, or whole") {
    for (uint64_t instant = 0; instant < 140; ++instant) {
        bare();
        REQUIRE(Dma2d::fill({.address = to}, 0x1111'1111u, {16, 4}));
        SimBus::advance(instant);
        const bool accepted = Dma2d::fill({.address = to + 1024u}, 0x2222'2222u, {16, 4});
        run_out();
        CHECK(target[63] == 0x1111'1111u);
        CHECK(target[256 + 63] == (accepted ? 0x2222'2222u : 0u));
        CHECK(Chip::block.transfers() == (accepted ? 2u : 1u));
        CHECK(Chip::block.dropped() == 0u);
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a START beside a table's load is dropped, and the driver says accepted") {
    // The program's to avoid: the head of st/dma2d_v1.hpp says so.
    bare();
    REQUIRE(Dma2d::load_clut({.clut_address = from, .clut_entries = 256}));
    CHECK(Dma2d::load_clut({.clut_address = from, .clut_entries = 256}, false));
    CHECK(Chip::block.dropped() == 1u);
    run_out();
    CHECK_FALSE(Dma2d::clut_busy(false));
    CHECK(Dma2d::flags() == dma2d_event_mask(Dma2dEvent::clut_transfer_complete));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a SUSP left standing: the next transfer clears it, a table's load does not") {
    // What an engine at rest does with the bit the manual does not say; the
    // model keeps it. Letter m prints the chip's answer.
    bare();
    Dma2d::suspend(true);
    REQUIRE(Dma2d::fill({.address = to}, 0x1111'1111u, {16, 4}));
    run_out();
    CHECK_FALSE(Dma2d::busy());
    CHECK(target[63] == 0x1111'1111u);

    Dma2d::suspend(true);
    REQUIRE(Dma2d::load_clut({.clut_address = from, .clut_entries = 256}));
    run_out();
    CHECK(Dma2d::clut_busy());
    Dma2d::suspend(false);
    run_out();
    CHECK_FALSE(Dma2d::clut_busy());
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the driver's pixel arithmetic is the block's") {
    SUBCASE("the blender's, over every pair of alphas") {
        static constexpr uint8_t colours[]{0x00, 0x01, 0x7F, 0x80, 0xC3, 0xFF};
        for (uint32_t fa = 0; fa < 256; ++fa) {
            bare({.access = 1}, {.latency = 0, .apart = 0});
            for (uint32_t i = 0; i < 1024; ++i) {
                source[i] = (fa << 24) | (colours[i % 6u] * 0x01'0101u);
            }
            static uint32_t under[1024];
            const uint32_t below = SimMemory::place(under, sizeof under);
            for (uint32_t i = 0; i < 1024; ++i) {
                under[i] = ((i / 4u) << 24) | (colours[(i % 4u) + 2u * (fa % 2u)] * 0x01'0101u);
            }
            REQUIRE(Dma2d::blend({.address = from}, {.address = below}, {.address = to}, {1024, 1}));
            run_out();
            bool same = true;
            for (uint32_t i = 0; i < 1024; ++i) {
                const uint8_t ba = static_cast<uint8_t>(under[i] >> 24);
                const uint8_t a = dma2d_blend_alpha(static_cast<uint8_t>(fa), ba);
                const uint8_t c = dma2d_blend_channel(static_cast<uint8_t>(fa), ba, static_cast<uint8_t>(source[i]),
                                                      static_cast<uint8_t>(under[i]));
                same = same && target[i] == ((static_cast<uint32_t>(a) << 24) | c * 0x01'0101u);
            }
            CHECK(same);
        }
    }
    SUBCASE("a source's alpha, every one times every field") {
        for (uint32_t i = 0; i < 256; ++i) {
            source[i] = i << 24;
        }
        for (uint32_t field = 0; field < 256; ++field) {
            for (const Dma2dAlpha mode : {Dma2dAlpha::keep, Dma2dAlpha::replace, Dma2dAlpha::multiply}) {
                bare({.access = 1});
                for (uint32_t i = 0; i < 256; ++i) {
                    source[i] = i << 24;
                }
                REQUIRE(Dma2d::convert({.address = from, .alpha_mode = mode, .alpha = static_cast<uint8_t>(field)},
                                       {.address = to}, {256, 1}));
                run_out();
                bool same = true;
                for (uint32_t i = 0; i < 256; ++i) {
                    same = same && target[i] >> 24 == dma2d_source_alpha(mode, static_cast<uint8_t>(i), static_cast<uint8_t>(field));
                }
                CHECK(same);
            }
        }
    }
    SUBCASE("a fill's colour is what the converter makes of the same pixel") {
        for (uint32_t i = 0; i < 1024; ++i) {
            source[i] = (i * 0x9E37'79B9u) ^ (i << 7);
        }
        for (uint8_t f = 0; f < 5; ++f) {
            const auto format = static_cast<Dma2dOutputColor>(f);
            const uint32_t bytes = dma2d_bits_per_pixel(format) / 8u;
            bare({.access = 1});
            REQUIRE(Dma2d::convert({.address = from}, {.address = to, .format = format}, {1024, 1}));
            run_out();
            bool same = true;
            for (uint32_t i = 0; i < 1024; ++i) {
                uint32_t v = 0;
                for (uint32_t b = 0; b < bytes; ++b) {
                    v |= static_cast<uint32_t>(reinterpret_cast<const uint8_t*>(target)[i * bytes + b]) << (8u * b);
                }
                same = same && v == dma2d_output_colour(format, source[i]);
            }
            CHECK(same);
        }
    }
}

TEST_CASE("the largest rectangle's sides are accepted, and one more refused") {
    CHECK(dma2d_area_valid({0x3FFF, 0xFFFF}));
    CHECK_FALSE(dma2d_area_valid({0x4000, 1}));
    CHECK(dma2d_output_valid({.line_offset = 0x3FFF}));
    CHECK(dma2d_source_valid({.line_offset = 0x3FFF}, {1, 1}));
    CHECK(dma2d_source_valid({.clut_entries = 256}, {1, 1}));
    CHECK(dma2d_source_valid({.clut_address = 1, .clut_entries = 256, .clut_format = Dma2dClutColor::rgb888}, {1, 1}));
    CHECK(dma2d_output_valid({.address = 1, .format = Dma2dOutputColor::rgb888}));
    CHECK(dma2d_source_valid({.address = 1, .format = Dma2dColor::a4}, {2, 1}));
}

TEST_CASE("the register accesses of each verb") {
    bare();
    CHECK(accesses([] { CHECK(Dma2d::isr() == 0u); }) == 1u);
    // CR asked; OMAR, OOR, OPFCCR, OCOLR; CR asked again; NLR; CR's mode and
    // its START, a read and a write each.
    CHECK(accesses([] { CHECK(Dma2d::fill({.address = to}, 1, {4, 4})); }) == 11u);
    run_out();
    CHECK(accesses([] { CHECK(Dma2d::isr() == dma2d_event_mask(Dma2dEvent::transfer_complete)); }) == 2u);
    // Four more a source.
    CHECK(accesses([] { CHECK(Dma2d::copy({.address = from}, {.address = to}, {4, 4})); }) == 14u);
    run_out();
    CHECK(accesses([] { CHECK(Dma2d::blend({.address = from}, {.address = from}, {.address = to}, {4, 4})); }) == 18u);
    run_out();
    CHECK(accesses([] { CHECK_FALSE(Dma2d::fill({.address = to + 1u}, 1, {4, 4})); }) == 0u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("wait gives up after the looks it was given") {
    bare({.access = 1}, {.latency = 60'000});
    REQUIRE(Dma2d::fill({.address = to}, 1, {16, 1}));
    CHECK(accesses([] { CHECK_FALSE(Dma2d::wait(25)); }) == 25u);
    run_out();
    CHECK(Dma2d::wait(1));
    CHECK_FALSE(Dma2d::wait(0));
    REQUIRE(Dma2d::load_clut({.clut_address = from, .clut_entries = 16}));
    CHECK(accesses([] { CHECK_FALSE(Dma2d::wait_clut(true, 25)); }) == 25u);
    CHECK(Dma2d::wait_clut(false, 1));
}

TEST_CASE("each rule of the model, broken") {
    const auto broken = [](void (*fn)(), const char* what) {
        bare();
        fn();
        const auto list = SimBus::take_breaches();
        INFO(what);
        INFO(joined(list));
        REQUIRE(list.size() == 1u);
        CHECK(list.front().find(what) != std::string::npos);
    };
    auto running = [] { (void)Dma2d::fill({.address = to}, 1, {16, 16}); };
    static void (*start)() = running;
    static void (*load)() = [] { (void)Dma2d::load_clut({.clut_address = from, .clut_entries = 256}); };

    broken([] { Dma2d::clock(false); (void)static_cast<uint32_t>(Dma2d::regs().CR); }, "clock gate closed");
    broken([] { Dma2d::clock(false); Dma2d::regs().LWR = 1; }, "clock gate closed");
    broken([] { start(); Dma2d::regs().OMAR = to + 4u; }, "OMAR.MA changed with CR.START set");
    broken([] { start(); Dma2d::watermark(9); }, "LWR.LW changed with CR.START set");
    broken([] { start(); Dma2d::regs().CR = 0; }, "CR.MODE changed with CR.START set");
    broken([] { start(); Dma2d::regs().FGPFCCR = Regs::Pfccr::cs.of(3); }, "table fields changed under a transfer");
    broken([] { start(); Dma2d::regs().FGCMAR = from; }, "changed beside another operation");
    broken([] { load(); Dma2d::regs().OMAR = to; }, "changed beside another operation");
    broken([] { load(); Dma2d::regs().CR = Regs::Cr::mode.of(1); }, "CR.MODE changed beside a table's load");
    broken([] { load(); Dma2d::regs().FGCMAR = from + 4u; }, "FGCMAR.MA changed with FGPFCCR.START set");
    broken([] { load(); Dma2d::regs().BGPFCCR = 1; }, "image fields changed under a table's load");
    broken([] { Dma2d::regs().FGPFCCR = Regs::Pfccr::am.of(3); }, "AM given its meaningless code");
    broken([] { Dma2d::regs().NLR = 0x8000'0001; }, "reserved bit");
    broken([] { store16(Dma2d::regs().LWR, 1); }, "2 bytes wide");
    broken([] { store8(Dma2d::regs().FGCLUT[3], 1); }, "a colour table reached 1 bytes wide");
    broken([] {
        Dma2d::regs().FGMAR = from;
        Dma2d::regs().OMAR = to + 2u;
        (void)Dma2d::start(Dma2dMode::memory_to_memory, {4, 1});
    }, "not aligned");

    // And what is none: the dead time under a transfer.
    bare();
    start();
    Dma2d::dead_time(3, true);
    run_out();
    CHECK(SimBus::take_breaches().empty());
}
