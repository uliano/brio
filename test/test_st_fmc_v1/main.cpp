// The suite of ST's flexible memory controller, versions 1 and 2
// (test/st/fmc_v1_suite.hpp), on the block's model (brio/host/sim_fmc_v1.hpp)
// with an SDRAM behind it (brio/host/sim_sdram.hpp): the letters a board runs,
// on either bank, with the three widths of the data bus and three geometries,
// under cores from one that makes an access in a cycle to one that takes two
// hundred. A letter must pass on all of them, and the driver must break no rule
// of the manual or of the memory on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board of ours can stage - two memories brought up
// together, a controller that never answers - and the model's own rules broken
// one at a time to see that it notices.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_fmc_v1.hpp"
#include "host/sim_sdram.hpp"
#include "../st/fmc_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

using Hclk = SimClock<180'000'000>;

constexpr SimSdramShape shape_of(const SdramConfig& c) {
    return {.row_bits = sdram_row_bits(c.rows),
            .column_bits = sdram_column_bits(c.columns),
            .bank_bits = static_cast<uint8_t>(c.internal_banks == SdramInternalBanks::four ? 2 : 1),
            .bytes = sdram_width_bytes(c.width)};
}

template <typename Regs, uint8_t which, SdramConfig geometry, SdramTiming times>
struct SimDesk {
    using Chip = SimFmc<Regs>;
    using Clock = Hclk;
    static constexpr uint8_t bank = which;
    static constexpr SdramConfig config = geometry;
    static constexpr SdramTiming timing = times;
    static constexpr uint32_t rows = 1u << sdram_row_bits(config.rows);
    static constexpr SdramInit boot{
        .mode_register = sdram_mode_register(config.cas),
        .refresh_count =
            static_cast<uint16_t>(sdram_refresh_count(sdram_clock_hz(Hclk::hz, config.clock), 64'000, rows))};
    static constexpr uint32_t array_bytes = 64u * 1024u;
    static constexpr uint32_t hold_ms = 80;   // the model's cells keep 64 ms

    static void pads() {}
    static bool clock_level() {
        SimBus::idle();
        return Chip::model.clock_level();
    }
    static uint8_t load8(const volatile uint8_t* at) { return static_cast<uint8_t>(Chip::load(at, 1)); }
    static uint16_t load16(const volatile uint16_t* at) { return static_cast<uint16_t>(Chip::load(at, 2)); }
    static uint32_t load32(const volatile uint32_t* at) { return Chip::load(at, 4); }
    static void store8(volatile uint8_t* at, uint8_t v) { Chip::store(at, v, 1); }
    static void store16(volatile uint16_t* at, uint16_t v) { Chip::store(at, v, 2); }
    static void store32(volatile uint32_t* at, uint32_t v) { Chip::store(at, v, 4); }
    static bool copy(const volatile uint32_t* from, volatile uint32_t* to, uint32_t words) {
        for (uint32_t i = 0; i < words; ++i) {
            Chip::beside_store(to + i, Chip::beside_load(from + i, 4), 4);
        }
        return true;
    }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};
    static inline SimSdram memory{shape_of(geometry)};

    using Suite = FmcV1Suite<SimDesk>;
    static void power(const SimPace& pace) {
        Chip::reset_machine(pace, Hclk::hz, bank == 1u ? &memory : nullptr, bank == 2u ? &memory : nullptr);
        SimBus::handler(Chip::line, [] { Suite::isr(); });
        Suite::note_reset();
    }
};

/// The memories of ST's two boards, and one of the other extremes: 8 bits wide,
/// two internal banks, 11 bits of row, its clock HCLK/3.
constexpr SdramTiming ninety_mhz{};
constexpr SdramConfig x16{};
constexpr SdramConfig x32{.width = SdramWidth::bits32};
constexpr SdramConfig x8{.columns = SdramColumns::nine, .rows = SdramRows::eleven, .width = SdramWidth::bits8,
                         .internal_banks = SdramInternalBanks::two, .cas = SdramCas::two,
                         .clock = SdramClock::hclk_div3, .read_burst = false, .read_pipe = SdramPipe::one_hclk};
using V1Bank2x16 = SimDesk<FmcV1Regs, 2, x16, ninety_mhz>;
using V2Bank1x32 = SimDesk<FmcV2Regs, 1, x32, ninety_mhz>;
using V2Bank2x8 = SimDesk<FmcV2Regs, 2, x8, ninety_mhz>;

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"an access a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"slower than any part", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
void one_letter(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK((s.pass + s.skipped > 0u || l.key == 'o'));
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        Desk::Suite::letters();
    }
    return Desk::bench.letters();
}

/// Whether the one breach since the last look says this, and nothing else does.
bool told(const char* what) {
    const auto b = SimBus::take_breaches();
    INFO(joined(b));
    return !b.empty() && std::all_of(b.begin(), b.end(), [&](const std::string& s) { return s.find(what) != s.npos; });
}

} // namespace

TEST_CASE_TEMPLATE("the suite of the memory controller on the model", Desk, V1Bank2x16, V2Bank1x32, V2Bank2x8) {
    for (const Core& core : cores) {
        INFO("on a core: " << std::string(core.name));
        for (const SimLetter& l : letters<Desk>()) {
            INFO("letter " << l.key);
            Desk::power(core.pace);
            one_letter<Desk>(l);
            if (l.key == 'i') {
                CHECK(Desk::Chip::model.errors() > 0u);   // the error was there to be served
            }
        }
    }
}

TEST_CASE_TEMPLATE("the letters in both orders, nothing reset between them", Desk, V1Bank2x16, V2Bank1x32, V2Bank2x8) {
    std::vector<SimLetter> order = letters<Desk>();
    Desk::power(cores[1].pace);
    for (const bool reversed : {false, true}) {
        if (reversed) {
            std::reverse(order.begin(), order.end());
        }
        for (const SimLetter& l : order) {
            INFO("letter " << l.key << (reversed ? ", backwards" : ""));
            one_letter<Desk>(l);
        }
    }
}

TEST_CASE_TEMPLATE("two memories brought up together, each command to both", Regs, FmcV1Regs, FmcV2Regs) {
    using Table = SimFmc<Regs>;
    using One = FmcV1Sdram<Table, 1>;
    using Two = FmcV1Sdram<Table, 2>;
    static SimSdram first{shape_of(x8)}, second{shape_of(x16)};
    Table::reset_machine({.access = 4}, Hclk::hz, &first, &second);
    SdramConfig a = x8;
    a.clock = SdramClock::hclk_div2;
    a.cas = SdramCas::three;
    SdramInit boot{.mode_register = sdram_mode_register(SdramCas::three), .refresh_count = 1386, .both_banks = true};
    // The first bank's configuration, then the sequence for both.
    REQUIRE(One::configure(a));
    REQUIRE(One::timing(ninety_mhz));
    REQUIRE(Two::initialize(Hclk{}, x16, ninety_mhz, boot));
    CHECK(first.ready());
    CHECK(second.ready());
    CHECK(first.mode() == boot.mode_register);
    for (uint32_t i = 0; i < 256u; ++i) {
        Table::store(One::template at<uint32_t>(4u * i), 0x1000'0000u + i, 4);
        Table::store(Two::template at<uint32_t>(4u * i), 0x2000'0000u + i, 4);
    }
    bool right = true;
    for (uint32_t i = 0; i < 256u; ++i) {
        right = right && Table::load(One::template at<uint32_t>(4u * i), 4) == 0x1000'0000u + i &&
                Table::load(Two::template at<uint32_t>(4u * i), 4) == 0x2000'0000u + i;
    }
    CHECK(right);
    // One of them asleep, then both, then both back.
    CHECK(One::self_refresh());
    CHECK(One::state() == SdramState::self_refresh);
    CHECK(Two::state() == SdramState::normal);
    CHECK(Two::normal());
    CHECK(One::normal());
    CHECK(Two::self_refresh(true));
    CHECK(One::state() == SdramState::self_refresh);
    CHECK(Two::state() == SdramState::self_refresh);
    CHECK(One::normal(true));
    CHECK(Two::state() == SdramState::normal);
    CHECK(One::power_down(true));
    CHECK(Two::state() == SdramState::power_down);
    CHECK(Table::load(Two::template at<uint32_t>(0), 4) == 0x2000'0000u);
    CHECK(Two::state() == SdramState::normal);
    CHECK(One::state() == SdramState::power_down);
    CHECK(One::normal());
    // The clock's divisor changed under two memories: a PALL to both ahead of it,
    // which version 2 wants (RM0386 12.8.5), since memory_clock() sends its own to one.
    CHECK(One::command(SdramCommand::precharge_all, 1, 0, true));
    if constexpr (Regs::has_wrapmod) {
        CHECK(One::memory_clock(SdramClock::hclk_div3));
    } else {
        REQUIRE(SimBus::breaches().empty());
        CHECK(One::memory_clock(SdramClock::hclk_div3));
        CHECK(told("one of two memories"));
    }
    // Bank 1's clock, asked of either; the first bank's own geometry untouched.
    CHECK(One::control_word() != Two::control_word());
    CHECK(sdram_column_bits(static_cast<SdramColumns>(Regs::Sdcr::nc.in(One::control_word()))) == 9u);
    INFO(joined(SimBus::breaches()));
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("the driver waits for the controller, and gives up in the end") {
    using Table = SimFmc<FmcV1Regs>;
    using S = FmcV1Sdram<Table, 1>;
    static SimSdram memory{shape_of(x16)};
    Table::reset_machine({.access = 1}, Hclk::hz, &memory, nullptr);
    REQUIRE(S::initialize(Hclk{}, x16, ninety_mhz, {.mode_register = 0x230, .refresh_count = 1386}));
    // Fifteen refreshes of six cycles at HCLK/2, started by hand: 180 cycles of HCLK.
    REQUIRE(S::command(SdramCommand::precharge_all));
    using M = FmcV1Regs::Sdcmr;
    S::regs().SDCMR = M::mode.of(3) | M::ctb1 | M::nrfs.of(14);
    CHECK(S::busy());
    CHECK_FALSE(S::wait_ready(20));
    CHECK(S::busy());
    // A command behind it waits its turn.
    CHECK(S::command(SdramCommand::precharge_all));
    CHECK(SimBus::breaches().empty());
    // A stuck controller: the wait ends, with its count of looks.
    const uint64_t before = SimBus::accesses();
    CHECK_FALSE(S::wait_ready(0));
    CHECK(SimBus::accesses() - before <= 1u);
}

TEST_CASE("the power-up delay in cycles of the core, whatever its rate") {
    using Table = SimFmc<FmcV2Regs>;
    using S = FmcV1Sdram<Table, 1>;
    static SimSdram memory{shape_of(x16)};
    // 16.9 MHz: a rate that is no whole number of megahertz.
    using Odd = SimClock<16'900'000>;
    Table::reset_machine({.access = 1}, Odd::hz, &memory, nullptr);
    CHECK(S::initialize(Odd{}, x16, ninety_mhz, {.mode_register = 0x230, .refresh_count = 112}));
    INFO(joined(SimBus::breaches()));
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("the refresh is what keeps the contents") {
    using Desk = V1Bank2x16;
    using S = FmcV1Sdram<Desk::Chip, 2>;
    const auto survives = [](uint32_t count, uint32_t ms) {
        Desk::power({.access = 1});
        SdramInit boot = Desk::boot;
        boot.refresh_count = static_cast<uint16_t>(count);
        REQUIRE(S::initialize(Hclk{}, x16, ninety_mhz, boot));
        Desk::store32(S::at<uint32_t>(0), 0x600D'DA7Au);
        SimBus::advance(uint64_t{ms} * 180'000u);
        return Desk::load32(S::at<uint32_t>(0)) == 0x600D'DA7Au;
    };
    CHECK(survives(Desk::boot.refresh_count, 200));
    CHECK_FALSE(survives(Desk::boot.refresh_count + 60u, 200));   // 1446 x 4096 cycles are 65.8 ms
    CHECK_FALSE(survives(0, 80));                                 // no refresh at all
    CHECK(survives(0, 60));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the model notices each rule broken") {
    using Desk = V1Bank2x16;
    using Table = Desk::Chip;
    using S = FmcV1Sdram<Table, 2>;
    using B = FmcV1Regs;
    auto& r = Table::regs();
    const auto up = [] {
        Desk::power({.access = 1});
        REQUIRE(S::initialize(Hclk{}, x16, ninety_mhz, Desk::boot));
        REQUIRE(SimBus::take_breaches().empty());
    };
    const uint32_t cr1 = B::Sdcr::sdclk.of(2) | B::Sdcr::rburst | B::Sdcr::cas.of(3);

    SUBCASE("the block") {
        Desk::power({.access = 1});
        r.SDCR[0] = cr1;
        CHECK(told("clock gate closed"));
        CHECK(static_cast<uint32_t>(r.SDCR[0]) == 0u);
        (void)Desk::load32(S::at<uint32_t>(0));
        CHECK(told("clock gate closed"));
        Table::clock(true);
        (void)Desk::load32(S::at<uint32_t>(0));
        CHECK(told("before it is initialized"));
        (void)SimBus::read(reinterpret_cast<const void*>(uintptr_t{0x6000'0000u}), 4);
        CHECK(told("static bank read"));
    }
    SUBCASE("the window") {
        up();
        (void)Desk::load32(S::at<uint32_t>(8u << 20));
        CHECK(told("past what the SDRAM holds"));
        S::write_protect(true);
        Desk::store32(S::at<uint32_t>(0), 1);
        CHECK(told("protected SDRAM bank"));
    }
    SUBCASE("the command register") {
        up();
        r.SDCMR = B::Sdcmr::mode.of(2);
        CHECK(told("no target bank"));
        r.SDCMR = B::Sdcmr::mode.of(7) | B::Sdcmr::ctb2;
        CHECK(told("reserved code in SDCMR"));
        r.SDCMR = B::Sdcmr::mode.of(2) | B::Sdcmr::ctb1;
        CHECK(told("no memory"));
        while (S::busy()) {
        }
        r.SDCMR = B::Sdcmr::mode.of(3) | B::Sdcmr::ctb2 | B::Sdcmr::nrfs.of(9);
        r.SDCMR = B::Sdcmr::mode.of(3) | B::Sdcmr::ctb2;
        CHECK(told("while BUSY"));
        while (S::busy()) {
        }
        Desk::store32(S::at<uint32_t>(0), 1);
        r.SDCMR = B::Sdcmr::mode.of(3) | B::Sdcmr::ctb2;
        CHECK(told("REFRESH with a row open"));
        while (S::busy()) {
        }
        (void)S::memory_clock(SdramClock::off);
        (void)S::command(SdramCommand::precharge_all);
        CHECK(told("memory clock off"));
    }
    SUBCASE("the clock changed with a row open") {
        up();
        Desk::store32(S::at<uint32_t>(0), 1);
        r.SDCR[0] = r.SDCR[0] ^ B::Sdcr::rburst;
        CHECK(told("no PALL"));
        r.SDCR[1] = r.SDCR[1] | B::Sdcr::sdclk.of(2);
        CHECK(told("read-only"));
        REQUIRE(S::command(SdramCommand::precharge_all));
        r.SDCR[0] = B::Sdcr::sdclk.of(2) | B::Sdcr::rburst;
        CHECK(told("reserved code in SDCR"));
    }
    SUBCASE("the refresh count") {
        up();
        r.SDRTR = B::Sdrtr::count.of(40);
        CHECK(told("below 41"));
        Desk::power({.access = 1});
        SdramTiming t{.row_cycle = 16, .write_recovery = 6, .row_precharge = 8, .row_to_column = 8};
        REQUIRE(S::initialize(Hclk{}, x16, t, Desk::boot));
        r.SDRTR = B::Sdrtr::count.of(42);
        CHECK(told("TWR + TRP"));
    }
    SUBCASE("the memory's sequence") {
        const auto by_hand = [&] {
            Desk::power({.access = 1});
            REQUIRE(S::configure(x16));
            REQUIRE(S::timing(ninety_mhz));
            REQUIRE(S::command(SdramCommand::clock_enable));
        };
        by_hand();
        (void)S::command(SdramCommand::precharge_all);
        CHECK(told("before the power-up delay"));
        by_hand();
        (void)S::command(SdramCommand::auto_refresh);
        CHECK(told("before the banks were precharged"));
        by_hand();
        SimBus::advance(20'000);
        REQUIRE(S::command(SdramCommand::precharge_all));
        REQUIRE(S::command(SdramCommand::auto_refresh));
        REQUIRE(SimBus::take_breaches().empty());
        (void)S::command(SdramCommand::load_mode, 1, 0x230);
        CHECK(told("LOAD MODE before"));
        by_hand();
        SimBus::advance(20'000);
        REQUIRE(S::command(SdramCommand::precharge_all));
        REQUIRE(S::command(SdramCommand::auto_refresh, 8));
        (void)S::command(SdramCommand::load_mode, 1, 0x233);
        CHECK(told("burst length"));
        REQUIRE(S::command(SdramCommand::precharge_all));
        REQUIRE(S::command(SdramCommand::load_mode, 1, 0x220));
        (void)Desk::load32(S::at<uint32_t>(0));
        CHECK(told("CAS latency"));
    }
    SUBCASE("the memory's times") {
        const auto with = [&](auto change) {
            Desk::power({.access = 1});
            SdramTiming t = ninety_mhz;
            change(t);
            (void)S::initialize(Hclk{}, x16, t, Desk::boot);
            for (const uint32_t at : {0u, 1024u, 0u}) {   // two rows of one internal bank
                Desk::store32(S::at<uint32_t>(at), 1);
                (void)Desk::load32(S::at<uint32_t>(at));
            }
            (void)S::self_refresh();
            (void)Desk::load32(S::at<uint32_t>(0));
        };
        with([](SdramTiming&) {});
        CHECK(SimBus::take_breaches().empty());
        with([](SdramTiming& t) { t.row_precharge = 1; t.write_recovery = 3; });
        CHECK_FALSE(SimBus::take_breaches().empty());
        with([](SdramTiming& t) { t.row_to_column = 1; t.write_recovery = 3; });
        CHECK(told("tRCD"));
        with([](SdramTiming& t) { t.row_cycle = 5; });
        CHECK(told("had its time"));
        with([](SdramTiming& t) { t.exit_self_refresh = 6; });
        CHECK(told("had its time"));
        // BUSY and a core's own pace hide a stay too short: the memory asked alone.
        static SimSdram alone{};
        alone.power(Hclk::hz);
        alone.self_refresh(100'000);
        alone.wake(100'000 + alone.cycles(alone.shape().active_ns) - 1u);
        CHECK(told("shortest stay"));
    }
    SUBCASE("the static banks") {
        up();
        r.BANK[1].BCR = 0x1010u;
        CHECK(told("reserved bit"));
        r.BANK[1].BCR = 0x109Eu;
        CHECK(told("reserved code in BCR"));
        r.BANK[1].BCR = 0x1092u;
        CHECK(told("MUXEN"));
        r.BANK[1].BTR = 0x0010'0010u;
        CHECK(told("reserved code in BTR"));
    }
}
