// The suite of ST's DSI Host, version 1 (test/st/dsi_v1_suite.hpp), on the
// block's model (brio/host/sim_dsi_v1.hpp) with a panel at the end of its
// link: every letter, on cores of several speeds and under hosts that take
// what the manual leaves open one way and the other. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way:
// the model lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can do: the packets as they went out, a
// refresh met by a control's write at every instant of its end, the
// register accesses of the handler's body, and the model's own rules,
// broken one by one.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_dsi_v1.hpp"
#include "../st/dsi_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

using Chip = SimDsi;
using Dsi = DsiV1<Chip>;
using Regs = DsiV1Regs;

constexpr uint32_t clkin = 8'000'000;

constexpr DsiConfig the_link() {
    DsiConfig c = dsi_config_for(clkin, 128'000'000);
    c.host.long_writes_low_power = false;
    c.phy.clock_lane_hs = false;
    return c;
}
/// Another picture for every pixel.
uint32_t picture(uint32_t x, uint32_t y) { return (x * 0x04'0201u) ^ (y * 0x01'0305u) ^ 0x5A'00C3u; }

struct Desk {
    using Chip = SimDsi;
    using Clock = SimClock<64'000'000>;
    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::advance(40); }
    static constexpr uint32_t clkin_hz = clkin;
    static constexpr DsiConfig link = the_link();
    static constexpr DsiPllConfig other{.ndiv = 40, .idf = 1, .odf = 4};
    // 80 x 50 pixels at 6.4 MHz: SimDsiPace::frame.
    static constexpr LtdcTiming panel{.hsync = 4, .hbp = 4, .width = SimDsiPanel::width, .hfp = 8,
                                      .vsync = 1, .vbp = 0, .height = SimDsiPanel::height, .vfp = 1};
    static constexpr uint32_t pixel_hz = 6'400'000;
    static constexpr uint8_t address_mode = 0x60;
    static constexpr uint32_t wake_us = 50;
    static constexpr uint32_t settle_us = 50;
    static void feed(bool on) { Chip::block.feed(on, &picture); }
    static uint32_t shown(uint16_t x, uint16_t y) { return picture(x, y); }
    static bool starved() { return false; }   // the model's feed has no memory behind it
    static constexpr bool reads_memory = true;
    static uint32_t tearing_edges() { return Chip::block.pulses(); }
    static constexpr uint32_t tearing_us = 10'000;   // SimDsiPace::scan is 938 us
    using Console = SimConsole;
    static inline SimBench bench{};
};
using Suite = DsiV1Suite<Desk>;

struct Machine {
    const char* name;
    SimPace pace;
    SimDsiPace link;
};
constexpr Machine machines[] = {
    {"a register every cycle", {.access = 1}, {}},
    {"a Cortex-M's pace, the flags late", {.access = 8, .jitter = 3, .latency = 6, .seed = 7},
     {.regulator_fall = 3'200, .lock_fall = 320, .apart = 90, .stop_is_unlock = true, .command_depth = 4, .auxiliary_follows = true, .updates_lost = 2,
      .busy_late = 60, .first_report = 0x10}},
    {"the flags first, short FIFOs", {.access = 24, .jitter = 12, .latency = 40, .seed = 3},
     {.regulator_fall = 100, .lock_fall = 5'000, .apart = 400, .flag_first = true, .forced = 200, .command_depth = 8, .payload_depth = 32, .read_depth = 16,
      .idle_lanes_high = true}},
    {"very slow", {.access = 100, .jitter = 20, .seed = 9}, {.regulator_fall = 40'000, .lock_fall = 5'000, .apart = 30, .flag_first = true, .updates_lost = 1}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

void power(const Machine& m) {
    Chip::power(m.pace, m.link);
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

TEST_CASE("the suite, each letter from power-on, twice") {
    for (const Machine& m : machines) {
        SUBCASE(m.name) {
            power(m);
            const auto letters = Desk::bench.letters();
            for (const SimLetter& l : letters) {
                power(m);
                judge(l);
                judge(l);
            }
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

void link_up(const DsiHostConfig& host = Desk::link.host, const SimDsiPace& pace = {}) {
    Chip::power({.access = 8}, pace);
    REQUIRE(Dsi::init(clkin, Desk::link));
    REQUIRE(Dsi::host(host));
    REQUIRE(Dsi::colour(DsiColor::rgb888, Desk::panel));
    REQUIRE(Dsi::command_mode(20));
    REQUIRE(Dsi::te_source(true));
    REQUIRE(Dsi::adapted_refresh(false, false));
    Dsi::enable();
    Dsi::clock_lane(true);
}
void drained() {
    while (!Dsi::command_fifo_empty() || Dsi::read_busy()) {
    }
    SimBus::advance(200'000);
}
uint64_t accesses(void (*fn)()) {
    const uint64_t before = SimBus::accesses();
    fn();
    return SimBus::accesses() - before;
}

} // namespace

TEST_CASE("the packets of every verb: type, channel, bytes, signalling") {
    for (const bool low : {true, false}) {
        DsiHostConfig h = Desk::link.host;
        h.commands_low_power = low;
        h.long_writes_low_power = !low;
        h.virtual_channel = 2;
        link_up(h);
        const uint8_t p[] = {0x11, 0x22, 0x33, 0x44, 0x55};
        CHECK(Dsi::dcs_write(0x29) == DsiStatus::ok);
        CHECK(Dsi::dcs_write(0x3A, 0x55) == DsiStatus::ok);
        CHECK(Dsi::dcs_write(0x2A, p, 4) == DsiStatus::ok);
        CHECK(Dsi::dcs_write(0x44, p, 1) == DsiStatus::ok);
        CHECK(Dsi::dcs_write(0x45, p, 0) == DsiStatus::ok);
        CHECK(Dsi::generic_write(nullptr, 0) == DsiStatus::ok);
        CHECK(Dsi::generic_write(p, 1) == DsiStatus::ok);
        CHECK(Dsi::generic_write(p, 2) == DsiStatus::ok);
        CHECK(Dsi::generic_write(p, 5) == DsiStatus::ok);
        uint8_t back[3] = {};
        CHECK(Dsi::dcs_read(0x0C, back, 1) == DsiStatus::ok);
        CHECK(back[0] == 0x55);
        for (uint16_t n = 0; n <= 2; ++n) {
            CHECK(Dsi::generic_read(p, n, back, 1) == DsiStatus::ok);
        }
        drained();
        struct Want {
            uint8_t type, data0, data1;
            std::vector<uint8_t> payload;
        };
        const std::vector<Want> want{
            {0x05, 0x29, 0, {}},
            {0x15, 0x3A, 0x55, {}},
            {0x39, 5, 0, {0x2A, 0x11, 0x22, 0x33, 0x44}},
            {0x15, 0x44, 0x11, {}},
            {0x05, 0x45, 0, {}},
            {0x03, 0, 0, {}},
            {0x13, 0x11, 0, {}},
            {0x23, 0x11, 0x22, {}},
            {0x29, 5, 0, {0x11, 0x22, 0x33, 0x44, 0x55}},
            {0x37, 1, 0, {}},
            {0x06, 0x0C, 0, {}},
            {0x37, 1, 0, {}},
            {0x04, 0, 0, {}},
            {0x37, 1, 0, {}},
            {0x14, 0x11, 0, {}},
            {0x37, 1, 0, {}},
            {0x24, 0x11, 0x22, {}},
        };
        const auto& sent = Chip::block.packets();
        REQUIRE(sent.size() == want.size());
        for (size_t i = 0; i < want.size(); ++i) {
            INFO("packet " << i);
            CHECK(sent[i].type == want[i].type);
            CHECK(sent[i].channel == 2);
            CHECK(sent[i].data0 == want[i].data0);
            CHECK(sent[i].data1 == want[i].data1);
            CHECK(sent[i].payload == want[i].payload);
            CHECK(sent[i].low_power == (want[i].payload.empty() ? low : !low));
        }
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a long write of every length up to nine keeps its bytes") {
    link_up();
    const uint8_t p[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
    for (uint16_t n = 2; n <= 9; ++n) {
        Chip::block.forget();
        CHECK(Dsi::dcs_write(0x51, p, n) == DsiStatus::ok);
        drained();
        REQUIRE(Chip::block.packets().size() == 1u);
        std::vector<uint8_t> want{0x51};
        want.insert(want.end(), p, p + n);
        CHECK(Chip::block.packets().front().payload == want);
        CHECK(Chip::block.packets().front().padding == 0u);   // nothing read past the parameters
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a read of every length up to nine, more than asked thrown away, and a mute panel") {
    link_up();
    Chip::block.feed(true, &picture);
    Dsi::ltdc_flow(true);
    while ((Dsi::wrapper_flags() & Regs::Wisr::erif) == 0u) {
    }
    for (uint16_t n = 1; n <= 9; ++n) {
        uint8_t got[10];
        std::fill(std::begin(got), std::end(got), uint8_t{0xEE});
        CHECK(Dsi::dcs_read(0x2E, got, n) == DsiStatus::ok);
        for (uint16_t i = 0; i < 10; ++i) {
            const uint32_t pixel = picture(i / 3u, 0);
            CHECK(got[i] == (i < n ? ((pixel >> (16u - 8u * (i % 3u))) & 0xFFu) : 0xEEu));
        }
        CHECK(Dsi::read_fifo_empty());
    }
    Chip::block.panel.mute = true;
    uint8_t one = 0xEE;
    CHECK(Dsi::read(DsiDataType::dcs_read, 0x0A, 0, &one, 1, 500) == DsiStatus::timeout);
    CHECK(one == 0xEE);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("an answer longer than its FIFO is an error, and the next read whole") {
    link_up(Desk::link.host, {.read_depth = 2});
    uint8_t got[40] = {};
    CHECK(Dsi::dcs_read(0x2E, got, 40) == DsiStatus::error);
    CHECK(Dsi::dcs_read(0x0C, got, 1) == DsiStatus::ok);
    CHECK(got[0] == 0x77);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a refresh is memory writes of a command's pixels, the last one short") {
    link_up();
    Chip::block.feed(true, &picture);
    Chip::block.forget();
    Dsi::ltdc_flow(true);
    while ((Dsi::wrapper_flags() & Regs::Wisr::erif) == 0u) {
    }
    const auto& w = Chip::block.memory_writes();
    const uint32_t pixels = static_cast<uint32_t>(SimDsiPanel::width) * SimDsiPanel::height;
    REQUIRE(w.size() == (pixels + 19u) / 20u);
    CHECK(w.front().command == 0x2C);
    CHECK(w.back().command == 0x3C);
    CHECK(w.front().pixels == 20u);
    CHECK(w.back().pixels == pixels % 20u);
    CHECK_FALSE(w.front().low_power);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a control written at every instant of a refresh's end launches no other") {
    for (const bool flag_first : {false, true}) {
        const SimDsiPace pace{.apart = 20, .flag_first = flag_first, .frame = 2'000};
        for (uint32_t at = 1'900; at < 2'100; ++at) {
            for (uint8_t verb = 0; verb < 2; ++verb) {
                link_up(Desk::link.host, pace);
                Chip::block.feed(true);
                Dsi::ltdc_flow(true);
                SimBus::advance(at);
                verb == 0 ? Dsi::shutdown(true) : Dsi::eight_colours(true);
                SimBus::advance(10'000);
                REQUIRE(Chip::block.refreshes() == 1u);
                REQUIRE_FALSE(Dsi::ltdc_flow());
            }
        }
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the handler's body at every instant: every flag is given once") {
    for (uint32_t at = 0; at < 1'200; at += 3) {
        link_up(Desk::link.host, {.apart = 5, .frame = 1'000, .scan = 1'003, .pulse = 100});
        drained();
        Chip::block.panel.tearing = true;
        Chip::block.feed(true);
        Dsi::clear_wrapper_flags(Regs::Wisr::flags);
        const uint32_t before = Chip::block.pulses();
        Dsi::ltdc_flow(true);
        SimBus::advance(at);
        uint32_t ends = 0;
        uint32_t pulses = 0;
        for (int i = 0; i < 12; ++i) {
            const DsiEvents e = Dsi::isr();
            ends += e.end_of_refresh ? 1u : 0u;
            pulses += e.tearing_effect ? 1u : 0u;
            SimBus::advance(300);
        }
        const uint32_t late = (Dsi::wrapper_flags() & Regs::Wisr::teif) != 0u ? 1u : 0u;
        CHECK(ends == 1u);
        // Two pulses before the first look are one flag.
        CHECK(pulses + late + (at > 1'000u ? 1u : 0u) >= Chip::block.pulses() - before);
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("an immediate update that never comes ends in false, one that comes late in true") {
    link_up(Desk::link.host, {.updates_lost = 3});
    CHECK_FALSE(Dsi::shadow_update(2));
    CHECK(Dsi::shadow_update(2));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the arithmetic of a link") {
    // 496 Mbit/s off 8 MHz: 992 MHz of VCO; 500 would want half the input
    // frequency the PLL takes. The numbers beside each are the formula's.
    constexpr DsiPllConfig c = dsi_pll_for(8'000'000u, 496'000'000u);
    CHECK(c.ndiv == 62);
    CHECK(c.idf == 1);
    CHECK(c.odf == 1);
    CHECK(dsi_pll_for(8'000'000u, 500'000'000u).ndiv == 0);
    CHECK(dsi_pll_bit_rate_hz(25'000'000u, dsi_pll_for(25'000'000u, 500'000'000u)) == 500'000'000u);
    CHECK(dsi_lane_byte_hz(496'000'000u) == 62'000'000u);
    CHECK(dsi_uix4(600'000'000u) == 6u);           // 6.67, the manual's own
    CHECK(dsi_uix4(496'000'000u) == 8u);           // 8.06
    CHECK(dsi_escape_divider(62'000'000u) == 4u);  // 15.5 MHz, and 3 would be 20.7
    const DsiPhyTiming t = dsi_phy_timing_for(496'000'000u);
    CHECK(t.clock_lp2hs == 35u);   // 366 ns and half again, at 16.1 ns
    CHECK(t.clock_hs2lp == 31u);
    CHECK(t.data_lp2hs == 21u);
    CHECK(t.data_hs2lp == 17u);
    constexpr LtdcTiming wide{.hsync = 2, .hbp = 20, .width = 800, .hfp = 20, .vsync = 10, .vbp = 15, .height = 480, .vfp = 16};
    const DsiVideoTiming v = dsi_video_timing(wide, 26'400'000u, 62'000'000u);
    CHECK(v.hsa == 5u);        // 4.70
    CHECK(v.hbp == 47u);       // 46.97
    CHECK(v.hline == 1977u);   // 1977.4
    CHECK(dsi_line_payload_bytes(800, DsiColor::rgb888) == 2406u);
    CHECK(dsi_line_payload_bytes(800, DsiColor::rgb666_1) == 1806u);
    CHECK(dsi_line_payload_bytes(800, DsiColor::rgb565_3) == 1606u);
    CHECK(dsi_line_fits(v, DsiColor::rgb888, DsiLanes::two));
    CHECK_FALSE(dsi_line_fits(v, DsiColor::rgb888, DsiLanes::one));
}

TEST_CASE("the register accesses of the handler's body, and of the waits that give up") {
    link_up();
    drained();
    Dsi::clear_wrapper_flags(Regs::Wisr::flags);
    CHECK(accesses([] { CHECK_FALSE(static_cast<bool>(Dsi::isr().errors0)); }) == 3u);
    Dsi::force_errors(1, 0);
    SimBus::advance(1'000);
    CHECK(accesses([] { CHECK(Dsi::isr().errors0 == 1u); }) == 3u);
    Chip::block.lose_lock();
    CHECK(accesses([] { CHECK(Dsi::isr().pll_unlocked); }) == 4u);
    CHECK_FALSE(Dsi::pll_locked());
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the PLL started again while the last lock's status has yet to fall") {
    // The lock falls after 20 us or never, and comes after 62: a verb that
    // took the old status for the new lock would return at once.
    link_up(Desk::link.host, {.lock_fall = 1'280});
    Dsi::disable();
    Dsi::pll_off();
    CHECK(Dsi::pll_locked());
    const uint64_t t0 = SimBus::now();
    CHECK(Dsi::pll(clkin, Desk::link.pll));
    CHECK(SimBus::now() - t0 >= 1'200u + 4'000u);
    Dsi::enable();
    CHECK(SimBus::take_breaches().empty());

    link_up(Desk::link.host, {.lock_fall = 100'000'000});
    Dsi::disable();
    CHECK_FALSE(Dsi::pll(clkin, Desk::other, 50));
    CHECK_FALSE(Dsi::pll_on());
    CHECK(Dsi::pll_config().ndiv == Desk::link.pll.ndiv);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a long write past the count's last whole word ends by its time-out") {
    // 65535 bytes in a FIFO that nothing drains before the header.
    static const std::vector<uint8_t> bytes(65535, 0);
    link_up();
    CHECK(Dsi::long_write(DsiDataType::dcs_long_write, bytes.data(), 65535, 20) == DsiStatus::timeout);
    CHECK(SimBus::take_breaches().empty());
    // One that takes them all keeps the count.
    link_up(Desk::link.host, {.payload_depth = 20'000});
    Chip::block.forget();
    CHECK(Dsi::long_write(DsiDataType::dcs_long_write, bytes.data(), 65535, 20) == DsiStatus::ok);
    while (!Dsi::write_fifo_empty()) {
        SimBus::advance(10'000);
    }
    drained();
    REQUIRE(Chip::block.packets().size() == 1u);
    CHECK(Chip::block.packets().front().payload.size() == 65535u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("each rule of the model, broken") {
    const auto broken = [](void (*fn)(), const char* what) {
        link_up();
        drained();
        (void)SimBus::take_breaches();
        fn();
        const auto list = SimBus::take_breaches();
        INFO(std::string(what));
        INFO(joined(list));
        REQUIRE_FALSE(list.empty());
        CHECK(list.front().find(what) != std::string::npos);
    };
    broken([] { Dsi::clock(false); (void)Dsi::errors0(); }, "closed clock gate");
    broken([] { Dsi::clock(false); Dsi::regs().IER[0] = 1; }, "closed clock gate");
    broken([] { Dsi::disable(); Dsi::regs().GHCR = 5; }, "a packet given to a disabled host");
    broken([] { Dsi::disable(); Dsi::regs().GPDR = 5; }, "a payload given to a disabled host");
    broken([] { Dsi::disable(); Dsi::regs().CR = 1; }, "before the D-PHY");
    broken([] { Dsi::disable(); Dsi::pll_off(); Dsi::enable(); }, "with the PLL not locked");
    broken([] { Dsi::disable(); (void)Dsi::shadow_update(1); }, "asked of a disabled host");
    broken([] { Dsi::disable(); Dsi::regs().WPCR[0] = 0; Dsi::enable(); }, "no unit interval");
    broken([] { Dsi::disable(); Dsi::regs().CCR = 1; Dsi::enable(); }, "the escape clock stopped");
    broken([] { Dsi::disable(); Dsi::regs().WCR = 8; }, "DSIEN set before CR.EN");
    broken([] { Dsi::regs().WCFGR = 1; }, "changed with DSIEN set");
    broken([] {
        Dsi::disable();
        Dsi::pll_off();
        Dsi::regs().WRPCR = Regs::Wrpcr::regen | Regs::Wrpcr::ndiv.of(9) | Regs::Wrpcr::idf.of(1);
        Dsi::regs().WRPCR = Regs::Wrpcr::regen | Regs::Wrpcr::ndiv.of(9) | Regs::Wrpcr::idf.of(1) | Regs::Wrpcr::pllen;
    }, "18.12.5's ranges");
    broken([] {
        Dsi::reset_block();
        Dsi::regs().WRPCR = Regs::Wrpcr::ndiv.of(32) | Regs::Wrpcr::idf.of(1);
        Dsi::regs().WRPCR = Regs::Wrpcr::ndiv.of(32) | Regs::Wrpcr::idf.of(1) | Regs::Wrpcr::pllen;
    }, "before the regulator is ready");
    broken([] { Dsi::clock_lane(false); (void)Dsi::generic_write(nullptr, 0); Dsi::regs().CMCR = 0; (void)Dsi::dcs_write(0); drained(); },
           "with the clock lane in low power");
    broken([] { Dsi::ulps(true, false, true); }, "the clock lane sent to ultra-low power");
    broken([] { Dsi::ulps(false, true, true); SimBus::advance(1'000); Dsi::regs().PUCR = Regs::Pucr::uedl; },
           "taken back before the exit is done");
    broken([] { Dsi::regs().LCOLCR = 0; Chip::block.feed(true); Dsi::ltdc_flow(true); }, "COLC and COLMUX apart");
    broken([] { Dsi::regs().LCCR = 0; Chip::block.feed(true); Dsi::ltdc_flow(true); }, "no pixels in a command");
    broken([] { Dsi::regs().MCR = 0; Chip::block.feed(true); Dsi::ltdc_flow(true); }, "MCR.CMDM clear");
}
