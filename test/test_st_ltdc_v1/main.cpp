// The suite of ST's LCD-TFT display controller, version 1
// (test/st/ltdc_v1_suite.hpp), on the block's model
// (brio/host/sim_ltdc_v1.hpp): every letter, the picture's included, on
// cores of several speeds and under controllers that take what the manual
// leaves open one way and the other. A letter must pass on all of them, and
// the driver must break no rule of the manual on the way: the model lists
// each one broken (SimBus::breaches()).
//
// After the suite, what no board can do: the arithmetic held against the
// manual's own formulas, the register accesses of the handler's body, and
// the model's own rules, broken one by one.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_ltdc_v1.hpp"
#include "../st/ltdc_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

using Chip = SimLtdc;
using Ltdc = LtdcV1<Chip>;
template <uint8_t n>
using Layer = LtdcV1Layer<Chip, n>;
using Regs = LtdcV1Regs;

struct Desk {
    using Chip = SimLtdc;
    using Clock = SimClock<64'000'000>;
    static constexpr uint32_t pixel_hz = Clock::hz / 10u;   // SimLtdcPace::pixel, as it is by default
    static bool pixel_clock() {
        Chip::pixel_clock(true);
        return true;
    }
    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static uint32_t address(const volatile void* at) { return SimMemory::address(at); }
    static void memory_read() { SimMemory::core_read(); }
    static constexpr uint32_t unreachable = 0x1000'0000;
    static constexpr bool sees = true;
    static uint32_t shown(uint32_t x, uint32_t y) { return Chip::block.shown(x, y); }
    static constexpr bool loads = false;
    using Console = SimConsole;
    static inline SimBench bench{};
};
using Suite = LtdcV1Suite<Desk>;

struct Machine {
    const char* name;
    SimPace pace;
    SimLtdcPace controller;
};
constexpr Machine machines[] = {
    {"a register every cycle", {.access = 1}, {}},
    {"a Cortex-M's pace, IMR low at once", {.access = 8, .jitter = 3, .latency = 6, .seed = 7},
     {.crossing = 50, .imr_first = true}},
    {"slower, flags without their enables", {.access = 24, .jitter = 12, .latency = 40, .seed = 3},
     {.crossing = 10, .flag_needs_enable = false}},
    {"very slow", {.access = 100, .jitter = 20, .seed = 9}, {.imr_first = true, .flag_needs_enable = false}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

void power(const Machine& m) {
    Chip::power(m.pace, m.controller);
    Suite::each_buffer([](volatile void* at, size_t bytes) { (void)SimMemory::place(at, bytes); });
    SimBus::handler(Chip::irq(), &Suite::isr);
    SimBus::handler(Chip::error_irq(), &Suite::error_isr);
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
            SimMemory::read_cycles = 9;   // of a buffer, by a Cortex-M's loop; in the case above none
            power(m);
            auto letters = Desk::bench.letters();
            for (int pass = 0; pass < 2; ++pass) {
                for (const SimLetter& l : letters) {
                    judge(l);
                }
                std::reverse(letters.begin(), letters.end());
            }
            SimMemory::read_cycles = 0;
        }
    }
}

// =============================================================================
// What no board shows
// =============================================================================

namespace {

constexpr LtdcTiming small{.hsync = 2, .hbp = 3, .width = 8, .hfp = 2, .vsync = 1, .vbp = 2, .height = 4, .vfp = 3};
alignas(16) uint32_t pixels[64];
uint32_t at = 0;

LtdcLayerConfig whole() {
    LtdcLayerConfig c{};
    c.window = {0, 0, 8, 4};
    c.format = LtdcPixelFormat::argb8888;
    c.framebuffer = at;
    return c;
}
void bare(const SimLtdcPace& pace = {}) {
    Chip::power({.access = 8}, pace);
    at = SimMemory::place(pixels, sizeof pixels);
    Chip::pixel_clock(true);
    Ltdc::reset();   // the machine's power is not the driver's: it starts over here
}
void running() {
    bare();
    REQUIRE(Ltdc::timing(small));
    REQUIRE(Layer<1>::configure(whole(), small));
    Layer<1>::enable();
    Ltdc::reload(LtdcReload::immediate);
    Ltdc::enable();
}
uint64_t accesses(void (*fn)()) {
    const uint64_t before = SimBus::accesses();
    fn();
    return SimBus::accesses() - before;
}

} // namespace

TEST_CASE("the blending's arithmetic is the block's, over every pair of alphas") {
    for (uint32_t constant = 0; constant < 256; constant += 5) {
        bare({.pixel = 1});
        const LtdcTiming row{.hsync = 1, .hbp = 1, .width = 64, .hfp = 1, .vsync = 1, .vbp = 1, .height = 1, .vfp = 1};
        for (uint32_t i = 0; i < 64; ++i) {
            pixels[i] = ((i * 4u + constant % 4u) << 24) | 0x00C3'7F01u;
        }
        for (const auto bf1 : {LtdcBlend1::constant_alpha, LtdcBlend1::pixel_alpha_x_constant}) {
            for (const auto bf2 : {LtdcBlend2::one_minus_constant_alpha, LtdcBlend2::one_minus_pixel_alpha_x_constant}) {
                // The two factors of one kind: the others can pass 255 and
                // the manual does not say what the sum becomes.
                if ((bf1 == LtdcBlend1::constant_alpha) != (bf2 == LtdcBlend2::one_minus_constant_alpha)) {
                    continue;
                }
                LtdcLayerConfig c = whole();
                c.window = {0, 0, 64, 1};
                c.constant_alpha = static_cast<uint8_t>(constant);
                c.blend_source = bf1;
                c.blend_below = bf2;
                Ltdc::disable();
                REQUIRE(Ltdc::timing(row));
                Ltdc::background(0x10, 0xFF, 0x80);
                REQUIRE(Layer<1>::configure(c, row));
                Layer<1>::enable();
                Ltdc::reload(LtdcReload::immediate);
                Ltdc::enable();
                SimBus::advance(3u * ltdc_frame_pixels(row));
                bool same = true;
                for (uint32_t i = 0; i < 64; ++i) {
                    const auto k = static_cast<uint8_t>(constant);
                    const auto a = static_cast<uint8_t>(pixels[i] >> 24);
                    const uint32_t want = (static_cast<uint32_t>(ltdc_blend_channel(bf1, bf2, k, a, 0xC3, 0x10)) << 16) |
                                          (static_cast<uint32_t>(ltdc_blend_channel(bf1, bf2, k, a, 0x7F, 0xFF)) << 8) |
                                          ltdc_blend_channel(bf1, bf2, k, a, 0x01, 0x80);
                    same = same && Chip::block.shown(i, 0) == want;
                }
                CHECK(same);
            }
        }
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the arithmetic of a panel") {
    CHECK(ltdc_frame_pixels(small) == 15u * 10u);
    CHECK(ltdc_frame_rate_mhz(150'000, small) == 1'000'000u);
    CHECK(ltdc_frame_rate_mhz(150'000, LtdcTiming{}) == 0u);
    CHECK(ltdc_fetch_bytes_per_second(150'000, small, LtdcPixelFormat::rgb888) == 8u * 4u * 3u * 1000u);
    CHECK(ltdc_line_length(320, LtdcPixelFormat::rgb888) == 0x3C3u);
    CHECK(ltdc_al44_clut_address(0xA) == 0xAAu);
    CHECK(argb8888(1, 2, 3, 4) == 0x0102'0304u);
    CHECK(rgb888(2, 3, 4) == 0x02'0304u);
    CHECK(rgb565(0x10, 0x45, 0xA5) == 0x1234u);
    CHECK(argb1555(true, 0x21, 0x8C, 0xA5) == 0x9234u);
    CHECK(argb1555(false, 0x21, 0x8C, 0xA5) == 0x1234u);
    CHECK(argb4444(0x11, 0x22, 0x33, 0x44) == 0x1234u);
}

TEST_CASE("a layer's line of 13 bits, three of them the field's own, and its lines of 11") {
    const LtdcTiming wide{.hsync = 1, .width = 4000, .vsync = 1, .height = 2048};
    LtdcLayerConfig c{};
    c.format = LtdcPixelFormat::rgb888;
    c.window = {0, 0, 2729, 4};   // 8187 bytes, and 3
    CHECK(ltdc_layer_config_valid(c, wide));
    c.window.width = 2730;
    CHECK_FALSE(ltdc_layer_config_valid(c, wide));
    c.window = {0, 0, 4, 2047};
    CHECK(ltdc_layer_config_valid(c, wide));
    c.window.height = 2048;
    CHECK_FALSE(ltdc_layer_config_valid(c, wide));
}

TEST_CASE("a frame buffer is written inside its edges") {
    static uint16_t memory[12 * 6];
    std::fill(std::begin(memory), std::end(memory), uint16_t{0});
    const LtdcFramebuffer<uint16_t> f{memory + 13, 8, 4, 12};
    f.fill(1);
    f.fill_rect(6, 2, 100, 100, 2);
    f.fill_rect(8, 0, 1, 1, 9);
    f.fill_rect(0, 4, 1, 1, 9);
    f.fill_rect(1, 0, 2, 1, 3);
    f.write(0, 3, 4);
    f.write(8, 0, 9);
    f.write(0, 4, 9);
    static constexpr uint16_t want[4][8]{
        {1, 3, 3, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1, 2, 2}, {4, 1, 1, 1, 1, 1, 2, 2}};
    for (int i = 0; i < 12 * 6; ++i) {
        const int x = i % 12 - 1;
        const int y = i / 12 - 1;
        const bool inside = x >= 0 && x < 8 && y >= 0 && y < 4;
        CHECK(memory[i] == (inside ? want[y][x] : 0));
    }
    CHECK(f.pitch_bytes() == 24u);
    CHECK(f.line_bytes() == 16u);
    CHECK(f.bytes() == 96u);
    CHECK(LtdcFramebuffer<uint32_t>{nullptr, 7, 2, 0}.bytes() == 56u);
}

TEST_CASE("the register accesses of the handler's body, and of a wait that gives up") {
    running();
    CHECK(accesses([] { CHECK(Ltdc::isr(ltdc_global_events) == 0u); }) == 1u);
    Ltdc::interrupt(LtdcEvent::line, true);
    SimBus::advance(2u * 1500u);
    CHECK(accesses([] { CHECK(Ltdc::isr(ltdc_global_events) == ltdc_event_mask(LtdcEvent::line)); }) == 2u);
    Ltdc::disable();
    Ltdc::reload(LtdcReload::vertical_blanking);
    CHECK(accesses([] { CHECK_FALSE(Ltdc::wait_reload(25)); }) == 25u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("an immediate reload is pending until the registers are taken") {
    // LtdcV1::reload() waits that out itself, so the bit is written here.
    Chip::power({.access = 1}, {.crossing = 500});
    Chip::pixel_clock(true);
    Ltdc::clock(true);
    Ltdc::regs().SRCR = Regs::Srcr::imr.mask;
    CHECK(Ltdc::reload_pending());
    CHECK_FALSE(Ltdc::wait_reload(3));
    CHECK(Ltdc::wait_reload(1000));
    CHECK_FALSE(Ltdc::reload_pending());
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a register read after wait_reload() is the reloaded one, the reload's bit down before the registers move") {
    bare({.crossing = 400, .imr_first = true});
    Layer<1>::constant_alpha(0x80);
    Ltdc::regs().SRCR = Regs::Srcr::imr.mask;   // a reload that is not the driver's
    CHECK(Ltdc::wait_reload());
    CHECK(static_cast<uint32_t>(Layer<1>::regs().CACR) == 0x80u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a layer configured without the key it had shows the pixels the key hid") {
    // The key of a description that has none is 0, black.
    running();
    std::fill(std::begin(pixels), std::end(pixels), 0xFF00'0000u);
    Ltdc::background(0xFF, 0, 0);
    LtdcLayerConfig c = whole();
    c.colour_key = true;
    for (const bool key : {true, false, true}) {
        c.colour_key = key;
        REQUIRE(Layer<1>::configure(c, small));
        Layer<1>::enable();
        Ltdc::reload(LtdcReload::vertical_blanking);
        REQUIRE(Ltdc::wait_reload());
        SimBus::advance(2u * 1500u);
        CHECK(Chip::block.shown(3, 2) == (key ? 0xFF'0000u : 0u));
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("each rule of the model, broken") {
    const auto broken = [](void (*fn)(), const char* what) {
        running();
        fn();
        const auto list = SimBus::take_breaches();
        INFO(what);
        INFO(joined(list));
        REQUIRE(list.size() == 1u);
        CHECK(list.front().find(what) != std::string::npos);
    };
    broken([] { Ltdc::clock(false); (void)static_cast<uint32_t>(Ltdc::regs().ISR); }, "clock gate closed");
    broken([] { Ltdc::clock(false); Ltdc::regs().IER = 1; }, "clock gate closed");
    broken([] { Chip::pixel_clock(false); (void)Ltdc::position(); }, "with the pixel clock off");
    broken([] { Layer<2>::constant_alpha(1); Layer<2>::constant_alpha(2); }, "written again before its reload");
    broken([] { Layer<2>::regs().BFCR = 0x0403 | 4u; Layer<2>::regs().CACR = 0; Layer<2>::regs().BFCR = 0x0407; Layer<2>::regs().PFCR = 0; Ltdc::regs().BCCR = 0x0100'0000; },
           "reserved bit");
    broken([] { Layer<2>::regs().BFCR = 0x0406; }, "a reserved factor");
    broken([] { Layer<2>::regs().BFCR = 0x0507; }, "a reserved factor");
    broken([] { Layer<1>::window({1, 0, 8, 4}); Ltdc::reload(LtdcReload::immediate); }, "leaves the active area");
    broken([] { Layer<1>::window({0, 1, 8, 4}); Ltdc::reload(LtdcReload::immediate); }, "leaves the active area");
    broken([] {
        Ltdc::disable();
        Ltdc::regs().BPCR = 0;
        Ltdc::regs().AWCR = Regs::Awcr::aaw.of(1025) | Regs::Awcr::aah.of(4);
        Ltdc::regs().TWCR = Regs::Twcr::totalw.of(1030) | Regs::Twcr::totalh.of(5);
        Ltdc::enable();
    }, "above 1024 x 768");
    broken([] {
        // Line 5 is in the active area: 3 of synchronization and porch.
        SimBus::advance(5u * 150u);
        Layer<1>::clut_entry(0, 1, 2, 3);
    }, "while the layer is shown");
    broken([] { store16(Ltdc::regs().LIPCR, 1); }, "2 bytes wide");

    // And what is none: a table written in the blanking.
    running();
    REQUIRE(Ltdc::line_interrupt(8));
    Ltdc::interrupt(LtdcEvent::line, true);
    while (!Ltdc::flag(LtdcEvent::line)) {
    }
    Layer<1>::clut_entry(0, 1, 2, 3);
    CHECK(SimBus::take_breaches().empty());
}
